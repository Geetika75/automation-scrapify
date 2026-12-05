"""
jetson_collector.py  -  Ecofloater Stage 11, Jetson side
---------------------------------------------------------
Waste detection + approach/return on the Jetson, while the ESP32 runs the survey.
Taken from stereo_autonomous_combined.py: RTSP readers, stereo disparity/depth, YOLO
detection with the depth cache, target tracker, stabilise -> turn -> stabilise -> move.
Removed: TCP/WiFi link, scan, search pattern, ROI drawing UI (ROI is still LOADED from
roi_config.json - draw it with the old script if you want a new one).

Link to the ESP32 (ESP_LINK below, must match JETSON_LINK in the ESP sketch):
  "wifi"  : the ESP makes the WiFi network "WaterBot" (192.168.4.1). The Jetson joins it
            (done here with nmcli if ESP_WIFI_AUTOCONNECT) and connects to TCP port 4210
            (commands) and 4211 (the ESP log). The cameras stay on the Ethernet port.
  "serial": UART on the 40-pin header, 115200, 3.3 V: Jetson pin 8 (TX) -> ESP GPIO13,
            pin 10 (RX) <- ESP GPIO23, GND -- GND. The ESP log comes on the same wires.
The ESP's log is saved into this script's log file (lines starting with [ESP]).

Flow
  1. Start this script, it waits. It pings the ESP every second.
  2. QGC: Arm + Auto (survey uploaded) -> ESP starts the survey and sends "J:SURVEY ON"
     -> this script starts looking for waste.
  3. Waste inside the ROI, with depth, closer than COLLECT_MAX_DIST_M, in DETECT_CONFIRM_FRAMES
     frames in a row -> "CMD:DETECTED" -> the ESP stops, mode Hold, answers "J:HOLD".
     The Jetson is now in control.
  4. Closest waste: stabilise (median of fresh readings) -> turn by its angle (ESP compass turn)
     -> stabilise again (a 2nd correction turn if still off) -> stabilise -> FWD <distance>
     (ESP, GPS-measured) -> BACK (ESP reverses along the same line to where FWD started).
  5. Waste still in view -> step 4 again (max MAX_PICKUPS_PER_STOP). None -> "CMD:DONE":
     the ESP turns back to the heading it had when it stopped, mode Auto, the survey resumes
     where it was paused. Detection pauses for DETECT_COOLDOWN_S.
  QGC mode change / disarm / link loss on the ESP side -> "J:ABORT" -> this script stops
  collecting and waits for the next "J:SURVEY ON".

Keys (window): q quit, c ROI off / r ROI on, d disparity window, +/- confidence
Window + video: LEFT feed (ROI, detections, distance) | RIGHT feed (time stamp as in the log,
frame number, status, last ESP message). Video: videos/video_<start>_partNN.avi
"""

import cv2
import numpy as np
import math
import threading
import queue
import time
import os
import sys
import json
from datetime import datetime
from collections import deque

import socket
import subprocess

try:
    import serial                      # pip install pyserial  (only for ESP_LINK = "serial")
except ImportError:
    serial = None

try:
    import cv2.ximgproc as ximgproc
    HAS_WLS = True
except ImportError:
    HAS_WLS = False


# ----------------------------------------------------------------------------
#  CONFIGURATION
# ----------------------------------------------------------------------------
RTSP_LEFT  = ("rtsp://admin:Scrapify%40123@192.168.1.109:554/"
              "cam/realmonitor?channel=1&subtype=1&unicast=true&proto=Onvif")
RTSP_RIGHT = ("rtsp://admin:Scrapify%40123@192.168.1.108:554/"
              "cam/realmonitor?channel=1&subtype=1&unicast=true&proto=Onvif")

CALIB_FILE   = "stereo_calib_cl19_1.npz"
YOLO_MODEL   = "yolo11n.pt"
BOTTLE_CLASS = 39
CONF_THRESH  = 0.10

# SGBM
NUM_DISP   = 96          # depth from ~0.37 m; the left ~200 px get no depth (128: 0.28 m, but 264 px)
BLOCK_SIZE = 9
MIN_DISP   = 0
USE_WLS    = True
WLS_LAMBDA = 8000
WLS_SIGMA  = 1.5

# ROI (loaded from ROI_FILE "left_roi" if present)
USE_ROI          = True
ROI_NORM_POLYGON = [(0.10, 0.15), (0.90, 0.15), (0.90, 0.95), (0.10, 0.95)]
ROI_FILE         = "roi_config.json"

# ESP32 link
ESP_LINK         = "wifi"            # "wifi" or "serial" - same as JETSON_LINK in the ESP sketch (2 / 1)
ESP_HOST         = "192.168.4.1"     # wifi: the ESP's own network "WaterBot"
ESP_PORT         = 4210              # wifi: commands (J: / CMD: lines)
ESP_LOG_PORT     = 4211              # wifi: the ESP log
ESP_WIFI_SSID    = "WaterBot"
ESP_WIFI_PASS    = "jetson123"
ESP_WIFI_AUTOCONNECT = True          # join WaterBot with nmcli at start (False: you do it)
ESP_SERIAL_PORT  = "/dev/ttyTHS1"    # serial: Jetson Nano ttyTHS1 | Orin Nano/NX, Xavier NX ttyTHS0
ESP_BAUD         = 115200
PING_INTERVAL_S  = 1.0               # the ESP treats the Jetson as gone after 5 s of silence
PRINT_ESP_LOG    = False             # True: ESP log lines also on the screen (always in the file)

# When to stop the survey for a waste
COLLECT_MAX_DIST_M    = 1.0          # only waste closer than this stops the survey
DETECT_CONFIRM_FRAMES = 3            # ... seen in this many frames in a row
DETECT_COOLDOWN_S     = 6.0          # after a collection: no new stop for this long
HOLD_WAIT_S           = 3.0          # wait this long for "J:HOLD" after CMD:DETECTED

# Approach (from the old navigate())
ANGLE_THRESH              = 5.0      # deg - turn only if the waste is more off than this
CLOSE_RANGE_NO_TURN_M     = 0.15     # closer than this: no turn
CLOSE_RANGE_DIRECT_MOVE_M = 0.40     # target vanished below the camera: trust the last distance
MOVE_EXTRA_M              = 0.0      # added to the measured distance (collector offset)
FWD_MAX_M                 = 3.0      # never drive further (the ESP also refuses > 3 m)
MAX_PICKUPS_PER_STOP      = 5        # max approaches per survey stop
TARGET_WAIT_S             = 2.0      # after a return: look this long for more waste
HOLD_SETTLE_S             = 1.5      # after J:HOLD: let the bot stop rolling
POST_TURN_SETTLE_S        = 0.8
POST_MOVE_SETTLE_S        = 1.0
TURN_TIMEOUT_S            = 25.0     # no "DONE TURN" in this time -> STOP
ESP_MOVE_M_PER_SEC        = 0.14     # only for the wait time of FWD / BACK

# Stabilisation
INITIAL_STABILIZE_S        = 1.0
PRE_MOVE_STABILIZE_S       = 0.6
PRE_MOVE_SAMPLE_INTERVAL_S = 0.10
PRE_MOVE_MAX_JUMP_M        = 0.35
STABILISE_MIN_SAMPLES      = 3

# Depth reliability (unchanged)
TARGET_TIMEOUT_S     = 5.0
DIST_CACHE_GRACE_S   = 5.0
DIST_NA_SUSTAINED_S  = 3.0
DIST_CACHE_HISTORY   = 8
DIST_OUTLIER_RATIO   = 2.2
DIST_MIN_COVERAGE    = 12.0

# Display
SHOW_WINDOW    = True                # False: run headless
SHOW_DISPARITY = False
DISPLAY_SCALE  = 0.65
MAX_DIST_M     = 10.0

# Video of the detection feed (the same picture as the window: ROI, boxes, state + time stamp)
RECORD_VIDEO   = True                # False: no video
REC_FPS        = 10                  # frames written per second (the newest frame, repeated if
                                     #   detection is slower) -> the video runs in real time
REC_SEGMENT_MIN = 5                  # new file every 5 min (a crash / power cut loses at most that)
REC_FOURCC     = "XVID"              # .avi; stays playable if the script is killed
REC_DIR        = "videos"


# ----------------------------------------------------------------------------
#  LOG FILE  (everything printed + the ESP log -> log_DD-MM-YY_HH-MM-SS.txt)
# ----------------------------------------------------------------------------
class TeeLogger:
    def __init__(self, filepath):
        self._terminal = sys.__stdout__
        self._file     = open(filepath, 'w', buffering=1, encoding='utf-8')
        self._buf      = ''
        self._lock     = threading.Lock()
        self._stamp(f"=== SESSION START  log={filepath} ===")

    def _stamp(self, line):
        ts = datetime.now().strftime('%d-%m-%y/%H-%M-%S.%f')[:-3]   # same format as in the video
        self._file.write(f"[{ts}] {line}\n")

    def write(self, msg):
        self._terminal.write(msg)
        with self._lock:
            self._buf += msg
            while '\n' in self._buf:
                line, self._buf = self._buf.split('\n', 1)
                self._stamp(line)

    def file_only(self, line):           # ESP log lines: into the file, not on the screen
        with self._lock:
            self._stamp(line)

    def flush(self):
        self._terminal.flush()
        self._file.flush()

    def close(self):
        with self._lock:
            if self._buf:
                self._stamp(self._buf)
                self._buf = ''
            self._stamp("=== SESSION END ===")
            self._file.close()
        sys.stdout = self._terminal


# ----------------------------------------------------------------------------
#  ESP32 LINK (WiFi TCP or UART, line protocol - see BLOCK 23 in the ESP sketch)
# ----------------------------------------------------------------------------
class VideoRecorder:
    """Saves the annotated detection frames as videos/video_<start>_partNN.avi.
    A thread writes the NEWEST frame REC_FPS times a second (repeating it while detection is
    slower), so the video plays in real time; the time printed in each frame is when that frame
    was processed - the same clock and format as the log file. Never slows the detection loop."""
    def __init__(self, start_stamp, size):
        os.makedirs(REC_DIR, exist_ok=True)
        self._base   = os.path.join(REC_DIR, f"video_{start_stamp}")
        self._size   = size                       # (W, H)
        self._latest = None
        self._lock   = threading.Lock()
        self._stop   = threading.Event()
        self._writer = None
        self._part   = 0
        self.ok      = self._open_next()
        if self.ok:
            self._t = threading.Thread(target=self._run, daemon=True, name="VideoRec")
            self._t.start()

    def _open_next(self):
        if self._writer is not None:
            self._writer.release()
        self._part += 1
        path = f"{self._base}_part{self._part:02d}.avi"
        w = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*REC_FOURCC), REC_FPS, self._size)
        if not w.isOpened():
            print(f"[REC] cannot write {path} (codec {REC_FOURCC}?) - no video")
            self._writer = None
            return False
        self._writer, self._seg_start = w, time.time()
        print(f"[REC] recording {path}  ({REC_FPS} fps, {self._size[0]}x{self._size[1]})")
        return True

    def push(self, frame):                        # main loop: hand over the annotated frame
        with self._lock:
            self._latest = frame

    def _run(self):
        period, next_t = 1.0 / REC_FPS, time.time()
        while not self._stop.is_set():
            now = time.time()
            if now < next_t:
                time.sleep(min(next_t - now, 0.05))
                continue
            next_t += period
            if now - next_t > 1.0:                # fell far behind (e.g. disk stall): skip ahead
                next_t = now + period
            with self._lock:
                frame = self._latest
            if frame is None:
                continue
            if now - self._seg_start > REC_SEGMENT_MIN * 60 and not self._open_next():
                return
            self._writer.write(frame)

    def stop(self):
        self._stop.set()
        if hasattr(self, "_t"):
            self._t.join(timeout=2.0)
        if self._writer is not None:
            self._writer.release()
            self._writer = None
            print(f"[REC] video saved ({self._part} part(s)) in {REC_DIR}/")


def dist_color(dist_m):
    ratio = min(dist_m / MAX_DIST_M, 1.0)
    return (0, int(255 * ratio), int(255 * (1.0 - ratio)))


def draw_left(frame, roi_poly, boxes, count):
    """LEFT feed: ROI box + detections with distance / angle (as lane2)."""
    out = frame.copy()
    if roi_poly is not None:
        cv2.polylines(out, [roi_poly], True, (0, 255, 255), 2)
    for x1, y1, x2, y2, tag, col, thick in boxes:
        cv2.rectangle(out, (int(x1), int(y1)), (int(x2), int(y2)), col, thick)
        if thick == 1:                                       # 1-cam: small grey label only
            cv2.putText(out, tag, (int(x1), max(12, int(y1) - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
            continue
        (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.52, 1)
        ty = max(int(y1) - 5, th + 5)
        tx = min(int(x1), out.shape[1] - tw - 4)             # keep the label inside the LEFT feed
        cv2.rectangle(out, (tx, ty - th - 3), (tx + tw + 4, ty + 2), col, -1)
        cv2.putText(out, tag, (tx + 2, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(out, f"LEFT  |  {count} det", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.70, (0, 220, 255), 2)
    cv2.putText(out, "[ROI stereo overlap]  c=off" if roi_poly is not None else "[ROI OFF]  r=on",
                (10, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    return out


def draw_right(frame, fid, status_line, esp):
    """RIGHT feed (no detections drawn there): time stamp in the LOG's format, frame number,
    status and the last ESP message - small, at the bottom."""
    out = frame.copy()
    cv2.putText(out, "RIGHT  |  inference on LEFT only", (8, 24),
                cv2.FONT_HERSHEY_SIMPLEX, 0.70, (0, 220, 255), 2)
    lines = [f"{datetime.now().strftime('%d-%m-%y/%H-%M-%S.%f')[:-3]}  frame {fid}", status_line]
    t_ev, ev = esp.last_event
    if ev:
        lines.append(f"ESP {ev[:58]}  ({time.time() - t_ev:.1f}s ago)")
    y = out.shape[0] - 8 - 16 * (len(lines) - 1)
    for ln in lines:
        (tw, th), _ = cv2.getTextSize(ln, cv2.FONT_HERSHEY_SIMPLEX, 0.42, 1)
        cv2.rectangle(out, (4, y - th - 4), (10 + tw, y + 4), (0, 0, 0), -1)
        cv2.putText(out, ln, (7, y), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
        y += 16
    return out


def _wifi_iface():
    """The WiFi interface name (nmcli first, then /sys/class/net/*/wireless), else None."""
    try:
        r = subprocess.run(["nmcli", "-t", "-f", "DEVICE,TYPE", "device"],
                           capture_output=True, text=True, timeout=5)
        for line in r.stdout.splitlines():
            if ":wifi" in line:
                return line.split(":")[0]
    except Exception:
        pass
    try:
        for name in os.listdir("/sys/class/net"):
            if os.path.exists(f"/sys/class/net/{name}/wireless"):
                return name
    except Exception:
        pass
    return None


def _wifi_joined(iface):
    """True if NetworkManager reports an active connection to ESP_WIFI_SSID on iface."""
    try:
        r = subprocess.run(["nmcli", "-t", "-f", "ACTIVE,SSID", "dev", "wifi", "list", "ifname", iface],
                           capture_output=True, text=True, timeout=5)
        for line in r.stdout.splitlines():
            if line.startswith("yes:") and line.split(":", 1)[1] == ESP_WIFI_SSID:
                return True
    except Exception:
        pass
    return False


def _wifi_rescan(iface, timeout=5):
    try:
        subprocess.run(["nmcli", "dev", "wifi", "rescan", "ifname", iface],
                       capture_output=True, timeout=timeout)
    except Exception:
        pass


def ensure_wifi(attempts=10):
    """Join the ESP's WiFi (same as lane2: up to 10 nmcli attempts). Already on it -> returns at once.
    Never stops the script: after the last attempt it carries on (the ESP link keeps retrying)."""
    print(f"[WiFi] Connecting to '{ESP_WIFI_SSID}' ...")
    iface = _wifi_iface()
    if iface is None:
        print("[WiFi] Could not detect WiFi interface - skipping auto-connect")
        return
    print(f"[WiFi] Using interface: {iface}")
    if _wifi_joined(iface):
        print(f"[WiFi] Already on '{ESP_WIFI_SSID}'")
        return
    print("[WiFi] Scanning for networks...")
    _wifi_rescan(iface, timeout=10)
    time.sleep(3)

    for attempt in range(1, attempts + 1):
        try:
            r = subprocess.run(["nmcli", "dev", "wifi", "connect", ESP_WIFI_SSID, "ifname", iface]
                               + (["password", ESP_WIFI_PASS] if ESP_WIFI_PASS else []),
                               capture_output=True, text=True, timeout=15)
            if r.returncode == 0:
                print(f"[WiFi] Connected (attempt {attempt}/{attempts})")
                return
            if "already" in r.stdout.lower() or "already" in r.stderr.lower():
                print("[WiFi] Already connected")
                return
            print(f"[WiFi] Attempt {attempt}/{attempts}  {(r.stderr or r.stdout).strip()[:60]}")
        except FileNotFoundError:
            print("[WiFi] nmcli not found - join the network yourself")
            break
        except subprocess.TimeoutExpired:
            # the AP was seen but joining stalled: check whether it joined anyway, else try again
            print(f"[WiFi] Attempt {attempt}/{attempts}  nmcli timed out")
            if _wifi_joined(iface):
                print("[WiFi] Connected (after nmcli timeout)")
                return
        except Exception as e:
            print(f"[WiFi] nmcli error: {e}")
            break
        _wifi_rescan(iface)
        time.sleep(2)

    print(f"[WiFi] Could not connect to '{ESP_WIFI_SSID}' via nmcli - continuing anyway "
          f"(is the ESP powered? the ESP link keeps retrying every 2 s)")

class ESPLink:
    def __init__(self, tee=None):
        self._tee       = tee
        self._conn      = None                 # serial.Serial or socket
        self._wlock     = threading.Lock()
        self._replies   = queue.Queue()        # "DONE ..." / "NO ..." / "ABORT ..."
        self._stop      = threading.Event()
        self._open_fail = 0
        self.last_rx     = 0.0
        self.survey      = False               # ESP: survey running -> look for waste
        self.esp_collect = False               # ESP: in a collection stop (Jetson in control)
        self.hold_ev     = threading.Event()
        self.abort_ev    = threading.Event()
        self.resume_ev   = threading.Event()
        self.where = (f"{ESP_HOST}:{ESP_PORT}" if ESP_LINK == "wifi" else ESP_SERIAL_PORT)
        self.last_event = (0.0, "")            # (time, text) of the last command / reply, for the video
        threading.Thread(target=self._reader, daemon=True, name="ESP-rx").start()
        threading.Thread(target=self._pinger, daemon=True, name="ESP-ping").start()
        if ESP_LINK == "wifi":
            threading.Thread(target=self._log_reader, daemon=True, name="ESP-log").start()

    @property
    def connected(self):
        return self._conn is not None and time.time() - self.last_rx < 3.0

    def stop(self):
        self._stop.set()
        self._close()

    # -- link: WiFi (TCP) or serial port -------------------------------------
    def _open(self):
        try:
            if ESP_LINK == "wifi":
                c = socket.create_connection((ESP_HOST, ESP_PORT), timeout=3.0)
                c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                c.settimeout(0.2)
            else:
                c = serial.Serial()
                c.port, c.baudrate, c.timeout = ESP_SERIAL_PORT, ESP_BAUD, 0.2
                c.dtr = False                  # (only matters on a USB adapter: no ESP reset)
                c.rts = False
                c.open()
            self._conn = c
            self._open_fail = 0
            print(f"[ESP] connected ({self.where})")
            return True
        except Exception as e:
            self._open_fail += 1
            if self._open_fail == 1:
                hint = ("on the WaterBot WiFi? ESP powered, JETSON_LINK 2?" if ESP_LINK == "wifi" else
                        "port name? user in group 'dialout'? serial console on that port?")
                print(f"[ESP] cannot connect to {self.where}: {e} - retrying every 2 s ({hint})")
            return False

    def _close(self):
        with self._wlock:
            c, self._conn = self._conn, None
        if c is not None:
            try:
                c.close()
            except Exception:
                pass

    def _read_chunk(self):
        """Some bytes, or b"" if nothing came. Raises when the link is gone."""
        c = self._conn
        if ESP_LINK == "wifi":
            try:
                data = c.recv(1024)
            except socket.timeout:
                return b""
            if not data:
                raise ConnectionError("ESP closed the connection")
            return data
        return c.read(256)

    def send(self, line):
        with self._wlock:
            c = self._conn
            if c is None:
                return False
            try:
                data = (line + "\n").encode()
                if ESP_LINK == "wifi":
                    c.sendall(data)
                else:
                    c.write(data)
            except Exception as e:
                print(f"[ESP] write error: {e}")
                c = None
        if c is None:
            self._close()
            return False
        if line != "CMD:PING":
            print(f"[ESP->] {line}")
            self.last_event = (time.time(), f"-> {line}")
        return True

    def _pinger(self):
        while not self._stop.is_set():
            self.send("CMD:PING")
            time.sleep(PING_INTERVAL_S)

    def _reader(self):
        buf = b""
        while not self._stop.is_set():
            if self._conn is None:
                if not self._open():
                    time.sleep(2.0)
                    continue
                buf = b""
            try:
                chunk = self._read_chunk()
            except Exception as e:
                print(f"[ESP] link lost: {e} - reconnecting")
                self._close()
                continue
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="ignore").strip()
                if line:
                    self._handle(line)

    def _esp_log(self, line):
        if PRINT_ESP_LOG or self._tee is None:
            print(f"[ESP] {line}")
        else:
            self._tee.file_only(f"[ESP] {line}")

    def _log_reader(self):
        """WiFi: the ESP log on its own port -> into the log file."""
        announced = False
        while not self._stop.is_set():
            try:
                s = socket.create_connection((ESP_HOST, ESP_LOG_PORT), timeout=3.0)
                s.settimeout(1.0)
                announced = False
                buf = b""
                while not self._stop.is_set():
                    try:
                        data = s.recv(2048)
                    except socket.timeout:
                        continue
                    if not data:
                        break
                    buf += data
                    while b"\n" in buf:
                        raw, buf = buf.split(b"\n", 1)
                        line = raw.decode(errors="ignore").rstrip("\r")
                        if line:
                            self._esp_log(line)
                s.close()
            except Exception as e:
                if not announced:
                    print(f"[ESP] log port {ESP_HOST}:{ESP_LOG_PORT} not reachable ({e}) - retrying")
                    announced = True
            time.sleep(2.0)

    def _handle(self, line):
        self.last_rx = time.time()
        if not line.startswith("J:"):                   # ESP log line (serial link)
            self._esp_log(line)
            return
        msg = line[2:].strip()
        if msg.startswith("PONG"):
            kv = dict(t.split("=", 1) for t in msg.split()[1:] if "=" in t)
            self.survey      = kv.get("survey") == "1"
            self.esp_collect = kv.get("collect") == "1"
            return
        print(f"[ESP<-] {msg}")
        self.last_event = (time.time(), f"<- {msg}")
        if msg == "SURVEY ON":
            self.survey = True
        elif msg == "SURVEY OFF":
            self.survey = False
        elif msg.startswith("HOLD"):
            self.survey, self.esp_collect = False, True
            self.hold_ev.set()
        elif msg == "RESUME":
            self.esp_collect = False
            self.resume_ev.set()
        elif msg.startswith("ABORT"):
            self.esp_collect = False
            self.abort_ev.set()
            self._replies.put(msg)
        else:
            self._replies.put(msg)                      # DONE ... / NO ...

    # -- commands -----------------------------------------------------------
    def _drain(self):
        while True:
            try:
                self._replies.get_nowait()
            except queue.Empty:
                return

    def request_hold(self, timeout=HOLD_WAIT_S):
        """CMD:DETECTED -> True when the ESP answers J:HOLD (Jetson in control)."""
        self._drain()
        self.hold_ev.clear()
        self.abort_ev.clear()
        self.resume_ev.clear()
        if not self.send("CMD:DETECTED"):
            return False
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.hold_ev.wait(0.05):
                return True
            try:
                msg = self._replies.get_nowait()
                if msg.startswith("NO"):
                    print(f"[ESP] stop refused: {msg}")
                    return False
            except queue.Empty:
                pass
        print("[ESP] no J:HOLD - carrying on looking")
        return False

    def command(self, cmd, what, timeout):
        """Send TURN / FWD / BACK, wait for 'DONE <what> ...'. Returns (ok, reply)."""
        self._drain()
        if not self.send(cmd):
            return False, "not sent (no ESP link)"
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.abort_ev.is_set():
                return False, "ABORT"
            try:
                msg = self._replies.get(timeout=0.1)
            except queue.Empty:
                continue
            if msg.startswith("DONE " + what):
                parts = msg.split()
                return (len(parts) > 2 and parts[2] == "OK"), msg
            if msg.startswith("NO") or msg.startswith("ABORT"):
                return False, msg
        print(f"[ESP] no answer to '{cmd}' within {timeout:.0f} s - sending STOP")
        self.send("CMD:STOP")
        return False, "timeout"


# ----------------------------------------------------------------------------
#  ANGLE / TRACKER
# ----------------------------------------------------------------------------
# + = the waste is RIGHT of straight ahead = CMD:TURN + (the ESP turns to heading + angle,
# compass clockwise = a RIGHT turn). The stream is NOT mirrored: the calibration has the right
# camera at +x (T[0] < 0), so image x grows to the right. The old minus turned the bot the
# wrong way (same fix as ANGLE_SIGN = +1 in stereo_autonomous_combined.py). -1 = old behaviour.
ANGLE_SIGN = +1


def compute_angle(cx, cx0, fx):
    # cx0 = rectified principal point P1[0,2] (not W/2)
    return ANGLE_SIGN * math.degrees(math.atan2(cx - cx0, fx))

class TargetTracker:
    def __init__(self):
        self.targets   = {}
        self.collected = []
        self._lock     = threading.Lock()

    def update(self, detections):
        now = time.time()
        with self._lock:
            for d in detections:
                tid = d['id']
                if tid in self.collected:
                    continue
                self.targets[tid] = {'dist': d['dist'], 'angle': d['angle'],
                                     'conf': d['conf'], 'last_seen': now}
            for tid in list(self.targets):
                if tid in self.collected or now - self.targets[tid]['last_seen'] > TARGET_TIMEOUT_S:
                    del self.targets[tid]
            return sorted(self.targets.items(), key=lambda x: x[1]['dist'])

    def closest_fresh(self, max_age=0.5, max_dist=None):
        """(tid, dist, angle) of the closest target seen in the last max_age s, or None."""
        now = time.time()
        with self._lock:
            best = None
            for tid, t in self.targets.items():
                if now - t['last_seen'] > max_age:
                    continue
                if max_dist is not None and t['dist'] > max_dist:
                    continue
                if best is None or t['dist'] < best[1]:
                    best = (tid, t['dist'], t['angle'])
            return best

    def mark_collected(self, tid):
        with self._lock:
            self.collected.append(tid)
            self.targets.pop(tid, None)
        print(f"  -> Collected ID={tid}  total={len(self.collected)}")


# ----------------------------------------------------------------------------
#  RTSP READER
# ----------------------------------------------------------------------------
class RTSPReader:
    def __init__(self, url, name, map1=None, map2=None, target_shape=None):
        self.name          = name
        self._url          = url
        self._stop         = threading.Event()
        self.map1, self.map2 = map1, map2
        self.target_shape  = target_shape
        self._latest_frame = None
        self._frame_id     = 0
        self._lock         = threading.Lock()
        self._t = threading.Thread(target=self._run, daemon=True, name=f"RTSP-{name}")

    def start(self):
        cap = cv2.VideoCapture(self._url, cv2.CAP_FFMPEG)
        if not cap.isOpened():
            print(f"[{self.name}] ERROR: cannot open {self._url}")
            return False
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self._cap = cap
        self._t.start()
        print(f"[{self.name}] Connected.")
        return True

    @property
    def frame_id(self):
        return self._frame_id

    def read(self):
        with self._lock:
            if self._latest_frame is not None:
                return True, self._latest_frame, self._frame_id
            return False, None, -1

    def read_blocking(self, timeout=5.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self._lock:
                if self._latest_frame is not None:
                    return True, self._latest_frame
            time.sleep(0.05)
        return False, None

    def stop(self):
        self._stop.set()
        if self._t.is_alive():
            self._t.join(timeout=2.0)
        if hasattr(self, '_cap'):
            self._cap.release()

    def _run(self):
        while not self._stop.is_set():
            ok, frame = self._cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            if (self.target_shape is not None and
                    frame.shape[:2] != (self.target_shape[1], self.target_shape[0])):
                frame = cv2.resize(frame, self.target_shape, interpolation=cv2.INTER_AREA)   # as the calibration
            if self.map1 is not None and self.map2 is not None:
                frame = cv2.remap(frame, self.map1, self.map2, cv2.INTER_LINEAR)
            with self._lock:
                self._latest_frame = frame
                self._frame_id    += 1


# ----------------------------------------------------------------------------
#  DISPARITY WORKER
# ----------------------------------------------------------------------------
class DisparityWorker:
    def __init__(self, matchers, Q):
        self._matchers = matchers
        self._Q        = Q
        self._in_q     = queue.Queue(maxsize=1)
        self._result   = (None, None)
        self._lock     = threading.Lock()
        self._stop     = threading.Event()
        self._t        = threading.Thread(target=self._run, daemon=True, name="DisparityWorker")
        self._t.start()

    def submit(self, gl_full, gr_full):
        if self._in_q.full():
            try:
                self._in_q.get_nowait()
            except queue.Empty:
                pass
        self._in_q.put((gl_full.copy(), gr_full.copy()))

    def get(self):
        with self._lock:
            return self._result

    def stop(self):
        self._stop.set()
        self._t.join(timeout=3.0)

    def _run(self):
        while not self._stop.is_set():
            try:
                gl_full, gr_full = self._in_q.get(timeout=0.1)
            except queue.Empty:
                continue
            H, W = gl_full.shape
            half_W, half_H = W // 2, H // 2
            gl_small = cv2.resize(gl_full, (half_W, half_H), interpolation=cv2.INTER_LINEAR)
            gr_small = cv2.resize(gr_full, (half_W, half_H), interpolation=cv2.INTER_LINEAR)
            lm, rm, wls = self._matchers
            dL_small = lm.compute(gl_small, gr_small)
            if wls is not None and rm is not None:
                dR_small = rm.compute(gr_small, gl_small)
                disp_small = wls.filter(dL_small, gl_small,
                                        disparity_map_right=dR_small).astype(np.float32) / 16.0
            else:
                disp_small = dL_small.astype(np.float32) / 16.0
            scale    = W / half_W
            disp_f32 = cv2.resize(disp_small, (W, H), interpolation=cv2.INTER_LINEAR) * scale
            depth    = _disp_to_depth(disp_f32, self._Q)
            with self._lock:
                self._result = (disp_f32, depth)


# ----------------------------------------------------------------------------
#  CALIBRATION / MATCHER / DEPTH
# ----------------------------------------------------------------------------
def load_calibration(path):
    if not os.path.exists(path):
        print(f"ERROR: {path} not found")
        sys.exit(1)
    raw = np.load(path)

    def get(a, b=None):
        if a in raw:
            return raw[a]
        if b and b in raw:
            return raw[b]
        raise KeyError(a)

    K0 = get('K0', 'mtx_left');  d0 = get('d0', 'dist_left')
    K1 = get('K1', 'mtx_right'); d1 = get('d1', 'dist_right')
    R1 = get('R1'); R2 = get('R2'); P1 = get('P1'); P2 = get('P2'); Q = get('Q')
    W, H = tuple(int(x) for x in get('img_shape'))
    map1L, map2L = cv2.initUndistortRectifyMap(K0, d0, R1, P1, (W, H), cv2.CV_32F)
    map1R, map2R = cv2.initUndistortRectifyMap(K1, d1, R2, P2, (W, H), cv2.CV_32F)
    baseline = abs(float(P2[0, 3])) / float(P1[0, 0])
    f_rect   = float(P1[0, 0])
    cx0      = float(P1[0, 2])
    print(f"\n-- Calibration: {W}x{H}  fx={f_rect:.1f}  baseline={baseline*100:.1f}cm  cx0={cx0:.1f}px")
    return dict(W=W, H=H, Q=Q, map1L=map1L, map2L=map2L, map1R=map1R, map2R=map2R,
                baseline=baseline, fx=f_rect, cx0=cx0)


def build_matcher():
    lm = cv2.StereoSGBM_create(
        minDisparity=MIN_DISP, numDisparities=NUM_DISP, blockSize=BLOCK_SIZE,
        P1=8*3*BLOCK_SIZE**2, P2=32*3*BLOCK_SIZE**2,
        disp12MaxDiff=2, uniquenessRatio=8,
        speckleWindowSize=150, speckleRange=2,
        preFilterCap=31, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
    if USE_WLS and HAS_WLS:
        rm  = ximgproc.createRightMatcher(lm)
        wls = ximgproc.createDisparityWLSFilter(lm)
        wls.setLambda(WLS_LAMBDA)
        wls.setSigmaColor(WLS_SIGMA)
        print("Disparity: SGBM + WLS")
        return lm, rm, wls
    print("Disparity: SGBM only")
    return lm, None, None


def _disp_to_depth(disp, Q):
    pts   = cv2.reprojectImageTo3D(disp, Q)
    depth = pts[:, :, 2].copy()
    depth[disp <= 1.0]         = 0.0
    depth[~np.isfinite(depth)] = 0.0
    depth[depth <= 0]          = 0.0
    depth[depth > 50.0]        = 0.0
    return depth


def bbox_dist(depth, x1, y1, x2, y2):
    H, W = depth.shape
    x1, y1 = max(0, int(x1)), max(0, int(y1))
    x2, y2 = min(W, int(x2)), min(H, int(y2))
    if x2 <= x1 or y2 <= y1:
        return None, 0.0
    bh  = y2 - y1
    roi = depth[y1 + int(bh * 0.20):y1 + int(bh * 0.80), x1:x2]
    valid = roi[(roi > 0.2) & (roi < 40.0)]
    cov = 100.0 * valid.size / max(roi.size, 1)
    if valid.size < 8:
        return None, cov
    sv = np.sort(valid.ravel())
    n  = max(1, int(len(sv) * 0.30))
    return float(np.median(sv[:n])), cov


def load_roi(side="left"):
    if os.path.exists(ROI_FILE):
        try:
            with open(ROI_FILE) as f:
                poly = json.load(f).get(f"{side}_roi")
            if poly:
                print(f"[ROI] loaded {side} from {ROI_FILE}")
                return poly
        except Exception:
            pass
    return ROI_NORM_POLYGON


# ----------------------------------------------------------------------------
#  DETECTOR  (YOLO boxes -> waste with distance + angle, depth cache as before)
# ----------------------------------------------------------------------------
class Detector:
    def __init__(self, calib, roi_poly):
        self.calib       = calib
        self.roi_poly    = roi_poly
        self._dist_cache = {}       # tid -> {'ts','dist','samples','na_since'}
        self.anon_target = None     # depth seen on a frame without a track ID
        self.last_boxes  = []       # for drawing: (x1, y1, x2, y2, text, colour, thickness)
        self.last_count  = 0        # bottles inside the ROI this frame

    def process(self, result, dep, conf, now):
        """-> list of detections {'id','dist','angle','conf','cov'} inside the ROI with depth."""
        detections, boxes = [], []
        self.last_count = 0
        if result is None or result.boxes is None:
            self.last_boxes = boxes
            return detections
        for box in result.boxes:
            if int(box.cls[0]) != BOTTLE_CLASS:
                continue
            conf_val = float(box.conf[0])
            if conf_val < conf:
                continue
            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
            if self.roi_poly is not None:
                if cv2.pointPolygonTest(self.roi_poly, (float((x1 + x2) / 2), float(y2)), False) < 0:
                    boxes.append((x1, y1, x2, y2, "1-cam", (150, 150, 150), 1))   # left camera only: no depth
                    continue
            self.last_count += 1
            cx  = (x1 + x2) / 2.0
            ang = compute_angle(cx, self.calib['cx0'], self.calib['fx'])
            tid = int(box.id[0]) if box.id is not None else None

            if tid is None:                                  # no track ID yet: keep its depth
                if dep is not None:
                    d, cov = bbox_dist(dep, x1, y1, x2, y2)
                    if d is not None and cov >= DIST_MIN_COVERAGE:
                        self.anon_target = {'dist': d, 'angle': ang, 'ts': now}
                        boxes.append((x1, y1, x2, y2, f"? {conf_val:.0%} {d:.2f}m {ang:+.0f}d",
                                      (0, 165, 255), 2))
                continue
            if dep is None:
                boxes.append((x1, y1, x2, y2, f"ID{tid} {conf_val:.0%} (no depth yet)", (80, 80, 80), 2))
                continue

            dist, cov = bbox_dist(dep, x1, y1, x2, y2)
            c = self._dist_cache.setdefault(tid, {'ts': 0.0, 'dist': 0.0, 'na_since': 0.0,
                                                  'samples': deque(maxlen=DIST_CACHE_HISTORY)})
            if dist is not None and cov >= DIST_MIN_COVERAGE:
                if len(c['samples']) >= 3:
                    med = float(np.median(list(c['samples'])))
                    if dist > med * DIST_OUTLIER_RATIO:      # only far jumps are noise
                        dist = med
                c['ts'], c['dist'] = now, dist
                c['samples'].append(dist)
            else:
                if c['na_since'] == 0.0:
                    c['na_since'] = now
                if c['dist'] > 0 and now - c['ts'] < DIST_CACHE_GRACE_S:
                    if now - c['na_since'] > DIST_NA_SUSTAINED_S:
                        boxes.append((x1, y1, x2, y2, f"ID{tid} {conf_val:.0%} N/A ({cov:.0f}%)", (80, 80, 80), 2))
                        continue                             # cache too old to drive by
                    dist = c['dist']
                elif (self.anon_target is not None and c['dist'] == 0
                      and now - self.anon_target['ts'] < 0.5):
                    dist = self.anon_target['dist']          # seed from the frame just before
                    c['ts'], c['dist'] = now, dist
                    c['samples'].append(dist)
                else:
                    boxes.append((x1, y1, x2, y2, f"ID{tid} {conf_val:.0%} N/A ({cov:.0f}%)", (80, 80, 80), 2))
                    continue
            c['na_since'] = 0.0
            detections.append({'id': tid, 'dist': dist, 'angle': ang, 'conf': conf_val, 'cov': cov})
            if dist <= COLLECT_MAX_DIST_M:                   # close enough to stop the survey for
                boxes.append((x1, y1, x2, y2, f">>>ID{tid} {conf_val:.0%} {dist:.2f}m {ang:+.1f}d",
                              (0, 255, 255), 3))
            else:
                boxes.append((x1, y1, x2, y2, f"ID{tid} {conf_val:.0%} {dist:.2f}m {ang:+.0f}d",
                              dist_color(dist), 2))
        self.last_boxes = boxes
        return detections


# ----------------------------------------------------------------------------
#  MAIN
# ----------------------------------------------------------------------------
def main():
    start_stamp = datetime.now().strftime("%d-%m-%y_%H-%M-%S")
    log_name = f"log_{start_stamp}.txt"
    tee = TeeLogger(log_name)
    sys.stdout = tee
    print("=" * 62)
    print("  Ecofloater Stage 11 - Jetson waste collector")
    print("=" * 62)
    print(f"[Logger] {log_name}")

    if ESP_LINK == "serial" and serial is None:
        print("ERROR: pip install pyserial")
        sys.exit(1)
    if ESP_LINK == "wifi" and ESP_WIFI_AUTOCONNECT:
        ensure_wifi()
    try:
        from ultralytics import YOLO
    except ImportError:
        print("ERROR: pip install ultralytics")
        sys.exit(1)

    esp = ESPLink(tee)

    calib = load_calibration(CALIB_FILE)
    W, H  = calib['W'], calib['H']
    disp_worker = DisparityWorker(build_matcher(), calib['Q'])
    print(f"Loading YOLO: {YOLO_MODEL} ...")
    model = YOLO(YOLO_MODEL, task='detect')
    print("YOLO ready.")

    rl = RTSPReader(RTSP_LEFT,  "Left",  calib['map1L'], calib['map2L'], (W, H))
    rr = RTSPReader(RTSP_RIGHT, "Right", calib['map1R'], calib['map2R'], (W, H))
    if not rl.start() or not rr.start():
        rl.stop(); rr.stop(); disp_worker.stop(); esp.stop()
        sys.exit(1)
    for _ in range(20):
        ok_l, _ = rl.read_blocking(timeout=0.5)
        ok_r, _ = rr.read_blocking(timeout=0.5)
        if ok_l and ok_r:
            break
    else:
        print("ERROR: no camera frames.")
        rl.stop(); rr.stop(); disp_worker.stop(); esp.stop()
        sys.exit(1)

    # ROI = only where BOTH cameras see the scene and SGBM gives depth
    band = 2 * (MIN_DISP + NUM_DISP + BLOCK_SIZE // 2) + 8          # 208 px with NUM_DISP=96
    y0, y1 = int(0.15 * H), int(0.95 * H) - 1
    roi_overlap = np.array([[band, y0], [W - 9, y0], [W - 9, y1], [band, y1]], np.int32)
    roi_poly = roi_overlap if USE_ROI else None
    print(f"[ROI] stereo-overlap ROI x={band}..{W-9}  y={y0}..{y1}")

    recorder = None
    if RECORD_VIDEO:
        recorder = VideoRecorder(start_stamp, (2 * W, H))          # LEFT | RIGHT side by side
        if not recorder.ok:
            recorder = None

    tracker  = TargetTracker()
    detector = Detector(calib, roi_poly)

    conf           = CONF_THRESH
    show_disp      = SHOW_DISPARITY
    detect_streak  = 0
    cooldown_until = 0.0
    collector      = None             # the collection thread
    last_fid       = -1
    fps, t_fps, fc = 0.0, time.time(), 0
    last_wait_log  = 0.0

    # ------------------------------------------------------------------
    #  COLLECTION (runs in its own thread while the main loop keeps detecting)
    # ------------------------------------------------------------------
    def aborted():
        return esp.abort_ev.is_set()

    def settle(wait_s, label):
        print(f"  [settle/{label}] {wait_s:.1f}s")
        end = time.time() + wait_s
        while time.time() < end and not aborted():
            time.sleep(0.05)

    def flush_frames(n=3, timeout=3.0):
        """Wait for n NEW camera frames, so nothing seen during the return trip is reused."""
        start_fid, t0 = rl.frame_id, time.time()
        while rl.frame_id < start_fid + n and time.time() - t0 < timeout:
            time.sleep(0.05)
        detector.anon_target = None

    def stabilise(wait_s, label, fallback_dist=None, fallback_angle=None):
        """Median of fresh readings of the CLOSEST target over wait_s. -> (dist, angle, tid)."""
        print(f"  [stabilise/{label}] {wait_s:.1f}s ...")
        sd, sa, ids = [], [], []
        end = time.time() + wait_s
        while time.time() < end and not aborted():
            time.sleep(PRE_MOVE_SAMPLE_INTERVAL_S)
            best = tracker.closest_fresh(max_age=0.5)
            if best is not None:
                tid, d, a = best
            elif detector.anon_target is not None and time.time() - detector.anon_target['ts'] < 2.0:
                tid, d, a = -1, detector.anon_target['dist'], detector.anon_target['angle']
            else:
                continue
            if not sd or abs(d - sd[-1]) <= PRE_MOVE_MAX_JUMP_M:
                sd.append(d); sa.append(a); ids.append(tid)
        if len(sd) < STABILISE_MIN_SAMPLES:
            if not sd and fallback_dist is not None and fallback_dist <= CLOSE_RANGE_DIRECT_MOVE_M:
                print(f"  [stabilise/{label}] n=0 - very close ({fallback_dist:.2f}m), "
                      f"using the last distance")
                return fallback_dist, (fallback_angle or 0.0), -1
            print(f"  [stabilise/{label}] only n={len(sd)} - target lost")
            return None, None, None
        d, a = float(np.median(sd)), float(np.median(sa))
        tid = max(set(ids), key=ids.count)
        print(f"  [stabilise/{label}] n={len(sd)}  dist={d:.2f}m  angle={a:+.1f}deg  ID={tid}")
        return d, a, tid

    def move_timeout(m):
        return m / ESP_MOVE_M_PER_SEC * 3.0 + 40.0

    def approach(d0, a0):
        """One waste: stabilise, turn, stabilise, FWD, BACK. -> 'ok' / 'lost' / 'fail' / 'abort'."""
        dist, ang, tid = stabilise(INITIAL_STABILIZE_S, "initial", d0, a0)
        if aborted():
            return "abort"
        if dist is None:
            return "lost"
        first_dist = dist

        if abs(ang) > ANGLE_THRESH and dist > CLOSE_RANGE_NO_TURN_M:
            for k in range(2):                               # turn + at most one correction
                ok, msg = esp.command(f"CMD:TURN {ang:.1f}", "TURN", TURN_TIMEOUT_S)
                if aborted():
                    return "abort"
                if not ok and "TIMEOUT" not in msg:
                    print(f"  [approach] turn failed: {msg}")
                    return "fail"
                settle(POST_TURN_SETTLE_S, "post-turn")
                dist, ang, tid = stabilise(PRE_MOVE_STABILIZE_S, "post-turn", first_dist, 0.0)
                if aborted():
                    return "abort"
                if dist is None:
                    return "lost"
                if abs(ang) <= ANGLE_THRESH:
                    break
                print(f"  [approach] still {ang:+.1f}deg off - correction turn")

        dist, ang, tid = stabilise(PRE_MOVE_STABILIZE_S, "pre-move", first_dist, 0.0)
        if aborted():
            return "abort"
        if dist is None:
            return "lost"
        fwd = min(dist + MOVE_EXTRA_M, FWD_MAX_M)
        ok_f, msg_f = esp.command(f"CMD:FWD {fwd:.2f}", "FWD", move_timeout(fwd))
        if aborted():
            return "abort"
        print(f"  [approach] forward: {msg_f}")
        settle(POST_MOVE_SETTLE_S, "post-move")
        if ok_f and tid is not None and tid >= 0:
            tracker.mark_collected(tid)

        ok_b, msg_b = esp.command("CMD:BACK", "BACK", move_timeout(fwd))   # back to the FWD start
        if aborted():
            return "abort"
        print(f"  [approach] back: {msg_b}")
        settle(POST_MOVE_SETTLE_S, "post-back")
        flush_frames()
        return "ok" if (ok_f and ok_b) else "fail"

    def collect_session(need_hold=True):
        nonlocal cooldown_until
        if need_hold:
            if not esp.request_hold():
                cooldown_until = time.time() + 2.0
                return
        else:
            esp.abort_ev.clear()
            esp.resume_ev.clear()
        print("\n=== WASTE STOP: survey paused, Jetson in control ===")
        settle(HOLD_SETTLE_S, "stop")
        tries = 0
        while tries < MAX_PICKUPS_PER_STOP and not aborted():
            t_end, best = time.time() + TARGET_WAIT_S, None
            while time.time() < t_end and not aborted():
                best = tracker.closest_fresh(max_age=0.5, max_dist=COLLECT_MAX_DIST_M)
                if best is not None:
                    break
                time.sleep(0.1)
            if aborted():
                break
            if best is None:
                print("  [collect] no (more) waste in view")
                break
            tries += 1
            tid, d, a = best
            print(f"\n  [collect] #{tries}: ID={tid}  {d:.2f}m  {a:+.1f}deg")
            res = approach(d, a)
            if res in ("abort", "fail"):
                break
        if aborted():
            print("=== WASTE STOP aborted by the ESP - waiting for the survey ===\n")
            cooldown_until = time.time() + DETECT_COOLDOWN_S
            return
        print("=== Collection done: ESP turns back and resumes the survey ===")
        esp.resume_ev.clear()
        esp.send("CMD:DONE")
        t0 = time.time()
        while time.time() - t0 < 40.0 and not esp.resume_ev.is_set() and not aborted():
            time.sleep(0.1)
        if not esp.resume_ev.is_set():
            print("[collect] no J:RESUME from the ESP (check QGC)")
        cooldown_until = time.time() + DETECT_COOLDOWN_S

    def start_collector(need_hold):
        nonlocal collector
        collector = threading.Thread(target=collect_session, args=(need_hold,),
                                     daemon=True, name="Collector")
        collector.start()

    print("\nWaiting for the ESP: QGC Arm + Auto starts the survey (J:SURVEY ON)")
    print("-" * 62)

    # ------------------------------------------------------------------
    #  MAIN LOOP: frames -> depth -> YOLO -> targets -> stop the survey?
    # ------------------------------------------------------------------
    try:
        while True:
            ok_l, rect_l, fid = rl.read()
            ok_r, rect_r, _   = rr.read()
            if not ok_l or not ok_r:
                time.sleep(0.005)
                continue
            if fid == last_fid:
                time.sleep(0.001)
                continue
            last_fid = fid

            gl = cv2.cvtColor(rect_l, cv2.COLOR_BGR2GRAY)
            gr = cv2.cvtColor(rect_r, cv2.COLOR_BGR2GRAY)
            disp_worker.submit(gl, gr)
            disp, dep = disp_worker.get()

            raw = model.track(rect_l, conf=conf, classes=[BOTTLE_CLASS], persist=True, verbose=False)
            result = raw[0] if isinstance(raw, list) else raw
            now = time.time()
            detections = detector.process(result, dep, conf, now)
            tracker.update(detections)

            busy = collector is not None and collector.is_alive()
            in_range = any(d['dist'] <= COLLECT_MAX_DIST_M for d in detections)

            # this script was restarted while the ESP is still in a waste stop: take over again
            if not busy and esp.esp_collect and not esp.survey:
                print("[collect] ESP is waiting in a waste stop - taking over")
                start_collector(need_hold=False)
                busy = True

            if esp.survey and not busy and now >= cooldown_until:
                detect_streak = detect_streak + 1 if in_range else 0
                if detect_streak >= DETECT_CONFIRM_FRAMES:
                    detect_streak = 0
                    d0 = min(detections, key=lambda d: d['dist'])
                    print(f"\n[detect] waste ID={d0['id']} {d0['dist']:.2f}m {d0['angle']:+.1f}deg "
                          f"- stopping the survey")
                    start_collector(need_hold=True)
                    busy = True
            else:
                detect_streak = 0

            if not esp.connected and now - last_wait_log > 10.0:
                last_wait_log = now
                print(f"[ESP] no data from the ESP ({esp.where})")

            # ---- display ----
            fc += 1
            if fc % 10 == 0:
                fps, t_fps = 10.0 / (time.time() - t_fps), time.time()
            if SHOW_WINDOW or recorder is not None:
                state = ("COLLECTING" if busy else "SURVEY - looking" if esp.survey
                         else "IDLE (survey off)")
                link = "ESP ok" if esp.connected else "ESP ---"
                ann_l = draw_left(rect_l, detector.roi_poly, detector.last_boxes, detector.last_count)
                ann_r = draw_right(rect_r, fid, f"{state}  |  {link}  |  FPS {fps:.1f}  conf {conf:.2f}", esp)
                combined = np.hstack([ann_l, ann_r])
                if recorder is not None:
                    recorder.push(combined)
            if SHOW_WINDOW:
                cv2.imshow("Ecofloater Jetson", cv2.resize(combined, None, fx=DISPLAY_SCALE, fy=DISPLAY_SCALE))
                if show_disp and disp is not None:
                    v = disp[disp > 0]
                    lo = float(np.percentile(v, 2)) if v.size else 0.0
                    hi = float(np.percentile(v, 98)) if v.size else 1.0
                    dc = cv2.applyColorMap((np.clip((disp - lo) / max(hi - lo, 1e-6), 0, 1) * 255)
                                           .astype(np.uint8), cv2.COLORMAP_TURBO)
                    cv2.imshow("Disparity", cv2.resize(dc, None, fx=DISPLAY_SCALE, fy=DISPLAY_SCALE))
                key = cv2.waitKey(1) & 0xFF
                if key in (ord('c'), ord('C')) and detector.roi_poly is not None:
                    detector.roi_poly = None
                    print("[ROI] OFF - all left-camera detections used (outside the overlap: no depth)")
                elif key in (ord('r'), ord('R')) and detector.roi_poly is None:
                    detector.roi_poly = roi_overlap
                    print("[ROI] ON - stereo overlap only")
                if key == ord('q'):
                    break
                elif key == ord('d'):
                    show_disp = not show_disp
                    if not show_disp:
                        cv2.destroyWindow("Disparity")
                elif key in (ord('+'), ord('=')):
                    conf = min(0.95, conf + 0.05); print(f"conf: {conf:.2f}")
                elif key == ord('-'):
                    conf = max(0.10, conf - 0.05); print(f"conf: {conf:.2f}")
    except KeyboardInterrupt:
        print("\n[quit] Ctrl-C")

    # ---- quit: never leave the bot waiting for us ----
    if collector is not None and collector.is_alive():
        esp.send("CMD:ABORT")
    if recorder is not None:
        recorder.stop()
    rl.stop(); rr.stop(); disp_worker.stop()
    time.sleep(0.3)
    esp.stop()
    cv2.destroyAllWindows()
    print("Done.")
    tee.close()


if __name__ == "__main__":
    main()