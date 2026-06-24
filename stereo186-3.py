"""
stereo_autonomous_combined.py
-------------------------------
Autonomous waste collection using stereo cameras.
Communicates with ESP32 over WiFi TCP (ESP hosts the AP + TCP server).

Combines:
  - Full ROI drawing UI, DisparityWorker, RTSPReader, calibration, drawing
    from stereo_autonomous_updated.py (the longer file)
  - Navigation logic (stabilise -> turn -> post-turn stabilise -> move),
    send_turn_interruptible, _nav_lock thread-safety, and scan logic
    from stereo_autonomous.py (the shorter file)

Navigation flow:
  1. Detect all waste inside ROI (LEFT camera)
  2. Pick closest (sorted_targets[0])
  3. Stabilise dist+angle 1.5s (median sampling, fresh last_seen check)
  4. If |angle| > ANGLE_THRESH: turn, settle 1.5s, re-stabilise,
     optional correction turn, pre-move stabilise 1.0s, move
  5. Else: pre-move stabilise 1.0s, move
  6. Mark collected, pick next
  7. ROI empty: scan 15deg steps up to 360deg (interruptible via
     send_turn_interruptible + settle loop)

Controls:
    q       quit
    d       toggle disparity window
    e       toggle epipolar lines
    i       toggle debug
    +/-     confidence threshold
    S       draw left ROI
    R       draw right ROI
    c       clear ROI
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
import socket
import subprocess
from datetime import datetime
from collections import deque

try:
    from ultralytics import YOLO
except ImportError:
    print("ERROR: pip install ultralytics"); sys.exit(1)

try:
    import cv2.ximgproc as ximgproc
    HAS_WLS = True
except ImportError:
    HAS_WLS = False
    print("INFO: WLS disabled")


# ----------------------------------------------------------------------------
#  CONFIGURATION
# ----------------------------------------------------------------------------

RTSP_LEFT  = ("rtsp://admin:Scrapify%40123@192.168.1.102:554/"
              "cam/realmonitor?channel=1&subtype=1&unicast=true&proto=Onvif")
RTSP_RIGHT = ("rtsp://admin:Scrapify%40123@192.168.1.103:554/"
              "cam/realmonitor?channel=1&subtype=1&unicast=true&proto=Onvif")

CALIB_FILE   = "stereo_calib_cl11.npz"
YOLO_MODEL   = "yolo11x.pt"
BOTTLE_CLASS = 39
CONF_THRESH  = 0.25

# SGBM tuned for cl5 (fx=419, baseline=14.95cm)
NUM_DISP   = 128
BLOCK_SIZE = 9
MIN_DISP   = 0
USE_WLS    = True
WLS_LAMBDA = 8000
WLS_SIGMA  = 1.5

# Navigation
ANGLE_THRESH    = 5.0   # deg — turn only if angle beyond this
CLOSE_RANGE_NO_TURN_M = 0.15  # m  — skip alignment turn within this distance;
                              #       at close range the large bounding-box shifts
                              #       outside the ROI after a rotation and the
                              #       small lateral offset is negligible.
CLOSE_RANGE_DIRECT_MOVE_M = 0.40  # m  — if stabilise gets n=0 (YOLO can't see
                              #       the target because it's right under the
                              #       camera), trust the last-known dist and
                              #       proceed rather than aborting the maneuver.
DONE_TIMEOUT_S  = 20.0   # max wait for ESP DONE response

# WiFi / TCP
ESP_HOST               = "192.168.4.1"
ESP_PORT               = 4210
ESP_RECONNECT_INTERVAL = 3.0

# WiFi auto-connect
WIFI_SSID     = "WaterBot"
WIFI_PASSWORD = "jetson"

# Display
DISPLAY_SCALE  = 0.65
SHOW_DISPARITY = True
EPIPOLAR_LINES = True
MAX_DIST_M     = 10.0

# ROI
USE_ROI          = True
ROI_NORM_POLYGON = [(0.10, 0.15), (0.90, 0.15), (0.90, 0.95), (0.10, 0.95)]
ROI_FILE         = "roi_config.json"

# Scan
SCAN_STEP_DEG       = 15.0
SCAN_MAX_DEG        = 210.0
SCAN_STARTUP_GRACE  = 5.0
TARGET_TIMEOUT_S    = 5.0
RAW_SEEN_HOLD_S     = 0.8
MAX_DEPTH_WAIT_TRIES = 3

# Search pattern (runs after a full 210° scan finds nothing)
# Cleaner split-scan routine:
#   Level 1: home -> forward-left -> home -> forward-right -> home
#   Level 2: advance forward, then repeat the same sequence from the new home
# NOTE: backward moves require the ESP firmware to handle CMD:MOVE with a
#       negative distance value (e.g.  CMD:MOVE -0.30  → reverse 0.30 m).
SEARCH_POSITION_MOVE_M   = 0.30   # m   — short forward move at each side pose
SEARCH_LEVEL_ADVANCE_M   = 0.60   # m   — step forward to create the next home
SEARCH_SETTLE_S          = 0.8    # s   — pause between sub-moves to check for targets

# Stabilisation
INITIAL_STABILIZE_S        = 1.0   # was 1.5s — n≈10 samples still well above minimum
PRE_MOVE_STABILIZE_S       = 0.6   # was 1.0s — n≈6 samples > STABILISE_MIN_SAMPLES
PRE_MOVE_SAMPLE_INTERVAL_S = 0.10   # how often to sample inside stabilise()
PRE_MOVE_MAX_JUMP_M        = 0.35
STABILISE_MIN_SAMPLES      = 3      # minimum accepted samples; fewer = unreliable
                                    # median and the bot must abort the maneuver

# Settle durations (all in seconds) — centralised for easy tuning
NAV_POST_TURN_SETTLE_S     = 0.8   # was 1.5s — motor stops in ~0.3s; 5s cache covers depth
NAV_POST_MOVE_SETTLE_S     = 1.0   # was 1.5s — keep slightly longer for collection check
SCAN_STEP_SETTLE_S         = 0.8   # was 1.5s — each scan step was burning ~2s total
# Two separate timers after a scan interrupt / abort:
#   NAV_SETTLE: how long the bot needs to physically stop before nav starts
#   RESTART_BLOCK: how long scan is blocked regardless of YOLO / depth state.
#   RESTART_BLOCK must be >= depth recovery time (cache + anon fixes reduced this).
POST_SCAN_NAV_SETTLE_S     = 1.8   # was 3.0s — faster with improved depth handling
POST_SCAN_RESTART_BLOCK_S  = 4.0   # was 7.0s — cache + anon seeding cuts recovery time

DEBUG_DETECTION_REASONS = True

# Depth / detection reliability
DIST_CACHE_GRACE_S   = 5.0    # s  — reuse last valid depth within this window.
                              #       Must exceed turn_time + POST_TURN_SETTLE so cached
                              #       depth survives through a post-turn re-stabilise.
                              #       For a 90° turn (~2.5s) + 0.8s settle + 0.6s gather
                              #       = 3.9s — 5.0s gives comfortable headroom.
DIST_CACHE_HISTORY   = 8      # per-track samples kept for outlier detection
DIST_OUTLIER_RATIO   = 2.2    # reject depth if > ratio × recent median
DIST_MIN_COVERAGE    = 12.0   # % — minimum bbox-pixel coverage to trust depth

# Navigation detection-loss watchdog  →  STOP ESP if target disappears
NAV_LOSS_GRACE_FRAMES = 3     # frames of no detection before logging a warning
NAV_LOSS_STOP_FRAMES  = 4     # was 8 — stop quickly when target leaves frame

# How long to wait for depth to recover when object is visible but depth fails.
# After this duration of persistent depth failure the hold is released so scan
# can continue (object may be too close / outside stereo range).
DEPTH_FAIL_TIMEOUT_S = 1.5   # was 2.5s

COCO_NAMES = [
    'person','bicycle','car','motorcycle','airplane','bus','train','truck','boat',
    'traffic light','fire hydrant','stop sign','parking meter','bench','bird','cat',
    'dog','horse','sheep','cow','elephant','bear','zebra','giraffe','backpack',
    'umbrella','handbag','tie','suitcase','frisbee','skis','snowboard','sports ball',
    'kite','baseball bat','baseball glove','skateboard','surfboard','tennis racket',
    'bottle','wine glass','cup','fork','knife','spoon','bowl','banana','apple',
    'sandwich','orange','broccoli','carrot','hot dog','pizza','donut','cake','chair',
    'couch','potted plant','bed','dining table','toilet','tv','laptop','mouse',
    'remote','keyboard','cell phone','microwave','oven','toaster','sink',
    'refrigerator','book','clock','vase','scissors','teddy bear','hair drier',
    'toothbrush'
]


# ----------------------------------------------------------------------------
#  TIMESTAMPED FILE LOGGER  (tees stdout → log_DD-MM-YY_HH-MM-SS.txt)
# ----------------------------------------------------------------------------

class TeeLogger:
    """Redirects sys.stdout so every printed line is also written to a log file
    with a [DD-MM-YY/HH-MM-SS] timestamp prefix."""

    def __init__(self, filepath):
        self._terminal = sys.__stdout__
        self._file     = open(filepath, 'w', buffering=1, encoding='utf-8')
        self._buf      = ''
        self._lock     = threading.Lock()
        # Write session header
        ts = datetime.now().strftime('%d-%m-%y/%H-%M-%S')
        self._file.write(f"[{ts}] === SESSION START  log={filepath} ===\n")

    def write(self, msg):
        self._terminal.write(msg)
        with self._lock:
            self._buf += msg
            while '\n' in self._buf:
                line, self._buf = self._buf.split('\n', 1)
                ts = datetime.now().strftime('%d-%m-%y/%H-%M-%S')
                self._file.write(f"[{ts}] {line}\n")

    def flush(self):
        self._terminal.flush()
        self._file.flush()

    def close(self):
        with self._lock:
            if self._buf:
                ts = datetime.now().strftime('%d-%m-%y/%H-%M-%S')
                self._file.write(f"[{ts}] {self._buf}\n")
                self._buf = ''
        ts = datetime.now().strftime('%d-%m-%y/%H-%M-%S')
        self._file.write(f"[{ts}] === SESSION END ===\n")
        self._file.close()
        sys.stdout = self._terminal


# ----------------------------------------------------------------------------
#  WiFi AUTO-CONNECT
# ----------------------------------------------------------------------------

def ensure_wifi():
    print(f"[WiFi] Connecting to '{WIFI_SSID}' ...")

    iface = None
    try:
        result = subprocess.run(
            ["nmcli", "-t", "-f", "DEVICE,TYPE", "device"],
            capture_output=True, text=True, timeout=5
        )
        for line in result.stdout.splitlines():
            if ":wifi" in line:
                iface = line.split(":")[0]
                break
    except Exception:
        pass

    if iface is None:
        try:
            for name in os.listdir("/sys/class/net"):
                if os.path.exists(f"/sys/class/net/{name}/wireless"):
                    iface = name
                    break
        except Exception:
            pass

    if iface is None:
        print("[WiFi] Could not detect WiFi interface — skipping auto-connect")
        return

    print(f"[WiFi] Using interface: {iface}")
    print("[WiFi] Scanning for networks...")
    try:
        subprocess.run(
            ["nmcli", "dev", "wifi", "rescan", "ifname", iface],
            capture_output=True, timeout=10
        )
        time.sleep(3)
    except Exception:
        pass

    for attempt in range(10):
        try:
            result = subprocess.run(
                ["nmcli", "dev", "wifi", "connect", WIFI_SSID,
                 "ifname", iface] +
                (["password", WIFI_PASSWORD] if WIFI_PASSWORD else []),
                capture_output=True, text=True, timeout=15
            )
            if result.returncode == 0:
                print("[WiFi] Connected"); return
            if "already" in result.stdout.lower() or "already" in result.stderr.lower():
                print("[WiFi] Already connected"); return
            print(f"[WiFi] Attempt {attempt+1}/10  {result.stderr.strip()[:60]}")
            subprocess.run(["nmcli", "dev", "wifi", "rescan", "ifname", iface],
                           capture_output=True, timeout=5)
            time.sleep(2)
        except FileNotFoundError:
            break
        except Exception as e:
            print(f"[WiFi] nmcli error: {e}"); break

    print("[WiFi] Could not connect via nmcli — continuing anyway")


# ----------------------------------------------------------------------------
#  ANGLE
# ----------------------------------------------------------------------------

def compute_angle(cx, cx0, fx):
    # cx0 is the rectified principal-point x from P1[0,2].
    # Using the true principal point instead of frame_w/2 removes a systematic
    # angular bias (typically 1-3 deg for these cameras).
    # Negated because the RTSP stream is horizontally mirrored: without the
    # negation a physical left-side object appears at high cx and the bot
    # would turn the wrong way.
    return -math.degrees(math.atan2(cx - cx0, fx))


# ----------------------------------------------------------------------------
#  ESP WiFi TCP COMMANDER
#  Includes send_turn_interruptible from stereo_autonomous.py
# ----------------------------------------------------------------------------

class ESPCommander:
    def __init__(self, host=ESP_HOST, port=ESP_PORT, verbose=True):
        self.host       = host
        self.port       = port
        self.verbose    = verbose
        self._sock      = None
        self._sock_lock = threading.Lock()
        self._cmd_lock  = threading.Lock()
        self._done_ev   = threading.Event()
        self._stop      = threading.Event()
        self._connected = False

        self._reader = threading.Thread(target=self._read_loop, daemon=True,
                                        name="ESP-reader")
        self._reader.start()
        self._try_connect()

    def send_turn(self, angle_deg):
        cmd       = f"CMD:TURN {angle_deg:.1f}"
        direction = "left" if angle_deg < 0 else "right"
        print(f"  -> Turn {direction}  {abs(angle_deg):.1f}deg")
        self._send_and_wait(cmd)

    def send_turn_interruptible(self, angle_deg, interrupt_event):
        """Send a turn that can be interrupted mid-execution by interrupt_event."""
        cmd       = f"CMD:TURN {angle_deg:.1f}"
        direction = "left" if angle_deg < 0 else "right"
        print(f"  -> Scan {direction}  {abs(angle_deg):.1f}deg")
        return self._send_and_wait(cmd,
                                   interrupt_event=interrupt_event,
                                   stop_on_interrupt=True)

    def send_move(self, dist_m):
        cmd = f"CMD:MOVE {dist_m:.2f}"
        print(f"  -> Move  {dist_m:.2f} m")
        self._send_and_wait(cmd)

    def send_backward(self, dist_m):
        """Reverse by dist_m metres.
        Requires ESP firmware to handle CMD:MOVE with a negative value.
        e.g. add 'if (dist < 0) { move_backward(-dist); }' to the ESP handler."""
        cmd = f"CMD:MOVE {-abs(dist_m):.2f}"
        print(f"  -> Back  {abs(dist_m):.2f} m")
        self._send_and_wait(cmd)

    def send_stop(self):
        self._send_line("CMD:STOP")

    def stop(self):
        self._stop.set()
        self._close_socket()

    @property
    def connected(self):
        return self._connected

    def _try_connect(self):
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(3.0)
            s.connect((self.host, self.port))
            s.settimeout(None)
            with self._sock_lock:
                self._sock = s
            self._connected = True
            self._connect_attempts = 0
            print(f"[ESP] Connected  {self.host}:{self.port}")
        except Exception:
            self._connected = False
            self._connect_attempts = getattr(self, '_connect_attempts', 0) + 1
            if self._connect_attempts == 1:
                print(f"[ESP] Not reachable — retrying every "
                      f"{ESP_RECONNECT_INTERVAL:.0f}s (WiFi connected?)")

    def _close_socket(self):
        with self._sock_lock:
            if self._sock:
                try: self._sock.close()
                except: pass
                self._sock = None
        self._connected = False

    def _send_and_wait(self, cmd, timeout=DONE_TIMEOUT_S,
                       interrupt_event=None, stop_on_interrupt=False):
        with self._cmd_lock:
            self._done_ev.clear()
            if not self._connected:
                print(f"[ESP] Not connected — dry-run: {cmd}")
                self._done_ev.set()
                return True

            self._send_line(cmd)
            deadline   = time.time() + timeout
            stop_sent  = False

            while time.time() < deadline:
                if self._done_ev.wait(timeout=0.03):
                    if stop_on_interrupt and interrupt_event is not None:
                        return not interrupt_event.is_set()
                    return True

                if (stop_on_interrupt and interrupt_event is not None
                        and interrupt_event.is_set() and not stop_sent):
                    print(f"[ESP] Interrupting '{cmd}' with STOP")
                    self._send_line("CMD:STOP")
                    stop_sent = True

            print(f"[ESP] WARNING: timeout waiting DONE after '{cmd}'")
            return False

    def _send_line(self, cmd):
        line = (cmd + "\n").encode()
        with self._sock_lock:
            sock = self._sock
        if sock:
            try:
                sock.sendall(line)
                if self.verbose:
                    print(f"[ESP->] {cmd}")
            except Exception as e:
                print(f"[ESP] Send error: {e}")
                self._close_socket()
        else:
            print(f"[DRY-RUN] {cmd}")
            self._done_ev.set()

    def _read_loop(self):
        buf = ""
        while not self._stop.is_set():
            with self._sock_lock:
                sock = self._sock

            if sock is None:
                time.sleep(ESP_RECONNECT_INTERVAL)
                self._try_connect()
                buf = ""
                continue

            try:
                chunk = sock.recv(256).decode(errors='ignore')
                if not chunk:
                    print("[ESP] Connection closed by peer — reconnecting...")
                    self._close_socket()
                    buf = ""
                    continue
                buf += chunk
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    resp = line.strip()
                    if resp:
                        if self.verbose:
                            print(f"[ESP<-] {resp}")
                        if resp == "DONE":
                            self._done_ev.set()
                        elif resp == "HELLO":
                            print("[ESP] Handshake OK")
            except Exception as e:
                print(f"[ESP] Read error: {e} — reconnecting...")
                self._close_socket()
                buf = ""


# ----------------------------------------------------------------------------
#  TARGET TRACKER
# ----------------------------------------------------------------------------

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
                self.targets[tid] = {
                    'dist':      d['dist'],
                    'angle':     d['angle'],
                    'conf':      d['conf'],
                    'last_seen': now,
                }
            for tid in list(self.targets):
                if tid in self.collected:
                    del self.targets[tid]
                elif now - self.targets[tid]['last_seen'] > TARGET_TIMEOUT_S:
                    del self.targets[tid]
            return sorted(self.targets.items(), key=lambda x: x[1]['dist'])

    def mark_collected(self, tid):
        with self._lock:
            self.collected.append(tid)
            if tid in self.targets:
                del self.targets[tid]
        print(f"  -> Collected ID={tid}  total={len(self.collected)}")


# ----------------------------------------------------------------------------
#  RTSP READER
# ----------------------------------------------------------------------------

class RTSPReader:
    def __init__(self, url, name, map1=None, map2=None, target_shape=None):
        self.name          = name
        self._url          = url
        self._stop         = threading.Event()
        self.map1          = map1
        self.map2          = map2
        self.target_shape  = target_shape
        self._latest_frame = None
        self._frame_id     = 0
        self._lock         = threading.Lock()
        self._t = threading.Thread(target=self._run, daemon=True,
                                   name=f"RTSP-{name}")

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
                frame = cv2.resize(frame, self.target_shape)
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
        self._t        = threading.Thread(target=self._run, daemon=True,
                                          name="DisparityWorker")
        self._t.start()

    def submit(self, gl_full, gr_full):
        if self._in_q.full():
            try: self._in_q.get_nowait()
            except queue.Empty: pass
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

            gl_small = cv2.resize(gl_full, (half_W, half_H),
                                  interpolation=cv2.INTER_LINEAR)
            gr_small = cv2.resize(gr_full, (half_W, half_H),
                                  interpolation=cv2.INTER_LINEAR)

            lm, rm, wls = self._matchers
            dL_small = lm.compute(gl_small, gr_small)

            if wls is not None and rm is not None:
                dR_small       = rm.compute(gr_small, gl_small)
                disp_small_f32 = wls.filter(
                    dL_small, gl_small,
                    disparity_map_right=dR_small
                ).astype(np.float32) / 16.0
            else:
                disp_small_f32 = dL_small.astype(np.float32) / 16.0

            scale    = W / half_W
            disp_f32 = cv2.resize(disp_small_f32, (W, H),
                                  interpolation=cv2.INTER_LINEAR) * scale

            depth = _disp_to_depth(disp_f32, self._Q)

            with self._lock:
                self._result = (disp_f32, depth)


# ----------------------------------------------------------------------------
#  CALIBRATION
# ----------------------------------------------------------------------------

def load_calibration(path):
    if not os.path.exists(path):
        print(f"ERROR: {path} not found"); sys.exit(1)
    raw = np.load(path)

    def get(a, b=None):
        if a in raw: return raw[a]
        if b and b in raw: return raw[b]
        raise KeyError(a)

    K0 = get('K0', 'mtx_left');  d0 = get('d0', 'dist_left')
    K1 = get('K1', 'mtx_right'); d1 = get('d1', 'dist_right')
    R1 = get('R1'); R2 = get('R2')
    P1 = get('P1'); P2 = get('P2')
    Q  = get('Q')
    W, H = tuple(int(x) for x in get('img_shape'))

    map1L, map2L = cv2.initUndistortRectifyMap(K0, d0, R1, P1, (W, H), cv2.CV_32F)
    map1R, map2R = cv2.initUndistortRectifyMap(K1, d1, R2, P2, (W, H), cv2.CV_32F)

    baseline = abs(float(P2[0, 3])) / float(P1[0, 0])
    f_rect   = float(P1[0, 0])
    cx0      = float(P1[0, 2])   # true rectified principal-point x

    print(f"\n-- Calibration: {W}x{H}  fx={f_rect:.1f}  baseline={baseline*100:.1f}cm  cx0={cx0:.1f}px")
    print(f"   Disp@1m={f_rect*baseline:.1f}px  Disp@3m={f_rect*baseline/3:.1f}px\n")

    return dict(W=W, H=H, Q=Q,
                map1L=map1L, map2L=map2L,
                map1R=map1R, map2R=map2R,
                baseline=baseline, f_rect=f_rect, fx=f_rect, cx0=cx0)


# ----------------------------------------------------------------------------
#  STEREO MATCHER
# ----------------------------------------------------------------------------

def build_matcher():
    lm = cv2.StereoSGBM_create(
        minDisparity=MIN_DISP, numDisparities=NUM_DISP, blockSize=BLOCK_SIZE,
        P1=8*3*BLOCK_SIZE**2, P2=32*3*BLOCK_SIZE**2,
        disp12MaxDiff=2, uniquenessRatio=8,
        speckleWindowSize=150, speckleRange=2,
        preFilterCap=31, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
    )
    if USE_WLS and HAS_WLS:
        rm  = ximgproc.createRightMatcher(lm)
        wls = ximgproc.createDisparityWLSFilter(lm)
        wls.setLambda(WLS_LAMBDA)
        wls.setSigmaColor(WLS_SIGMA)
        print("Disparity: SGBM + WLS")
        return lm, rm, wls
    print("Disparity: SGBM only")
    return lm, None, None


# ----------------------------------------------------------------------------
#  DEPTH
# ----------------------------------------------------------------------------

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
    bh   = y2 - y1
    y1c  = y1 + int(bh * 0.20)
    y2c  = y1 + int(bh * 0.80)
    roi  = depth[y1c:y2c, x1:x2]
    valid = roi[(roi > 0.2) & (roi < 40.0)]
    cov  = 100.0 * valid.size / max(roi.size, 1)
    if valid.size < 8:
        return None, cov
    sv = np.sort(valid.ravel())
    n  = max(1, int(len(sv) * 0.30))
    return float(np.median(sv[:n])), cov


# ----------------------------------------------------------------------------
#  DRAWING
# ----------------------------------------------------------------------------

def dist_color(dist_m):
    ratio = min(dist_m / MAX_DIST_M, 1.0)
    return (0, int(255 * ratio), int(255 * (1.0 - ratio)))


def draw_detections(frame, results, depth, cam_label, is_main_view=True,
                    track_history=None, roi_poly=None,
                    active_id=None, sorted_targets=None, fx=395.34):
    out   = frame.copy()
    H_f   = out.shape[0]
    W_f   = out.shape[1]
    count = 0

    if roi_poly is not None:
        cv2.polylines(out, [roi_poly], True, (0, 255, 255), 2)

    if not is_main_view:
        cv2.putText(out, f"{cam_label}  |  Inference on LEFT only",
                    (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.70, (0, 220, 255), 2)
        return out

    if results is None:
        cv2.putText(out, f"{cam_label}  |  0 det",
                    (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.70, (0, 220, 255), 2)
        return out

    for box in results.boxes:
        cls      = int(box.cls[0])
        conf_val = float(box.conf[0])
        track_id = int(box.id[0]) if box.id is not None else None

        if cls != BOTTLE_CLASS:
            continue

        x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()

        if roi_poly is not None:
            px, py = (x1 + x2) / 2, y2
            if cv2.pointPolygonTest(roi_poly, (px, py), False) < 0:
                continue

        count += 1
        class_label = COCO_NAMES[cls] if 0 <= cls < len(COCO_NAMES) else f"cls{cls}"

        if depth is not None:
            dist, cov = bbox_dist(depth, x1, y1, x2, y2)
            if dist is not None and track_id is not None and track_history is not None:
                if track_id not in track_history:
                    track_history[track_id] = []
                track_history[track_id].append(dist)
                if len(track_history[track_id]) > 8:
                    track_history[track_id].pop(0)
                smoothed = float(np.median(track_history[track_id]))
            else:
                smoothed = dist

            is_active = (track_id == active_id)
            if smoothed is not None:
                color = (0, 255, 255) if is_active else dist_color(smoothed)
                thick = 3             if is_active else 2
                cx_box = (x1 + x2) / 2.0
                ang    = compute_angle(cx_box, W_f / 2.0, fx)  # display only — approx cx0
                if is_active:
                    d   = "L" if ang < 0 else "R"
                    tag = (f">>>{class_label} {conf_val:.0%}  "
                           f"{smoothed:.2f}m  {abs(ang):.1f}d{d}")
                else:
                    tag = f"{class_label} {conf_val:.0%}  {smoothed:.2f}m"
            else:
                color = (80, 80, 80); thick = 2
                tag   = f"{class_label} {conf_val:.0%}  N/A ({cov:.0f}%)"
        else:
            color = (0, 165, 255); thick = 2
            tag   = f"{class_label} {conf_val:.0%} (no depth)"

        cv2.rectangle(out, (int(x1), int(y1)), (int(x2), int(y2)), color, thick)
        (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.52, 1)
        ty = max(int(y1) - 5, th + 5)
        cv2.rectangle(out, (int(x1), ty - th - 3),
                      (int(x1) + tw + 4, ty + 2), color, -1)
        cv2.putText(out, tag, (int(x1) + 2, ty),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 0, 0), 1, cv2.LINE_AA)

    if sorted_targets:
        for rank, (tid, t) in enumerate(sorted_targets[:5]):
            marker = ">>>" if tid == active_id else f"#{rank+1}"
            col    = (0, 255, 255) if tid == active_id else (180, 180, 180)
            line   = f"{marker} ID={tid} {t['dist']:.2f}m {t['angle']:+.1f}d"
            cv2.putText(out, line, (8, H_f - 60 - rank * 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.40, col, 1)

    cv2.putText(out, f"{cam_label}  |  {count} det",
                (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.70, (0, 220, 255), 2)
    return out


def colorize_disp(disp):
    valid = disp[disp > 0]
    lo = float(np.percentile(valid, 2))  if valid.size else 0.0
    hi = float(np.percentile(valid, 98)) if valid.size else 1.0
    d  = np.clip((disp - lo) / max(hi - lo, 1e-6), 0, 1)
    return cv2.applyColorMap((d * 255).astype(np.uint8), cv2.COLORMAP_TURBO)


# ----------------------------------------------------------------------------
#  ROI
# ----------------------------------------------------------------------------

def save_roi_for_side(polygon_norm, side="left", filename=ROI_FILE):
    data = {"left_roi": None, "right_roi": None}
    if os.path.exists(filename):
        try:
            with open(filename, 'r') as f:
                data = json.load(f)
        except Exception:
            pass
    data[f"{side}_roi"] = polygon_norm
    with open(filename, 'w') as f:
        json.dump(data, f, indent=2)
    print(f"[ROI] Saved {side}")


def load_roi_for_side(side="left", filename=ROI_FILE):
    if not os.path.exists(filename):
        return None
    try:
        with open(filename, 'r') as f:
            data = json.load(f)
        poly = data.get(f"{side}_roi")
        if poly:
            print(f"[ROI] Loaded {side}")
            return poly
    except Exception:
        pass
    return None


def delete_roi(filename=ROI_FILE):
    if os.path.exists(filename):
        os.remove(filename)
        print("[ROI] Deleted")


class ROIDrawer:
    def __init__(self, fw, fh, total_width=None):
        self.frame_W      = fw
        self.H            = fh
        self.total_W      = total_width or fw
        self.points       = []
        self.drawing      = False
        self.polygon_norm = None
        self.scale_factor = 1.0
        self.current_side = None

    def set_scale_factor(self, s):
        self.scale_factor = s

    def mouse_callback(self, event, x, y, flags, param):
        xs = int(x / self.scale_factor)
        ys = int(y / self.scale_factor)
        xr = xs - self.frame_W if self.current_side == 'right' else xs
        xr = max(0, min(self.frame_W - 1, xr))
        yr = max(0, min(self.H - 1, ys))

        if event == cv2.EVENT_LBUTTONDOWN:
            self.points.append((xr, yr))
            print(f"[ROI] ({xr},{yr}) count:{len(self.points)}")
        elif event == cv2.EVENT_LBUTTONDBLCLK:
            if len(self.points) >= 3:
                self.polygon_norm = [
                    (px / self.frame_W, py / self.H)
                    for px, py in self.points
                ]
                self.drawing = False
                print("[ROI] Polygon complete")
            else:
                print("[ROI] Need >=3 points")

    def reset(self):
        self.points       = []
        self.drawing      = True
        self.polygon_norm = None

    def draw_on_frame(self, frame):
        out = frame.copy()
        for i, pt in enumerate(self.points):
            cv2.circle(out, pt, 6, (0, 255, 0), -1)
            cv2.putText(out, str(i + 1), (pt[0] + 10, pt[1] - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
        if len(self.points) > 1:
            cv2.polylines(out,
                          [np.array(self.points, np.int32)],
                          False, (0, 255, 0), 2)
        return out


# ----------------------------------------------------------------------------
#  MAIN
# ----------------------------------------------------------------------------

def main():
    # -- Logging setup (must be first so all prints go to file) ------------
    _log_fname = datetime.now().strftime("log_%d-%m-%y_%H-%M-%S.txt")
    _tee = TeeLogger(_log_fname)
    sys.stdout = _tee

    print("=" * 62)
    print("  Stereo Autonomous Waste Collection  [COMBINED]")
    print("=" * 62)
    print(f"[Logger] Logging session to: {_log_fname}")

    ensure_wifi()

    calib    = load_calibration(CALIB_FILE)
    W, H     = calib['W'], calib['H']
    matchers = build_matcher()

    disp_worker = DisparityWorker(matchers, calib['Q'])
    print("Disparity worker started.")

    print(f"Loading YOLO: {YOLO_MODEL} ...")
    model = YOLO(YOLO_MODEL, task='detect')
    print("YOLO ready.")

    esp     = ESPCommander(host=ESP_HOST, port=ESP_PORT)
    tracker = TargetTracker()

    rl = RTSPReader(RTSP_LEFT,  "Left",
                    calib['map1L'], calib['map2L'], (W, H))
    rr = RTSPReader(RTSP_RIGHT, "Right",
                    calib['map1R'], calib['map2R'], (W, H))

    if not rl.start() or not rr.start():
        rl.stop(); rr.stop(); disp_worker.stop(); sys.exit(1)

    time.sleep(1.5)

    print("Waiting for first frames ...")
    for _ in range(20):
        ok_l, _ = rl.read_blocking(timeout=0.5)
        ok_r, _ = rr.read_blocking(timeout=0.5)
        if ok_l and ok_r:
            break
    else:
        print("ERROR: timed out waiting for camera frames.")
        rl.stop(); rr.stop(); disp_worker.stop(); sys.exit(1)

    print("Cameras live — starting main loop.")

    # -- Display / UI state ------------------------------------------------
    show_disp  = SHOW_DISPARITY
    show_epi   = EPIPOLAR_LINES
    debug      = False
    conf       = CONF_THRESH
    fps = 0.0; t_fps = time.time(); fc = 0
    start_time = time.time()

    if USE_ROI:
        roi_norm_left  = load_roi_for_side("left")  or ROI_NORM_POLYGON
        roi_norm_right = load_roi_for_side("right") or ROI_NORM_POLYGON
    else:
        roi_norm_left = roi_norm_right = None

    def make_poly(norm):
        if norm is None: return None
        return np.array([[int(x * W), int(y * H)] for x, y in norm], np.int32)

    roi_poly_left  = make_poly(roi_norm_left)
    roi_poly_right = make_poly(roi_norm_right)

    roi_drawer    = ROIDrawer(W, H, total_width=2 * W)
    roi_draw_mode = False
    roi_draw_side = None
    last_r = last_c = last_s = False
    poly_done = False

    track_history_l = {}

    # -- Navigation state --------------------------------------------------
    # Use a lock for nav_busy / active_id — written from background thread,
    # read from main thread (pattern from stereo_autonomous.py)
    _nav_lock = threading.Lock()
    active_id = None
    nav_busy            = False
    scan_busy           = False
    search_pattern_busy = False
    sorted_cache = []

    nav_interrupt_event = threading.Event()
    last_raw_seen_time       = 0.0
    last_detection_debug_print = 0.0
    last_left_frame_id       = -1

    # per-track depth cache: tid -> {'ts': float, 'dist': float, 'samples': deque}
    _dist_cache: dict = {}
    # consecutive frames of no detection during active navigation
    nav_detection_loss_count = 0
    # True only when the current navigation started by interrupting scan.
    # The detection-loss stop rule is limited to this case.
    _nav_started_from_scan = False
    # True while navigate() is inside a planned post-turn/post-move settle sleep
    # — suppresses the watchdog to prevent redundant STOP commands
    _nav_in_planned_settle = False

    # depth-fail hold: timestamp of first frame where object was in ROI but
    # depth failed; reset when we get a valid detection or nothing is in ROI.
    depth_fail_since = 0.0

    # -- Scan state --------------------------------------------------------
    scan_total_deg         = 0.0
    scan_active            = False
    scan_direction         = 1
    _scan_resume_pending   = False
    _post_scan_settle_until = 0.0   # non-blocking settle after scan abort
    _post_scan_restart_ok_after = 0.0  # scan cannot restart before this time
    _post_scan_best_target  = None   # last valid target seen; used to dispatch nav
                                     # at settle expiry even if depth cache expired
    _last_nav_target_angle  = None   # angle of the most recently dispatched nav target;
                                     # survives _post_scan_best_target clears so scan
                                     # direction is correct even after repeated nav failures
    _anon_target            = None   # last depth seen on an id_fail frame
                                     # — used by stabilise() when tracker has no
                                     #   fresh entry (e.g. post-turn ID reassignment)

    win_name = "Stereo Autonomous  [q d e i +/- S R c]"
    print(f"\nControls: q=quit  d=disp  e=epi  i=debug  +/-=conf")
    print(f"          S=left ROI  R=right ROI  c=clear ROI")
    print(f"ESP WiFi: {ESP_HOST}:{ESP_PORT}")
    print(f"Initial stabilise: {INITIAL_STABILIZE_S:.1f}s  "
          f"Pre-move stabilise: {PRE_MOVE_STABILIZE_S:.1f}s")
    print(f"Scan step: {SCAN_STEP_DEG:.1f}deg | Target timeout: {TARGET_TIMEOUT_S:.1f}s")
    print("-" * 62)

    # -- Main loop ---------------------------------------------------------
    while True:
        ok_l, rect_l, left_frame_id = rl.read()
        ok_r, rect_r, _             = rr.read()

        if not ok_l or not ok_r or rect_l is None or rect_r is None:
            time.sleep(0.005)
            continue

        # Skip duplicate frames (from stereo_autonomous.py)
        if left_frame_id == last_left_frame_id:
            time.sleep(0.001)
            continue
        last_left_frame_id = left_frame_id

        gl = cv2.cvtColor(rect_l, cv2.COLOR_BGR2GRAY)
        gr = cv2.cvtColor(rect_r, cv2.COLOR_BGR2GRAY)
        disp_worker.submit(gl, gr)

        disp, dep = disp_worker.get()

        if debug and dep is not None:
            vd = disp[disp > 0]; vz = dep[dep > 0]
            if vd.size: print(f"[disp] med={np.median(vd):.1f}px")
            if vz.size: print(f"[dep]  med={np.median(vz):.2f}m")

        raw = model.track(rect_l, conf=conf, classes=[BOTTLE_CLASS],
                          persist=True, verbose=False)
        result_l = raw[0] if isinstance(raw, list) else raw

        # -- Extract detections --------------------------------------------
        now_loop = time.time()   # moved here so depth cache can use it
        detections = []
        raw_det_count   = 0
        raw_seen_in_roi = False
        roi_fail    = 0
        id_fail     = 0
        depth_fail  = 0
        valid_count = 0
        # _anon_target is NOT reset here — it persists across frames so that
        # a valid depth captured on an id_fail=1 frame can still be used on
        # the very next frame when YOLO assigns a fresh tracking ID.

        if result_l.boxes is not None:
            for box in result_l.boxes:
                cls_val  = int(box.cls[0])
                conf_val = float(box.conf[0])

                if cls_val != BOTTLE_CLASS: continue
                if conf_val < conf:         continue

                raw_det_count += 1

                # ── ROI check FIRST so raw_seen_in_roi is correct even
                #    when the track ID hasn't been assigned yet (id_fail).
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()

                if roi_poly_left is not None:
                    px, py = (x1 + x2) / 2, y2
                    if cv2.pointPolygonTest(roi_poly_left, (px, py), False) < 0:
                        roi_fail += 1; continue

                # Object is inside ROI — record visibility regardless of ID/depth
                raw_seen_in_roi = True

                tid = int(box.id[0]) if box.id is not None else None
                if tid is None:
                    id_fail += 1
                    # Depth may still be valid even without a track ID (common
                    # on the first 1-2 frames after a new detection or after a
                    # turn when YOLO re-assigns IDs).  Compute it and save so
                    # stabilise() and nav dispatch can use it as a fallback.
                    if dep is not None:
                        _d, _cov = bbox_dist(dep, x1, y1, x2, y2)
                        if _d is not None and _cov >= DIST_MIN_COVERAGE:
                            _cx  = (x1 + x2) / 2.0
                            _ang = compute_angle(_cx, calib['cx0'], calib['fx'])
                            _anon_target = {
                                'dist': _d, 'angle': _ang, 'ts': now_loop,
                            }
                    continue

                if dep is None:
                    depth_fail += 1; continue

                dist, cov = bbox_dist(dep, x1, y1, x2, y2)

                # ---- Depth reliability: cache, outlier rejection, continuity ----
                if tid not in _dist_cache:
                    _dist_cache[tid] = {
                        'ts': 0.0, 'dist': 0.0,
                        'samples': deque(maxlen=DIST_CACHE_HISTORY),
                    }
                _cache = _dist_cache[tid]

                if dist is not None and cov >= DIST_MIN_COVERAGE:
                    # Outlier rejection: only reject UPWARD jumps (sudden far reading = noise).
                    # Do NOT reject downward readings — the bot may be approaching the target
                    # and the distance naturally decreases.  Rejecting closer readings froze
                    # the history at the initial distance and caused a 30+ frame log spam.
                    if len(_cache['samples']) >= 3:
                        hist_med = float(np.median(list(_cache['samples'])))
                        if dist > hist_med * DIST_OUTLIER_RATIO:
                            print(f"  [depth] ID={tid} outlier {dist:.2f}m "
                                  f"vs hist_med {hist_med:.2f}m — using history")
                            dist = hist_med
                    _cache['ts']   = now_loop
                    _cache['dist'] = dist
                    _cache['samples'].append(dist)
                else:
                    # Depth failed or coverage too low — try recent cache
                    age = now_loop - _cache['ts']
                    if _cache['dist'] > 0 and age < DIST_CACHE_GRACE_S:
                        print(f"  [depth] ID={tid} depth N/A (cov={cov:.0f}%) "
                              f"— using cached {_cache['dist']:.2f}m  age={age:.2f}s")
                        dist = _cache['dist']
                    else:
                        # Cache empty for this ID — seed from a very recent
                        # anonymous depth (id_fail frame that immediately
                        # preceded this ID assignment after a turn).
                        if (_anon_target is not None
                                and _cache['dist'] == 0
                                and (now_loop - _anon_target['ts']) < 0.5):
                            dist = _anon_target['dist']
                            _cache['ts']   = now_loop
                            _cache['dist'] = dist
                            _cache['samples'].append(dist)
                            # No print — this is a silent seed from adjacent frame
                        else:
                            depth_fail += 1
                            continue
                # ---- end depth reliability block ----

                cx  = (x1 + x2) / 2.0
                ang = compute_angle(cx, calib['cx0'], calib['fx'])
                detections.append({
                    'id': tid, 'dist': dist,
                    'angle': ang, 'conf': conf_val, 'cov': cov,
                })
                valid_count += 1

        sorted_targets = tracker.update(detections)
        sorted_cache   = sorted_targets

        # -- Interrupt / scan-pause logic ----------------------------------
        # (now_loop already set above)

        if sorted_targets:
            depth_fail_since   = 0.0
            last_raw_seen_time = now_loop
            # Keep a rolling record of the best target with valid depth.
            # During active navigation the bot is already heading for the active
            # target, so track the NEXT best target (closest non-active,
            # non-collected) so post-collection dispatch finds the right bottle.
            # When idle, simply track sorted_targets[0] as before.
            if _nav_busy_snapshot:
                _next_candidates = [
                    (t_id, t_data) for t_id, t_data in sorted_targets
                    if t_id != _active_id_for_filter
                    and t_id not in tracker.collected
                ]
                if _next_candidates:
                    _nid, _nd = _next_candidates[0]
                    _post_scan_best_target = {
                        'tid': _nid, 'dist': _nd['dist'],
                        'angle': _nd['angle'], 'ts': now_loop,
                    }
                # else: no secondary target visible — leave _post_scan_best_target unchanged
            else:
                _tid0, _t0 = sorted_targets[0]
                _post_scan_best_target = {
                    'tid': _tid0, 'dist': _t0['dist'],
                    'angle': _t0['angle'], 'ts': now_loop,
                }
        elif raw_seen_in_roi:
            # Object visible in ROI but ID not yet assigned or depth not ready.
            # Record the time of first persistent depth failure for timeout.
            last_raw_seen_time = now_loop
            if depth_fail > 0 and depth_fail_since == 0.0:
                depth_fail_since = now_loop
            # If this frame produced an anonymous depth (id_fail but dep valid),
            # save it as a best-target candidate so nav can dispatch with it
            # if a real track ID is never assigned during the settle window.
            if (_anon_target is not None
                    and (now_loop - _anon_target['ts']) < 0.1
                    and (_post_scan_best_target is None
                         or now_loop - _post_scan_best_target['ts'] > 1.0)):
                _post_scan_best_target = {
                    'tid': -1,
                    'dist': _anon_target['dist'],
                    'angle': _anon_target['angle'],
                    'ts': now_loop,
                }
        else:
            # Nothing in ROI — clear both counters.
            depth_fail_since = 0.0

        # raw_hold_active: pause scan while object is transiently invisible or
        # depth is still catching up, but release after DEPTH_FAIL_TIMEOUT_S of
        # persistent depth failure (object may be outside stereo range).
        _depth_timed_out = (
            depth_fail_since > 0.0
            and (now_loop - depth_fail_since) > DEPTH_FAIL_TIMEOUT_S
        )
        raw_hold_active = (
            (now_loop - last_raw_seen_time) <= RAW_SEEN_HOLD_S
            and not _depth_timed_out
        )

        if sorted_targets or raw_hold_active:
            nav_interrupt_event.set()
        else:
            nav_interrupt_event.clear()

        if (DEBUG_DETECTION_REASONS and raw_det_count > 0 and valid_count == 0
                and now_loop - last_detection_debug_print > 0.7):
            print(f"[detect-but-no-target] raw={raw_det_count} "
                  f"roi_fail={roi_fail} id_fail={id_fail} "
                  f"depth_fail={depth_fail} raw_in_roi={raw_seen_in_roi}")
            last_detection_debug_print = now_loop

        # ------------------------------------------------------------------
        #  NAVIGATION LOGIC
        #  nav_busy / active_id protected by _nav_lock (from short file).
        #  navigate() uses stabilise() with fresh last_seen check (short file).
        #  scan uses send_turn_interruptible (short file).
        # ------------------------------------------------------------------
        with _nav_lock:
            _nav_busy_snapshot       = nav_busy
            _active_id_for_filter   = active_id   # captured for next-target filtering below

        # -- Detection-loss watchdog (active during navigation) -----------
        if _nav_busy_snapshot and _nav_started_from_scan:
            if sorted_targets or raw_seen_in_roi:
                nav_detection_loss_count = 0
            elif _nav_in_planned_settle:
                # Planned settle window (post-turn / post-move): the bot is
                # stationary and the camera may not see the target at this
                # angle yet.  Suppress the watchdog entirely — stabilise()
                # will handle the no-target case when it runs.
                nav_detection_loss_count = 0
            else:
                nav_detection_loss_count += 1
                if nav_detection_loss_count == NAV_LOSS_GRACE_FRAMES:
                    print(f"  [watchdog] No detections for "
                          f"{nav_detection_loss_count} frames during navigation — monitoring...")
                elif nav_detection_loss_count >= NAV_LOSS_STOP_FRAMES:
                    print(f"  [watchdog] Detection lost {nav_detection_loss_count} "
                          f"consecutive frames — sending STOP to ESP")
                    esp.send_stop()
                    nav_detection_loss_count = 0
        else:
            nav_detection_loss_count = 0

        # Guard: non-blocking post-scan settle — two independent timers:
        #   _post_scan_settle_until  : blocks nav dispatch (physical stop, 2s)
        #   _post_scan_restart_ok_after: blocks scan restart (depth recovery, 5.5s)
        _scan_settling = (now_loop < _post_scan_settle_until) or scan_busy or search_pattern_busy

        # If the settle just expired and live sorted_targets is empty, fall back
        # to the last target that had valid depth (saved above).  This handles the
        # common case where depth flickered in during the settle window but the
        # 0.7 s depth cache has since expired before the 3 s settle finished.
        _PEND_GRACE = POST_SCAN_NAV_SETTLE_S + 2.0
        _effective_targets = sorted_targets
        if (not _effective_targets and not _scan_settling
                and not _nav_busy_snapshot            # never fire while nav thread is live
                and _post_scan_best_target is not None
                and (now_loop - _post_scan_best_target['ts']) < _PEND_GRACE
                and _post_scan_best_target['tid'] not in tracker.collected):
            pt = _post_scan_best_target
            _effective_targets = [(pt['tid'], {
                'id': pt['tid'], 'dist': pt['dist'],
                'angle': pt['angle'], 'conf': 0.0, 'cov': 0.0,
            })]
            print(f"  [pending-target] Depth was valid {now_loop - pt['ts']:.1f}s ago "
                  f"— dispatching nav to ID={pt['tid']}  dist={pt['dist']:.2f}m")

        if not _nav_busy_snapshot and not _scan_settling and _effective_targets:
            tid, t = _effective_targets[0]

            # Stop scan state so no new scan steps are spawned.
            # NOTE: we do NOT sleep here — just set the non-blocking guard.
            if scan_active:
                _nav_started_from_scan = True
                scan_active    = False
                _scan_resume_pending = True
                nav_interrupt_event.set()   # tell scan_step thread to abort
                print(f"\n  Target found — stopping scan at {scan_total_deg:.0f}deg")
                esp.send_stop()
                _post_scan_settle_until     = now_loop + POST_SCAN_NAV_SETTLE_S
                _post_scan_restart_ok_after = now_loop + POST_SCAN_RESTART_BLOCK_S
                print(f"  [brakes] Nav settle {POST_SCAN_NAV_SETTLE_S:.1f}s, "
                      f"scan blocked {POST_SCAN_RESTART_BLOCK_S:.1f}s (non-blocking)...")
                # Do NOT start nav this frame — the guard above will block it
                # until the settle expires and scan_busy clears.

            else:
                with _nav_lock:
                    if active_id != tid:
                        active_id = tid
                        print(f"\n  Target: ID={tid}  dist={t['dist']:.2f}m  "
                              f"angle={t['angle']:+.1f}deg")

                def navigate(tid=tid):
                    nonlocal nav_busy, active_id, _nav_in_planned_settle

                    def planned_settle(wait_s, label):
                        """Sleep in the background thread while signalling the
                        main loop that this is a *planned* settle window so the
                        watchdog does not fire spurious CMD:STOP commands."""
                        nonlocal _nav_in_planned_settle
                        print(f"  [settle/{label}] {wait_s:.1f}s...")
                        _nav_in_planned_settle = True
                        deadline = time.time() + wait_s
                        while time.time() < deadline:
                            time.sleep(0.05)   # yield in small slices
                        _nav_in_planned_settle = False

                    def stabilise(wait_s, label="stabilise",
                                  fallback_dist=None, fallback_angle=None):
                        """Collect median of fresh tracker readings over wait_s seconds.
                           Falls back to anonymous depth (id_fail frames) when the tracker
                           has no fresh entry — handles post-turn ID reassignment.
                           If n=0 and the target is very close (≤ CLOSE_RANGE_DIRECT_MOVE_M),
                           falls back to fallback_dist/angle so the bot doesn't abort on a
                           target it can no longer see because it's right under the camera."""
                        print(f"  [stabilise/{label}] gathering frames for {wait_s:.1f}s...")
                        samples_d, samples_a = [], []
                        deadline = time.time() + wait_s
                        while time.time() < deadline:
                            time.sleep(PRE_MOVE_SAMPLE_INTERVAL_S)
                            _added = False
                            with tracker._lock:
                                if tracker.targets:
                                    # ALWAYS pick the closest target at this microsecond
                                    st = sorted(tracker.targets.items(),
                                                key=lambda x: x[1]['dist'])
                                    fresh = st[0][1]
                                    # Check if frame is fresh (< 0.5s old)
                                    if time.time() - fresh['last_seen'] <= 0.5:
                                        d = float(fresh['dist'])
                                        a = float(fresh['angle'])
                                        if (not samples_d or
                                                abs(d - samples_d[-1]) <= PRE_MOVE_MAX_JUMP_M):
                                            samples_d.append(d)
                                            samples_a.append(a)
                                            _added = True
                            # No fresh tracker data — fall back to anonymous depth
                            # captured from id_fail frames in the main loop.
                            if not _added and _anon_target is not None:
                                if (time.time() - _anon_target['ts']) < 2.0:
                                    d = float(_anon_target['dist'])
                                    a = float(_anon_target['angle'])
                                    if (not samples_d or
                                            abs(d - samples_d[-1]) <= PRE_MOVE_MAX_JUMP_M):
                                        samples_d.append(d)
                                        samples_a.append(a)
                        if len(samples_d) < STABILISE_MIN_SAMPLES:
                            # Special case: target invisible because the bot is right
                            # on top of it (< CLOSE_RANGE_DIRECT_MOVE_M) and YOLO
                            # simply can't see it anymore.  Trust the last-known
                            # measurement passed in by the caller.
                            if (len(samples_d) == 0
                                    and fallback_dist is not None
                                    and fallback_dist <= CLOSE_RANGE_DIRECT_MOVE_M):
                                fb_a = fallback_angle if fallback_angle is not None else 0.0
                                print(f"  [stabilise/{label}] n=0 — target very close "
                                      f"({fallback_dist:.2f}m ≤ {CLOSE_RANGE_DIRECT_MOVE_M:.2f}m)"
                                      f", using last-known dist")
                                return fallback_dist, fb_a
                            print(f"  [stabilise/{label}] Only n={len(samples_d)} sample(s) "
                                  f"— too few to trust, aborting maneuver")
                            return None, None
                        if not samples_d:
                            print(f"  [stabilise/{label}] Target lost or unstable "
                                  f"— aborting maneuver")
                            return None, None
                        sd = float(np.median(samples_d))
                        sa = float(np.median(samples_a))
                        print(f"  [stabilise/{label}] n={len(samples_d)}  "
                              f"dist={sd:.2f}m  angle={sa:+.1f}deg")
                        return sd, sa

                    def abort_nav():
                        nonlocal _nav_in_planned_settle
                        _nav_in_planned_settle = False

                    # Phase A: initial stabilise
                    # Fallback: dispatch values — used when target dips below FOV
                    # (< CLOSE_RANGE_DIRECT_MOVE_M) and YOLO can't see it anymore.
                    dist, angle = stabilise(INITIAL_STABILIZE_S, label="initial",
                                            fallback_dist=t['dist'],
                                            fallback_angle=t['angle'])
                    if dist is None:
                        _nav_in_planned_settle = False
                        with _nav_lock:
                            active_id = None
                            nav_busy  = False
                        return

                    # Remember the confirmed initial dist/angle so post-turn
                    # and subsequent phases can fall back to it.
                    _confirmed_dist  = dist
                    _confirmed_angle = angle

                    # Phase B: turn to face target
                    # Skip for close targets — rotating when very close shifts
                    # the large bounding box outside the ROI polygon and the
                    # small lateral offset is acceptable.
                    if abs(angle) > ANGLE_THRESH and dist > CLOSE_RANGE_NO_TURN_M:
                        esp.send_turn(angle)
                        planned_settle(NAV_POST_TURN_SETTLE_S, label="post-turn")

                        # Phase C: re-stabilise; optional correction turn.
                        # After the turn the bot should be roughly facing the target
                        # so angle fallback is 0.0 (straight ahead).
                        dist, angle = stabilise(PRE_MOVE_STABILIZE_S, label="post-turn",
                                                fallback_dist=_confirmed_dist,
                                                fallback_angle=0.0)
                        if dist is None:
                            _nav_in_planned_settle = False
                            with _nav_lock:
                                active_id = None
                                nav_busy  = False
                            return

                        if abs(angle) > ANGLE_THRESH:
                            # Adaptive overshoot compensation: if the initial turn
                            # reversed the sign of the angle (bot turned past the
                            # target), the hardware overshoot factor k is:
                            #   k = (|initial| + |post_turn|) / |initial|
                            # Correct by initial / (initial + post_turn) so the
                            # physical movement cancels the residual error exactly.
                            if (_confirmed_angle * angle) < 0:  # sign flip → overshot
                                _c_gain = (abs(_confirmed_angle)
                                           / (abs(_confirmed_angle) + abs(angle)))
                                print(f"  [correction turn] {angle:+.1f}deg  "
                                      f"(overshoot — gain={_c_gain:.2f}  "
                                      f"cmd={angle * _c_gain:+.1f}deg)")
                            else:
                                _c_gain = 1.0
                                print(f"  [correction turn] {angle:+.1f}deg")
                            esp.send_turn(angle * _c_gain)
                            planned_settle(NAV_POST_TURN_SETTLE_S, label="post-correction")
                            dist, angle = stabilise(PRE_MOVE_STABILIZE_S,
                                                    label="post-correction",
                                                    fallback_dist=_confirmed_dist,
                                                    fallback_angle=0.0)
                            if dist is None:
                                _nav_in_planned_settle = False
                                with _nav_lock:
                                    active_id = None
                                    nav_busy  = False
                                return

                    # Phase D: pre-move stabilise then move
                    dist, angle = stabilise(PRE_MOVE_STABILIZE_S, label="pre-move",
                                            fallback_dist=_confirmed_dist,
                                            fallback_angle=0.0)
                    if dist is None:
                        _nav_in_planned_settle = False
                        with _nav_lock:
                            active_id = None
                            nav_busy  = False
                        return

                    esp.send_move(dist)
                    planned_settle(NAV_POST_MOVE_SETTLE_S, label="post-move")
                    if tid is not None and tid >= 0:
                        tracker.mark_collected(tid)

                    # Return to the pre-approach position so the scan can
                    # continue from the paused point instead of the pickup spot.
                    esp.send_backward(dist)
                    planned_settle(NAV_POST_MOVE_SETTLE_S, label="return-home")

                    _nav_in_planned_settle = False
                    with _nav_lock:
                        active_id = None
                        nav_busy  = False

                with _nav_lock:
                    _nav_started_from_scan = False
                    nav_busy = True
                _last_nav_target_angle  = t['angle']   # remember direction in case nav fails
                _post_scan_best_target  = None   # nav is live — discard pending
                threading.Thread(target=navigate, daemon=True).start()

        elif not _effective_targets and not _nav_busy_snapshot:
            # -- Scan logic ------------------------------------------------
            # Two independent reasons to hold off:
            #   1. raw_hold_active — YOLO sees target but ID/depth not ready
            #   2. _post_scan_restart_ok_after — hard block after scan interrupt,
            #      ensures depth has time to recover after a turn regardless of
            #      whether YOLO detects anything in every individual frame.
            _scan_restart_blocked = now_loop < _post_scan_restart_ok_after
            if raw_hold_active or _scan_restart_blocked:
                if DEBUG_DETECTION_REASONS and now_loop - last_detection_debug_print > 0.7:
                    depth_age = (now_loop - depth_fail_since) if depth_fail_since > 0 else 0.0
                    restart_hold = max(0.0, _post_scan_restart_ok_after - now_loop)
                    print(f"  [scan-paused] depth_fail_age={depth_age:.1f}s "
                          f"restart_block_remaining={restart_hold:.1f}s")
                    last_detection_debug_print = now_loop
            else:
                elapsed = time.time() - start_time

                if elapsed >= SCAN_STARTUP_GRACE and not search_pattern_busy:
                    with _nav_lock:
                        _active_id_snap = active_id
                    # Only restart scan when BOTH hold-offs have expired.
                    if ((_active_id_snap is not None or not scan_active)
                            and now_loop >= _post_scan_restart_ok_after):
                        with _nav_lock:
                            active_id = None
                        scan_active    = True
                        if not _scan_resume_pending:
                            scan_total_deg = 0.0
                        if _scan_resume_pending:
                            _scan_resume_pending = False
                            print(f"  Resuming scan from {scan_total_deg:.0f}deg "
                                  f"({scan_direction:+d} direction)")
                        else:
                            # Intelligently choose scan direction based on the last
                            # known angle of any un-collected target.  Priority:
                            #   1. _post_scan_best_target  (fresh depth from a different track)
                            #   2. _last_nav_target_angle  (angle of the last nav attempt,
                            #      survives _post_scan_best_target clears after nav failures)
                            #   3. default sweep right
                            if (_post_scan_best_target is not None
                                    and (now_loop - _post_scan_best_target['ts']) < 15.0
                                    and _post_scan_best_target['tid'] not in tracker.collected):
                                scan_direction = 1 if _post_scan_best_target['angle'] >= 0 else -1
                                _sd_label = 'left' if scan_direction > 0 else 'right'
                                print(f"  Scan direction: {_sd_label} "
                                      f"(best-target angle "
                                      f"{_post_scan_best_target['angle']:+.1f}deg)")
                            elif (_last_nav_target_angle is not None
                                    and abs(_last_nav_target_angle) >= ANGLE_THRESH):
                                # Only use the saved angle when it is meaningfully
                                # directional (>= ANGLE_THRESH).  Angles below the
                                # turn threshold are essentially noise and would send
                                # the scan the wrong way.
                                scan_direction = 1 if _last_nav_target_angle >= 0 else -1
                                _sd_label = 'left' if scan_direction > 0 else 'right'
                                print(f"  Scan direction: {_sd_label} "
                                      f"(last nav angle "
                                      f"{_last_nav_target_angle:+.1f}deg)")
                            else:
                                scan_direction = 1   # default: sweep left
                            _post_scan_best_target = None   # fresh scan cycle
                            print("\n  No targets in ROI — starting scan...")

            if scan_active and not scan_busy and not search_pattern_busy and not (raw_hold_active or _scan_restart_blocked):
                if scan_total_deg >= SCAN_MAX_DEG:
                    print("  Full scan complete — no targets found. Starting search pattern...")
                    esp.send_stop()
                    scan_active             = False
                    scan_total_deg          = 0.0
                    scan_busy               = False
                    _scan_resume_pending    = False
                    _last_nav_target_angle  = None    # stale after full sweep

                    def search_pattern():
                        """Two-level split-scan search routine.

                        The initial 300° home scan happens before this routine.
                        Level 1 then scans from forward-left and forward-right side
                        poses, returning to home after each side.
                        Level 2 advances forward to a new home and repeats the same
                        two side poses. All steps remain interruptible via
                        nav_interrupt_event so detection can hand off to navigation.
                        """
                        nonlocal search_pattern_busy, scan_active, scan_total_deg, \
                                 _post_scan_settle_until, _post_scan_restart_ok_after

                        def _sp_finish(label):
                            nonlocal search_pattern_busy, _post_scan_settle_until, \
                                     _post_scan_restart_ok_after, _scan_resume_pending
                            print(f"  [search] {label} — target found, handing to nav")
                            esp.send_stop()
                            now = time.time()
                            _post_scan_settle_until     = now + POST_SCAN_NAV_SETTLE_S
                            _post_scan_restart_ok_after = now + POST_SCAN_RESTART_BLOCK_S
                            _scan_resume_pending = True
                            search_pattern_busy = False

                        def _sp_wait():
                            """Brief settle after a move/turn."""
                            deadline = time.time() + SEARCH_SETTLE_S
                            while time.time() < deadline:
                                if nav_interrupt_event.is_set():
                                    return True
                                time.sleep(0.05)
                            return False

                        def _do_split_scan():
                            nonlocal scan_total_deg
                            """Rotate SCAN_MAX_DEG in scan_direction, one step at a
                            time, checking for targets after each step.
                            Returns True if interrupted (target found),
                            False if full rotation completed with no target."""
                            scanned = 0.0
                            while scanned < SCAN_MAX_DEG:
                                if nav_interrupt_event.is_set():
                                    return True
                                completed = esp.send_turn_interruptible(
                                    SCAN_STEP_DEG * scan_direction, nav_interrupt_event
                                )
                                if not completed or nav_interrupt_event.is_set():
                                    return True
                                scanned += SCAN_STEP_DEG
                                scan_total_deg = scanned
                                print(f"  [search-scan] {scanned:.0f}/{SCAN_MAX_DEG:.0f}deg")
                                # per-step settle
                                deadline = time.time() + SCAN_STEP_SETTLE_S
                                while time.time() < deadline:
                                    if nav_interrupt_event.is_set():
                                        return True
                                    time.sleep(0.05)
                            scan_total_deg = 0.0
                            return False

                        def _run_pose(label, turn_deg=None):
                            if nav_interrupt_event.is_set():
                                _sp_finish(f"{label} skipped")
                                return True

                            print(f"  [search] pose: {label}")

                            def _return_home(after_label):
                                if turn_deg is None:
                                    return True
                                print(f"  [search] {label}: returning home after {after_label}")
                                esp.send_backward(SEARCH_POSITION_MOVE_M)
                                if _sp_wait():
                                    _sp_finish(f"{label} during return move")
                                    return True

                                esp.send_turn(-turn_deg)
                                if _sp_wait():
                                    _sp_finish(f"{label} after undo-turn")
                                    return True

                                return False

                            if turn_deg is not None:
                                esp.send_turn(turn_deg)
                                if _sp_wait():
                                    esp.send_turn(-turn_deg)
                                    _sp_wait()
                                    _sp_finish(f"{label} after pre-turn")
                                    return True

                                esp.send_move(SEARCH_POSITION_MOVE_M)
                                if _sp_wait():
                                    _sp_finish(f"{label} after move")
                                    return True

                            found = _do_split_scan()
                            if found:
                                if _return_home("scan interrupted"):
                                    return True
                                _sp_finish(f"{label} scan interrupted")
                                return True

                            if turn_deg is not None:
                                print(f"  [search] {label}: scan done, returning home")
                                if _return_home("scan done"):
                                    return True

                            return False

                        levels = [
                            ("Level 1", 0.0),
                            ("Level 2", SEARCH_LEVEL_ADVANCE_M),
                        ]
                        half_turn = SCAN_MAX_DEG / 8.0

                        for idx, (level_name, level_advance) in enumerate(levels):
                            if _run_pose(f"{level_name} forward-left", +half_turn):
                                return
                            if _run_pose(f"{level_name} forward-right", -half_turn):
                                return

                            print(f"  [search] {level_name} complete")

                            next_idx = idx + 1
                            if next_idx < len(levels):
                                next_level_name, next_level_advance = levels[next_idx]
                                print(
                                    f"  [search] advancing {next_level_advance:.2f}m "
                                    f"to set {next_level_name} home"
                                )
                                esp.send_move(next_level_advance)
                                if _sp_wait():
                                    _sp_finish(f"{level_name} after advance")
                                    return

                        # Level 2 is the second and final layer in this cleaner
                        # search pattern. After it completes, end the routine and
                        # leave scan state idle until the next real restart.
                        print("  [search] Level 2 complete — search finished")
                        search_pattern_busy = False
                        scan_active         = False

                    search_pattern_busy = True
                    threading.Thread(target=search_pattern, daemon=True,
                                     name="SearchPattern").start()
                else:
                    step_deg = SCAN_STEP_DEG * scan_direction

                    def scan_step(deg=step_deg):
                        nonlocal scan_busy, scan_total_deg, scan_active, \
                                 _post_scan_settle_until, _post_scan_restart_ok_after

                        def _interrupt_exit(reason):
                            """Immediately stop ESP, set both post-scan timers, clean up."""
                            nonlocal scan_active, scan_busy, _scan_resume_pending, \
                                     _post_scan_settle_until, _post_scan_restart_ok_after
                            print(f"  [scan] {reason}")
                            # Always send an explicit STOP so the ESP is commanded
                            # regardless of which scan phase was interrupted
                            # (before-turn / mid-turn / during-settle).
                            esp.send_stop()
                            now = time.time()
                            _post_scan_settle_until     = now + POST_SCAN_NAV_SETTLE_S
                            _post_scan_restart_ok_after = now + POST_SCAN_RESTART_BLOCK_S
                            _scan_resume_pending = True
                            scan_active = False
                            scan_busy   = False

                        # Abort immediately if target already visible
                        if nav_interrupt_event.is_set():
                            _interrupt_exit("Target visible before turn — aborting")
                            return

                        # Interruptible turn: ESP sends STOP mid-turn if event fires
                        completed = esp.send_turn_interruptible(deg, nav_interrupt_event)
                        if not completed:
                            _interrupt_exit("Turn interrupted — target visible during turn")
                            return

                        scan_total_deg += SCAN_STEP_DEG
                        print(f"  Scanning... {scan_total_deg:.0f}/{SCAN_MAX_DEG:.0f}deg")

                        # Settle in short slices so detection can break in at any time
                        settle_deadline = time.time() + SCAN_STEP_SETTLE_S
                        while time.time() < settle_deadline:
                            if nav_interrupt_event.is_set():
                                _interrupt_exit("Target appeared during settle — exiting")
                                return
                            time.sleep(0.05)   # 50ms slices for fast reaction

                        scan_busy = False

                    scan_busy = True
                    threading.Thread(target=scan_step, daemon=True).start()

        # -- Draw ----------------------------------------------------------
        with _nav_lock:
            _active_id_draw = active_id
        ann_l = draw_detections(
            rect_l, result_l, dep, "LEFT",
            is_main_view=True,
            track_history=track_history_l,
            roi_poly=roi_poly_left,
            active_id=_active_id_draw,
            sorted_targets=sorted_cache,
            fx=calib['fx']
        )
        ann_r = draw_detections(
            rect_r, None, None, "RIGHT",
            is_main_view=False,
            roi_poly=roi_poly_right,
            fx=calib['fx']
        )

        if roi_draw_mode:
            roi_drawer.current_side = roi_draw_side
            if roi_draw_side == 'right':
                ann_r = roi_drawer.draw_on_frame(ann_r)
                cv2.putText(ann_r,
                            f"[ROI RIGHT] {len(roi_drawer.points)}pts "
                            f"| dbl-click finish",
                            (10, 50), cv2.FONT_HERSHEY_SIMPLEX,
                            0.65, (0, 255, 0), 2)
            else:
                ann_l = roi_drawer.draw_on_frame(ann_l)
                cv2.putText(ann_l,
                            f"[ROI LEFT] {len(roi_drawer.points)}pts "
                            f"| dbl-click finish",
                            (10, 50), cv2.FONT_HERSHEY_SIMPLEX,
                            0.65, (0, 255, 0), 2)
        elif roi_norm_left or roi_norm_right:
            cv2.putText(ann_l, "[ROI ACTIVE] S=left  R=right  c=clear",
                        (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 255, 255), 1)

        if show_epi:
            for y_ep in range(0, H, 40):
                cv2.line(ann_l, (0, y_ep), (W, y_ep), (0, 180, 0), 1)
                cv2.line(ann_r, (0, y_ep), (W, y_ep), (0, 180, 0), 1)

        fc += 1
        if fc % 10 == 0:
            fps   = 10.0 / (time.time() - t_fps)
            t_fps = time.time()

        wls_tag = "SGBM+WLS(50%)" if (USE_WLS and HAS_WLS) else "SGBM(50%)"
        esp_tag = "WiFi-OK" if esp.connected else "WiFi-X"
        with _nav_lock:
            _nb = nav_busy; _ai = active_id
        if _nb:
            status = f"NAVIGATING ID={_ai}"
        elif scan_active:
            status = f"SCANNING {scan_total_deg:.0f}deg"
        else:
            status = "IDLE"

        cv2.putText(ann_l,
                    f"FPS:{fps:.1f}  {wls_tag}  {esp_tag}  {status}",
                    (6, H - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                    (160, 160, 0), 1)

        combined = np.hstack([ann_l, ann_r])
        dw = int(combined.shape[1] * DISPLAY_SCALE)
        dh = int(combined.shape[0] * DISPLAY_SCALE)
        roi_drawer.set_scale_factor(dw / combined.shape[1])

        cv2.imshow(win_name, cv2.resize(combined, (dw, dh)))

        if roi_draw_mode:
            cv2.setMouseCallback(win_name, roi_drawer.mouse_callback)

        if show_disp and disp is not None:
            dc = colorize_disp(disp)
            cv2.imshow("Disparity",
                       cv2.resize(dc, (int(W * DISPLAY_SCALE),
                                       int(H * DISPLAY_SCALE))))

        key  = cv2.waitKey(1) & 0xFF
        r_p  = (key == ord('r') or key == ord('R'))
        s_p  = (key == ord('s') or key == ord('S'))
        c_p  = (key == ord('c') or key == ord('C'))

        if roi_draw_mode and roi_drawer.polygon_norm is not None and not poly_done:
            poly_done = True
            if roi_draw_side == "left":
                roi_norm_left = roi_drawer.polygon_norm
                save_roi_for_side(roi_norm_left, "left")
            else:
                roi_norm_right = roi_drawer.polygon_norm
                save_roi_for_side(roi_norm_right, "right")
            roi_draw_mode = False
            roi_draw_side = None
            print("[ROI] Draw mode OFF — polygon saved")

        if s_p and not last_s:
            if roi_draw_mode and roi_draw_side == "left":
                roi_draw_mode = False; roi_draw_side = None
                roi_drawer.reset(); poly_done = False
                print("[ROI] Draw mode OFF (left discarded)")
            else:
                roi_draw_mode = True; roi_draw_side = "left"
                roi_drawer.reset(); poly_done = False
                print("[ROI] Draw mode ON (LEFT)")
        last_s = s_p

        if r_p and not last_r:
            if roi_draw_mode and roi_draw_side == "right":
                roi_draw_mode = False; roi_draw_side = None
                roi_drawer.reset(); poly_done = False
                print("[ROI] Draw mode OFF (right discarded)")
            else:
                roi_draw_mode = True; roi_draw_side = "right"
                roi_drawer.reset(); poly_done = False
                print("[ROI] Draw mode ON (RIGHT)")
        last_r = r_p

        if c_p and not last_c:
            roi_draw_mode = False; roi_draw_side = None
            roi_norm_left = None; roi_norm_right = None
            roi_drawer.reset(); delete_roi()
            print("[ROI] Cleared both ROIs")
        last_c = c_p

        roi_poly_left  = make_poly(roi_norm_left)
        roi_poly_right = make_poly(roi_norm_right)

        if key == ord('q'):
            break
        elif key == ord('d'):
            show_disp = not show_disp
            if not show_disp:
                cv2.destroyWindow("Disparity")
        elif key == ord('e'):
            show_epi = not show_epi
        elif key == ord('i'):
            debug = not debug
            print(f"Debug: {'ON' if debug else 'OFF'}")
        elif key in (ord('+'), ord('=')):
            conf = min(0.95, conf + 0.05)
            print(f"conf:{conf:.2f}")
        elif key == ord('-'):
            conf = max(0.10, conf - 0.05)
            print(f"conf:{conf:.2f}")

    # -- Cleanup -----------------------------------------------------------
    rl.stop()
    rr.stop()
    disp_worker.stop()
    esp.stop()
    cv2.destroyAllWindows()
    print("Done.")
    _tee.close()


if __name__ == "__main__":
    if len(sys.argv) == 4:
        RTSP_LEFT, RTSP_RIGHT, CALIB_FILE = sys.argv[1:4]
    elif len(sys.argv) != 1:
        print("Usage: python stereo_autonomous_combined.py "
              "[left_url right_url calib_file]")
        sys.exit(1)
    main()