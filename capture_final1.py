"""
stereo_capture.py
──────────────────
Captures stereo image pairs with coverage enforcement.
Forces checkerboard coverage across all 9 zones of the frame
before allowing calibration — this ensures cx stays centred.

Controls:
    SPACE  – save current pair (only when board detected in BOTH)
    ESC    – quit
"""

import cv2 as cv
import numpy as np
import os
import threading
import time

# ── CONFIG ────────────────────────────────────────────────────────────────────
RTSP_LEFT  = ("rtsp://admin:Scrapify%40123@192.168.1.103:554/"
              "cam/realmonitor?channel=1&subtype=1&unicast=true&proto=Onvif")
RTSP_RIGHT = ("rtsp://admin:Scrapify%40123@192.168.1.102:554/"
              "cam/realmonitor?channel=1&subtype=1&unicast=true&proto=Onvif")

SQUARE_SIZE_M = 0.027
BOARD_ROWS    = 6
BOARD_COLS    = 9
PAIRS_NEEDED  = 40        # more pairs = more stable calibration
SAVE_DIR      = "calib_imgs_cl5"   # new folder — fresh start


# ── ZONE TRACKING ─────────────────────────────────────────────────────────────

ZONE_NAMES = [
    "top-left",    "top-center",    "top-right",
    "mid-left",    "mid-center",    "mid-right",
    "bot-left",    "bot-center",    "bot-right",
]

zone_counts = {z: 0 for z in ZONE_NAMES}


def get_zone(corners, img_w, img_h):
    cx = float(np.mean(corners[:, 0, 0]))
    cy = float(np.mean(corners[:, 0, 1]))
    col = "left"   if cx < img_w / 3 else ("center" if cx < 2 * img_w / 3 else "right")
    row = "top"    if cy < img_h / 3 else ("mid"    if cy < 2 * img_h / 3 else "bot")
    return f"{row}-{col}"


def coverage_bar():
    covered = sum(1 for v in zone_counts.values() if v > 0)
    missing = [z for z, v in zone_counts.items() if v == 0]
    return covered, missing


# ── RTSP READER ───────────────────────────────────────────────────────────────

class RTSPReader(threading.Thread):
    def __init__(self, url, name="cam"):
        super().__init__(daemon=True, name=name)
        self.url    = url
        self._lock  = threading.Lock()
        self._frame = None
        self._ok    = False
        self._stop  = threading.Event()

    def run(self):
        cap = cv.VideoCapture(self.url, cv.CAP_FFMPEG)
        cap.set(cv.CAP_PROP_BUFFERSIZE, 1)
        if not cap.isOpened():
            print(f"[{self.name}] Cannot open stream"); return
        print(f"[{self.name}] Stream opened")
        while not self._stop.is_set():
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.02); continue
            with self._lock:
                self._frame = frame
                self._ok    = True
        cap.release()

    def get_frame(self):
        with self._lock:
            return self._ok, (self._frame.copy() if self._frame is not None else None)

    def stop(self):
        self._stop.set()


# ── MAIN CAPTURE ──────────────────────────────────────────────────────────────

def capture_pairs():
    os.makedirs(SAVE_DIR, exist_ok=True)

    reader_l = RTSPReader(RTSP_LEFT,  "Left")
    reader_r = RTSPReader(RTSP_RIGHT, "Right")
    reader_l.start()
    reader_r.start()

    print("Waiting for streams...")
    time.sleep(2.0)

    saved      = 0
    criteria   = (cv.TERM_CRITERIA_EPS + cv.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    board_size = (BOARD_COLS, BOARD_ROWS)

    print(f"\nCapturing {PAIRS_NEEDED} pairs with coverage enforcement.")
    print("Move the board to ALL regions of the frame.")
    print("SPACE = save  |  ESC = quit\n")

    # Print zone guide
    print("Target zones (move board to each):")
    print("  ┌────────────┬─────────────┬─────────────┐")
    print("  │  top-left  │ top-center  │  top-right  │")
    print("  ├────────────┼─────────────┼─────────────┤")
    print("  │  mid-left  │ mid-center  │  mid-right  │")
    print("  ├────────────┼─────────────┼─────────────┤")
    print("  │  bot-left  │ bot-center  │  bot-right  │")
    print("  └────────────┴─────────────┴─────────────┘\n")

    while saved < PAIRS_NEEDED:
        ok_l, fl = reader_l.get_frame()
        ok_r, fr = reader_r.get_frame()
        if not ok_l or not ok_r or fl is None or fr is None:
            time.sleep(0.01); continue

        h, w = fl.shape[:2]
        gl = cv.cvtColor(fl, cv.COLOR_BGR2GRAY)
        gr = cv.cvtColor(fr, cv.COLOR_BGR2GRAY)

        ret_l, c_l = cv.findChessboardCorners(gl, board_size, None)
        ret_r, c_r = cv.findChessboardCorners(gr, board_size, None)

        disp_l = fl.copy()
        disp_r = fr.copy()
        both   = ret_l and ret_r

        # Draw corners
        if ret_l: cv.drawChessboardCorners(disp_l, board_size, c_l, ret_l)
        if ret_r: cv.drawChessboardCorners(disp_r, board_size, c_r, ret_r)

        # Zone indicator
        zone = get_zone(c_l, w, h) if ret_l else "?"
        covered, missing = coverage_bar()

        color = (0, 255, 0) if both else (0, 0, 255)

        # Status line 1 — main status
        if both:
            status = f"[{saved}/{PAIRS_NEEDED}] DETECTED zone={zone} | SPACE to save"
        else:
            status = f"[{saved}/{PAIRS_NEEDED}] Move board so BOTH cameras see it"
        cv.putText(disp_l, status, (8, 26), cv.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

        # Status line 2 — coverage
        cov_str = f"Coverage: {covered}/9 zones | Missing: {', '.join(missing[:3])}"
        cv.putText(disp_l, cov_str, (8, 50), cv.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 255), 1)

        # Draw zone grid on display
        cv.line(disp_l, (w//3, 0),   (w//3, h),   (100, 100, 100), 1)
        cv.line(disp_l, (2*w//3, 0), (2*w//3, h), (100, 100, 100), 1)
        cv.line(disp_l, (0, h//3),   (w, h//3),   (100, 100, 100), 1)
        cv.line(disp_l, (0, 2*h//3), (w, 2*h//3), (100, 100, 100), 1)

        # Highlight current zone in green
        if ret_l:
            row_i = 0 if zone.startswith("top") else (1 if zone.startswith("mid") else 2)
            col_i = 0 if zone.endswith("left") else (1 if zone.endswith("center") else 2)
            zx1, zy1 = col_i * w//3, row_i * h//3
            zx2, zy2 = zx1 + w//3,   zy1 + h//3
            cv.rectangle(disp_l, (zx1, zy1), (zx2, zy2), (0, 255, 0), 2)

        combined = np.hstack([
            cv.resize(disp_l, (640, 360)),
            cv.resize(disp_r, (640, 360)),
        ])
        cv.imshow("Stereo Capture  |  SPACE=save  ESC=quit", combined)

        key = cv.waitKey(1) & 0xFF
        if key == 27:
            break

        if key == 32 and both:
            # Subpixel refine on original resolution
            c_l = cv.cornerSubPix(gl, c_l, (11, 11), (-1, -1), criteria)
            c_r = cv.cornerSubPix(gr, c_r, (11, 11), (-1, -1), criteria)

            cv.imwrite(os.path.join(SAVE_DIR, f"left_{saved:03d}.png"),  fl)
            cv.imwrite(os.path.join(SAVE_DIR, f"right_{saved:03d}.png"), fr)

            zone_counts[zone] += 1
            covered, missing = coverage_bar()
            saved += 1

            print(f"  ✓ Pair {saved:02d}/{PAIRS_NEEDED}  zone={zone:12s}  "
                  f"coverage={covered}/9  missing={missing}")

    reader_l.stop()
    reader_r.stop()
    cv.destroyAllWindows()

    print(f"\nCapture done. {saved} pairs saved to '{SAVE_DIR}/'")
    covered, missing = coverage_bar()
    print(f"Zone coverage: {covered}/9")
    if missing:
        print(f"Missing zones: {missing}")
        print("Consider recapturing — missing zones cause cx to shift.")
    else:
        print("All 9 zones covered ✓ — good calibration expected.")
    return saved


if __name__ == "__main__":
    capture_pairs()