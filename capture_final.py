

"""
stereo_calibrate.py
────────────────────
Captures stereo image pairs from two RTSP cameras and calibrates them.
Saves everything to stereo_calib.npz in METRES.

Usage:
    python stereo_calibrate.py

Controls during capture:
    SPACE  – save current frame pair (hold board still first!)
    S      – skip a bad pair during review
    ESC    – quit
"""

import cv2 as cv
import numpy as np
import os
import threading
import time

# ── CONFIG ────────────────────────────────────────────────────────────────────
left = ("rtsp://admin:Scrapify%40123@192.168.1.109:554/"
           "cam/realmonitor?channel=1&subtype=1&unicast=true&proto=Onvif")
right = ("rtsp://admin:Scrapify%40123@192.168.1.108:554/"
           "cam/realmonitor?channel=1&subtype=1&unicast=true&proto=Onvif")

SQUARE_SIZE_M   = 0.027     # ← YOUR SQUARE SIZE IN METRES (2.5cm = 0.025)
BOARD_ROWS      = 6          # inner corners, not squares
BOARD_COLS      = 8
PAIRS_NEEDED    = 30
SAVE_DIR        = "calib_imgs_rtsp_cl16"

# ── RTSP READER THREAD ────────────────────────────────────────────────────────

class RTSPReader(threading.Thread):
    def __init__(self, url, name="cam"):
        super().__init__(daemon=True, name=name)
        self.url = url
        self._lock  = threading.Lock()
        self._frame = None
        self._ok    = False
        self._stop  = threading.Event()

    def run(self):
        cap = cv.VideoCapture(self.url, cv.CAP_FFMPEG)
        cap.set(cv.CAP_PROP_BUFFERSIZE, 1)
        if not cap.isOpened():
            print(f"[{self.name}] Cannot open stream")
            return
        print(f"[{self.name}] Stream opened")
        while not self._stop.is_set():
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.02)
                continue
            with self._lock:
                self._frame = frame
                self._ok    = True
        cap.release()

    def get_frame(self):
        with self._lock:
            return self._ok, (self._frame.copy() if self._frame is not None else None)

    def stop(self):
        self._stop.set()


# ── STEP 1: CAPTURE PAIRS ─────────────────────────────────────────────────────

def capture_pairs():
    os.makedirs(SAVE_DIR, exist_ok=True)

    reader0 = RTSPReader(left, "cam0")
    reader1 = RTSPReader(right, "cam1")
    reader0.start()
    reader1.start()

    print("Waiting for streams...")
    time.sleep(2.0)

    saved   = 0
    criteria = (cv.TERM_CRITERIA_EPS + cv.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    board_size = (BOARD_COLS, BOARD_ROWS)

    print(f"\nCapturing {PAIRS_NEEDED} pairs.")
    print("Position the board, hold it STILL, then press SPACE to capture.")
    print("Green overlay = board detected in BOTH cameras. Only save green frames.\n")

    while saved < PAIRS_NEEDED:
        ok0, f0 = reader0.get_frame()
        ok1, f1 = reader1.get_frame()
        if not ok0 or not ok1 or f0 is None or f1 is None:
            time.sleep(0.01)
            continue

        g0 = cv.cvtColor(f0, cv.COLOR_BGR2GRAY)
        g1 = cv.cvtColor(f1, cv.COLOR_BGR2GRAY)
        ret0, corners0 = cv.findChessboardCorners(g0, board_size, None)
        ret1, corners1 = cv.findChessboardCorners(g1, board_size, None)

        disp0 = f0.copy()
        disp1 = f1.copy()

        both_found = ret0 and ret1
        color = (0, 255, 0) if both_found else (0, 0, 255)

        if ret0:
            cv.drawChessboardCorners(disp0, board_size, corners0, ret0)
        if ret1:
            cv.drawChessboardCorners(disp1, board_size, corners1, ret1)

        # Resize first so labels are the same size regardless of stream resolution
        disp0 = cv.resize(disp0, (640, 360))
        disp1 = cv.resize(disp1, (640, 360))

        status = f"[{saved}/{PAIRS_NEEDED}]  {'BOARD DETECTED - press SPACE' if both_found else 'Move board so BOTH cameras see it'}"

        for img, label in ((disp0, "LEFT  (cam0)"), (disp1, "RIGHT (cam1)")):
            # Camera label, bottom-left, on a black box so it's readable on any background
            (tw, th), _ = cv.getTextSize(label, cv.FONT_HERSHEY_SIMPLEX, 0.9, 2)
            cv.rectangle(img, (5, 360 - th - 20), (15 + tw, 355), (0, 0, 0), -1)
            cv.putText(img, label, (10, 345), cv.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
            # Status line, below the camera's own timestamp
            cv.putText(img, status, (10, 60), cv.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

        divider = np.full((360, 4, 3), 255, np.uint8)
        combined = np.hstack([disp0, divider, disp1])
        cv.imshow("Stereo Calibration Capture  |  CAM0 (left)  --  CAM1 (right)", combined)

        key = cv.waitKey(1) & 0xFF
        if key == 27:
            break
        if key == 32 and both_found:   # SPACE
            # Subpixel refine
            c0 = cv.cornerSubPix(g0, corners0, (11,11), (-1,-1), criteria)
            c1 = cv.cornerSubPix(g1, corners1, (11,11), (-1,-1), criteria)

            cv.imwrite(os.path.join(SAVE_DIR, f"left_{saved:03d}.png"),  f0)
            cv.imwrite(os.path.join(SAVE_DIR, f"right_{saved:03d}.png"), f1)
            saved += 1
            print(f"  Saved pair {saved}/{PAIRS_NEEDED}")

    reader0.stop()
    reader1.stop()
    cv.destroyAllWindows()
    print(f"\nCapture done. {saved} pairs saved to '{SAVE_DIR}/'")
    return saved


# ── STEP 2: CALIBRATE ─────────────────────────────────────────────────────────

def calibrate():
    board_size = (BOARD_COLS, BOARD_ROWS)
    criteria   = (cv.TERM_CRITERIA_EPS + cv.TERM_CRITERIA_MAX_ITER, 100, 1e-5)

    # World coordinates for checkerboard corners (in METRES)
    objp = np.zeros((BOARD_ROWS * BOARD_COLS, 3), np.float32)
    objp[:, :2] = np.mgrid[0:BOARD_COLS, 0:BOARD_ROWS].T.reshape(-1, 2)
    objp *= SQUARE_SIZE_M   # ← converts to metres

    objpoints  = []
    imgpoints0 = []
    imgpoints1 = []
    img_shape  = None

    pairs = sorted([f for f in os.listdir(SAVE_DIR) if f.startswith("left_")])
    print(f"\nLoading {len(pairs)} pairs for calibration...")

    skipped = 0
    for fname in pairs:
        idx  = fname.split("_")[1].split(".")[0]
        img0 = cv.imread(os.path.join(SAVE_DIR, f"left_{idx}.png"))
        img1 = cv.imread(os.path.join(SAVE_DIR, f"right_{idx}.png"))
        if img0 is None or img1 is None:
            continue

        g0 = cv.cvtColor(img0, cv.COLOR_BGR2GRAY)
        g1 = cv.cvtColor(img1, cv.COLOR_BGR2GRAY)
        img_shape = g0.shape[::-1]

        ret0, c0 = cv.findChessboardCorners(g0, board_size, None)
        ret1, c1 = cv.findChessboardCorners(g1, board_size, None)

        if not (ret0 and ret1):
            skipped += 1
            continue

        c0 = cv.cornerSubPix(g0, c0, (11,11), (-1,-1), criteria)
        c1 = cv.cornerSubPix(g1, c1, (11,11), (-1,-1), criteria)

        # Visual check — press S to skip bad pairs
        disp = np.hstack([img0.copy(), img1.copy()])
        cv.drawChessboardCorners(disp[:, :img0.shape[1]], board_size, c0, ret0)
        cv.drawChessboardCorners(disp[:, img0.shape[1]:], board_size, c1, ret1)
        cv.putText(disp, f"Pair {idx} — press SPACE to accept, S to skip",
                   (10, 30), cv.FONT_HERSHEY_SIMPLEX, 0.7, (0,255,0), 2)
        cv.putText(disp, "LEFT",  (10, disp.shape[0] - 20), cv.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 255), 3)
        cv.putText(disp, "RIGHT", (img0.shape[1] + 10, disp.shape[0] - 20), cv.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 255), 3)
        cv.imshow("Review pairs", disp)
        key = cv.waitKey(0) & 0xFF
        if key == ord('s'):
            skipped += 1
            continue

        objpoints.append(objp)
        imgpoints0.append(c0)
        imgpoints1.append(c1)

    cv.destroyAllWindows()
    print(f"Using {len(objpoints)} pairs  ({skipped} skipped)")

    if len(objpoints) < 10:
        print("Not enough pairs. Capture more images.")
        return

    print("\nCalibrating individual cameras...")
    rms0, K0, d0, _, _ = cv.calibrateCamera(objpoints, imgpoints0, img_shape, None, None)
    rms1, K1, d1, _, _ = cv.calibrateCamera(objpoints, imgpoints1, img_shape, None, None)
    print(f"  left RMS: {rms0:.4f}")
    print(f"  right RMS: {rms1:.4f}")

    print("\nRunning stereo calibration...")
    flags = cv.CALIB_FIX_INTRINSIC
    rms_stereo, K0, d0, K1, d1, R, T, E, F = cv.stereoCalibrate(
        objpoints, imgpoints0, imgpoints1,
        K0, d0, K1, d1,
        img_shape, criteria=criteria, flags=flags
    )
    print(f"  Stereo RMS:  {rms_stereo:.4f}")
    print(f"  Baseline:    {abs(float(T[0])):.4f} m  ({abs(float(T[0]))*100:.2f} cm)")

    if rms_stereo > 1.0:
        print("\n⚠ RMS > 1.0 — recapture images with the board more still and better coverage.")
    elif rms_stereo > 0.5:
        print("\n⚠ RMS > 0.5 — acceptable but try to get below 0.3 for best results.")
    else:
        print("\n✓ RMS looks good.")

    print("\nComputing rectification maps...")
    R1, R2, P1, P2, Q, _, _ = cv.stereoRectify(
        K0, d0, K1, d1, img_shape, R, T,
        flags=cv.CALIB_ZERO_DISPARITY, alpha=0
    )

    # Verify baseline from P2 — must match T
    baseline_check = abs(float(P2[0, 3])) / float(P1[0, 0])
    print(f"  Baseline from P2:  {baseline_check:.4f} m  (sanity check, should match above)")

    np.savez("stereo_calib.npz",
             K0=K0, d0=d0, K1=K1, d1=d1,
             R=R, T=T, E=E, F=F,
             R1=R1, R2=R2, P1=P1, P2=P2, Q=Q,
             img_shape=np.array(img_shape),
             rms=np.array(rms_stereo))

    print("\n✓ Saved to stereo_calib.npz")
    print(f"  f_rect    = {float(P1[0,0]):.2f} px")
    print(f"  baseline  = {baseline_check*100:.2f} cm")
    print(f"  At 1m: expected disparity = {float(P1[0,0]) * baseline_check / 1.0:.1f} px")
    print(f"  At 3m: expected disparity = {float(P1[0,0]) * baseline_check / 3.0:.1f} px")
    print(f"  At 5m: expected disparity = {float(P1[0,0]) * baseline_check / 5.0:.1f} px")


# ── MAIN ──────────────────────────────────────────────────────────────────────

if __name__ == "__main__":
    import sys

    if "--calibrate-only" in sys.argv:
        calibrate()
    elif "--capture-only" in sys.argv:
        capture_pairs()
    else:
        n = capture_pairs()
        if n >= 10:
            calibrate()
        else:
            print("Not enough pairs captured. Run again.")