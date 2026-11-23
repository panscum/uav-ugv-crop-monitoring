#!/usr/bin/env python3
"""
calibrate_camera.py - find the webcam's focal length and lens distortion.

Print a chessboard (default: 9x6 INNER corners, i.e. 10x7 squares), tape it
flat to something rigid, and measure one square in metres.

Then, at the SAME resolution and focus you will fly with:
  python3 calibrate_camera.py --square 0.025              # headless, auto-capture
  python3 calibrate_camera.py --square 0.025 --show       # with a preview window
  python3 calibrate_camera.py --square 0.025 --stream 8080  # watch from a laptop browser

Move the board around the whole image: centre, all four corners and edges,
tilted toward and away from the camera, near and far. A frame is captured
automatically whenever the board is found somewhere new. After --frames
captures it calibrates and writes camera_calib.json. Every capture is also
saved to calib_images/ so you can re-run later with:
  python3 calibrate_camera.py --square 0.025 --from-dir calib_images

A good result has an RMS reprojection error below about 0.5 px.

Logitech webcams: turn autofocus off and set focus to infinity BEFORE
calibrating (focus changes the focal length), e.g.
  v4l2-ctl -d /dev/video0 -c focus_automatic_continuous=0 -c focus_absolute=0
  (older driver names: focus_auto=0)
"""

import argparse
import glob
import json
import os
import sys
import time

import cv2
import numpy as np


def parse_args():
    p = argparse.ArgumentParser(description="Chessboard camera calibration")
    p.add_argument("--source", default="0")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--board", default="9x6", help="INNER corners, columns x rows")
    p.add_argument("--square", type=float, required=True, help="square size in metres")
    p.add_argument("--frames", type=int, default=25, help="captures to collect")
    p.add_argument("--out", default="camera_calib.json")
    p.add_argument("--save-dir", default="calib_images")
    p.add_argument("--from-dir", default=None, help="calibrate from saved images instead")
    p.add_argument("--show", action="store_true")
    p.add_argument("--stream", type=int, default=0, help="serve preview on this port")
    return p.parse_args()


def apply_cam_settings(source):
    """Re-apply fixed focus/exposure after the stream starts: Logitech cameras
    reset some controls (e.g. focus_auto) when a program opens them."""
    import os
    import subprocess
    script = "/usr/local/bin/cam-setup.sh"
    if not str(source).isdigit() or not os.path.exists(script):
        return
    dev = "/dev/video%s" % source
    r = subprocess.run([script, dev], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    if r.returncode != 0:
        print("cam-setup.sh reported: " + r.stderr.decode(errors="replace").strip(),
              file=sys.stderr)
    else:
        print("Camera settings applied to " + dev, file=sys.stderr)


def find_corners(gray, board):
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
    ok, c = cv2.findChessboardCorners(gray, board, flags)
    if not ok:
        return None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    return cv2.cornerSubPix(gray, c, (11, 11), (-1, -1), crit)


def calibrate(obj_pts, img_pts, size, out_path, square):
    print("Calibrating from %d views ..." % len(img_pts))
    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(obj_pts, img_pts, size, None, None)
    # per-view error, to spot bad captures
    errs = []
    for o, i, r, t in zip(obj_pts, img_pts, rvecs, tvecs):
        proj, _ = cv2.projectPoints(o, r, t, K, D)
        errs.append(float(np.sqrt(np.mean(np.sum((proj - i) ** 2, axis=2)))))
    w, h = size
    hfov = 2 * np.degrees(np.arctan(w / (2 * K[0, 0])))
    vfov = 2 * np.degrees(np.arctan(h / (2 * K[1, 1])))
    result = {"width": w, "height": h, "K": K.tolist(), "D": D.ravel().tolist(),
              "rms": float(rms), "hfov_deg": float(hfov), "vfov_deg": float(vfov),
              "views": len(img_pts), "square_m": square,
              "date": time.strftime("%Y-%m-%d %H:%M:%S")}
    with open(out_path, "w") as f:
        json.dump(result, f, indent=2)
    print("RMS reprojection error: %.3f px  (%s)" % (rms, "good" if rms < 0.5 else
          "OK" if rms < 1.0 else "poor - recapture with sharper, better-spread views"))
    print("fx %.1f  fy %.1f  cx %.1f  cy %.1f   HFOV %.1f deg  VFOV %.1f deg"
          % (K[0, 0], K[1, 1], K[0, 2], K[1, 2], hfov, vfov))
    worst = sorted(range(len(errs)), key=lambda i: -errs[i])[:3]
    print("Worst views: " + ", ".join("#%d %.2f px" % (i, errs[i]) for i in worst))
    print("Saved " + out_path)


def main():
    a = parse_args()
    cols, rows = (int(v) for v in a.board.lower().split("x"))
    board = (cols, rows)
    objp = np.zeros((cols * rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * a.square
    obj_pts, img_pts = [], []

    if a.from_dir:
        size = None
        for path in sorted(glob.glob(os.path.join(a.from_dir, "*.png"))):
            gray = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
            c = find_corners(gray, board)
            if c is not None:
                obj_pts.append(objp)
                img_pts.append(c)
                size = gray.shape[::-1]
        if len(img_pts) < 8:
            sys.exit("Only %d usable images in %s (need at least 8)." % (len(img_pts), a.from_dir))
        calibrate(obj_pts, img_pts, size, a.out, a.square)
        return

    cap = cv2.VideoCapture(int(a.source) if a.source.isdigit() else a.source, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
    if not cap.isOpened():
        sys.exit("Could not open camera " + a.source)
    os.makedirs(a.save_dir, exist_ok=True)

    streamer = None
    if a.stream:
        try:
            from car_detector import MjpegStreamer
            streamer = MjpegStreamer(a.stream, 70)
        except Exception as e:
            print("--stream disabled: could not start the streamer from car_detector.py "
                  "(%s: %s)" % (type(e).__name__, e))

    cap.read()                         # start the stream, then fix focus/exposure
    apply_cam_settings(a.source)
    last_t, last_c = 0.0, None
    print("Show the board to the camera. Need %d captures. Ctrl+C to stop early." % a.frames)
    try:
        while len(img_pts) < a.frames:
            ok, frame = cap.read()
            if not ok:
                sys.exit("Camera read failed")
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            c = find_corners(gray, board)
            vis = frame.copy()
            if c is not None:
                cv2.drawChessboardCorners(vis, board, c, True)
                centre = c.reshape(-1, 2).mean(0)
                span = np.ptp(c.reshape(-1, 2), axis=0).mean()
                moved = (last_c is None or
                         np.linalg.norm(centre - last_c[0]) > 0.08 * a.width or
                         abs(span - last_c[1]) > 0.15 * last_c[1])
                sharp = cv2.Laplacian(gray, cv2.CV_64F).var() > 50
                if moved and sharp and time.time() - last_t > 0.7:
                    obj_pts.append(objp)
                    img_pts.append(c)
                    cv2.imwrite(os.path.join(a.save_dir, "calib_%03d.png" % len(img_pts)), frame)
                    last_t, last_c = time.time(), (centre, span)
                    print("Captured %d/%d" % (len(img_pts), a.frames))
            cv2.putText(vis, "%d/%d" % (len(img_pts), a.frames), (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
            if streamer:
                streamer.push(vis)
            if a.show:
                cv2.imshow("calibration", vis)
                if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                    break
    except KeyboardInterrupt:
        pass
    cap.release()
    cv2.destroyAllWindows()
    if len(img_pts) < 8:
        sys.exit("Only %d captures; need at least 8." % len(img_pts))
    calibrate(obj_pts, img_pts, (a.width, a.height), a.out, a.square)


if __name__ == "__main__":
    main()
