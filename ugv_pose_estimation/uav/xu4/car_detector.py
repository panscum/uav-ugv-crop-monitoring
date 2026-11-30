#!/usr/bin/env python3
"""
White-plate car detector for a downward-facing drone camera (Odroid XU4).

The car's top is a white rectangular plate (~2.2:1 long:short) with dark
electronics on it. On a grass/dirt field almost nothing else is white, so we:

  1. Downscale the frame (XU4-friendly).
  2. Threshold "white" = low saturation + high brightness in HSV.
  3. Morphological close so the electronics/holes don't break the plate apart.
  4. Fill external contours and score each one on:
       - area (in range), rectangularity (area / minAreaRect area),
         aspect ratio (close to the plate's ~2.2), solidity.
  5. Pick the best, smooth it over time, and output position + heading.

Output (stdout, one JSON line per frame, and optionally UDP):
  {"found": true, "cx": 0.12, "cy": -0.30, "px": 352, "py": 168,
   "angle": 37.5, "w": 80.1, "h": 36.4, "score": 0.86, "fps": 24.1}
  cx, cy  : offset from image centre, normalised to [-1, 1] (right / down positive)
  angle   : direction of the plate's long axis in degrees, 0 = image right,
            positive = clockwise. Note: 180-degree ambiguous (front/back look alike).

Usage examples:
  python3 car_detector.py                         # camera 0, headless
  python3 car_detector.py --show                  # with preview window
  python3 car_detector.py --tune --show           # live HSV tuning sliders
  python3 car_detector.py --source test.jpg --show
  python3 car_detector.py --udp 192.168.1.10:5005 # send detections over UDP
"""

import argparse
import json
import math
import socket
import sys
import time

import cv2
import numpy as np


# ----------------------------------------------------------------------------- config
DEFAULTS = dict(
    proc_width=640,        # processing width in px (height keeps aspect); 480 if fps too low
    s_max=60,              # max HSV saturation counted as "white" (0-255)
    v_min=150,             # brightness floor for "white" (0-255); never threshold below this
    v_offset=40,           # white = brighter than the field's median brightness + this
    min_area_px=40,        # smallest plate size in full-res pixels (~5x8 px car)
    max_area_frac=0.60,    # ...and at most this fraction
    aspect=2.2,            # expected long/short ratio of the plate
    aspect_tol=0.9,        # accepted aspect range: aspect +/- aspect_tol
    min_rect=0.60,         # min rectangularity (contour area / min-rect area)
    min_score=0.45,        # min overall score to accept a detection
    min_dark=0.15,         # min fraction of dark pixels (the black wheels) around the plate
    dark_offset=35,        # "dark" = this much darker than the field's median brightness
    max_yellow=30,         # reject pale-yellow shapes (straw): red minus blue above this...
    yellow_bright=215,     # ...unless they are this bright (the plate itself can look warm at sunset)
    smooth=0.5,            # EMA factor for position smoothing (0 = off, 0.9 = heavy)
    lost_frames=10,        # frames before tracking is declared lost
)


def parse_args():
    p = argparse.ArgumentParser(description="White-plate car detector")
    p.add_argument("--source", default="0",
                   help="camera index, video file, image file, or GStreamer pipeline")
    p.add_argument("--cam-width", type=int, default=640)
    p.add_argument("--cam-height", type=int, default=480)
    p.add_argument("--show", action="store_true", help="show preview window")
    p.add_argument("--tune", action="store_true", help="show HSV threshold sliders (needs --show)")
    p.add_argument("--udp", default=None, help="host:port to send JSON detections to")
    p.add_argument("--quiet", action="store_true", help="don't print JSON to stdout")
    p.add_argument("--save", default=None, help="write annotated output (image or .avi)")
    p.add_argument("--stream", type=int, default=0,
                   help="serve annotated video at http://<xu4-ip>:PORT (e.g. 8080)")
    p.add_argument("--stream-width", type=int, default=480, help="width of streamed video")
    p.add_argument("--stream-quality", type=int, default=60, help="JPEG quality 1-100")
    p.add_argument("--stream-mask", action="store_true",
                   help="show the white mask next to the video in the stream")
    p.add_argument("--no-record", action="store_true", help="turn off video recording")
    p.add_argument("--record-dir", default="~/recordings", help="where recordings are saved")
    p.add_argument("--no-raw", action="store_true",
                   help="only record the annotated video, not the clean camera video")
    p.add_argument("--record-fps", type=float, default=0,
                   help="fps written into the video file (0 = measure automatically)")
    p.add_argument("--record-segment", type=float, default=60,
                   help="start a new video file every N seconds")
    p.add_argument("--record-min-free-mb", type=float, default=500,
                   help="stop recording when free disk space drops below this")
    for k, v in DEFAULTS.items():
        p.add_argument("--" + k.replace("_", "-"), type=type(v), default=v)
    return p.parse_args()


# ----------------------------------------------------------------------------- detection
class PlateDetector:
    def __init__(self, cfg):
        self.cfg = cfg
        self.k_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        self.k_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        self.v_thr = cfg.v_min
        self.state = None     # smoothed (x, y, angle, w, h)
        self.missed = 0

    def white_mask(self, small):
        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        s, v = hsv[:, :, 1], hsv[:, :, 2]
        # adapt to exposure / lighting: "white" means clearly brighter than the field.
        # the median ignores the car unless it fills half the frame.
        med = float(np.median(v[::4, ::4]))
        self.v_thr = int(min(245, max(self.cfg.v_min, med + self.cfg.v_offset)))
        self.v, self.v_med = v, med
        mask = ((s <= self.cfg.s_max) & (v >= self.v_thr)).astype(np.uint8) * 255
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.k_open)     # kill speckle
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.k_close)   # bridge electronics/holes
        return mask

    def score_contour(self, c, frame_area, min_area):
        cfg = self.cfg
        area = cv2.contourArea(c)
        if area < min_area or area > cfg.max_area_frac * frame_area:
            return None
        (x, y), (w, h), ang = cv2.minAreaRect(c)
        if w < 1 or h < 1:
            return None
        rect_area = w * h
        rectangularity = area / rect_area
        if rectangularity < cfg.min_rect:
            return None
        long_, short = max(w, h), min(w, h)
        aspect = long_ / short
        if abs(aspect - cfg.aspect) > cfg.aspect_tol:
            return None
        hull_area = cv2.contourArea(cv2.convexHull(c))
        solidity = area / hull_area if hull_area > 0 else 0

        aspect_score = max(0.0, 1.0 - abs(aspect - cfg.aspect) / cfg.aspect_tol)
        score = 0.45 * rectangularity + 0.30 * aspect_score + 0.25 * solidity

        # long-axis angle, 0 = image right, clockwise positive, folded to [-90, 90)
        theta = ang if w >= h else ang + 90.0
        theta = (theta + 90.0) % 180.0 - 90.0
        return dict(x=x, y=y, w=long_, h=short, angle=theta, score=score, area=area,
                    rect=((x, y), (w, h), ang), aspect=aspect,
                    rectangularity=rectangularity)

    def dark_ring(self, rect):
        (x, y), (w, h), a = rect
        outer = cv2.boxPoints(((x, y), (w * 1.6 + 2, h * 1.6 + 2), a))
        x0, y0 = np.floor(outer.min(0)).astype(int) - 1
        x1, y1 = np.ceil(outer.max(0)).astype(int) + 2
        Hs, Ws = self.v.shape
        x0, y0, x1, y1 = max(0, x0), max(0, y0), min(Ws, x1), min(Hs, y1)
        if x1 - x0 < 2 or y1 - y0 < 2:
            return 0.0
        off = np.array([x0, y0], np.float32)
        ring = np.zeros((y1 - y0, x1 - x0), np.uint8)
        cv2.fillPoly(ring, [(outer - off).astype(np.int32)], 1)
        cv2.fillPoly(ring, [(cv2.boxPoints(rect) - off).astype(np.int32)], 0)
        roi = self.v[y0:y1, x0:x1]
        n = int(ring.sum())
        if n == 0:
            return 0.0
        return float(((roi < self.v_med - self.cfg.dark_offset) & (ring > 0)).sum()) / n

    def detect(self, frame):
        H, W = frame.shape[:2]
        scale = self.cfg.proc_width / float(W)
        if abs(scale - 1.0) < 1e-6:
            small = frame
        else:
            small = cv2.resize(frame, (self.cfg.proc_width, int(round(H * scale))),
                               interpolation=cv2.INTER_AREA)
        mask = self.white_mask(small)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        frame_area = small.shape[0] * small.shape[1]
        min_area = self.cfg.min_area_px * scale * scale
        cands = [r for r in (self.score_contour(c, frame_area, min_area) for c in contours) if r]
        diag = math.hypot(*small.shape[:2])
        kept = []
        for r in cands:
            # the car has black wheels along its sides; concrete blocks, paper and
            # litter don't. Measure dark pixels in a ring just outside the plate.
            r["dark"] = self.dark_ring(r["rect"])
            near = (self.state is not None and
                    math.hypot(r["x"] - self.state[0] * scale,
                               r["y"] - self.state[1] * scale) < 0.1 * diag)
            # be more lenient right where we are already tracking the car
            need = self.cfg.min_dark * (0.5 if near else 1.0)
            # straw is pale YELLOW (much more red than blue) and duller than the white plate
            mk = np.zeros(small.shape[:2], np.uint8)
            cv2.fillPoly(mk, [cv2.boxPoints(r["rect"]).astype(np.int32)], 1)
            if mk.any():
                bb, gg, rr = [float(np.median(ch[mk > 0])) for ch in cv2.split(small)]
                r["yellow"] = rr - bb
                if rr - bb > self.cfg.max_yellow and max(bb, gg, rr) < self.cfg.yellow_bright:
                    continue
            if r["dark"] >= need:
                r["score"] = 0.75 * r["score"] + 0.25 * min(1.0, r["dark"] / 0.35)
                kept.append(r)
        cands = kept
        best = None
        if cands:
            # the car is normally the biggest white rectangle in view; reward size
            amax = max(r["area"] for r in cands)
            for r in cands:
                r["score"] = 0.8 * r["score"] + 0.2 * (r["area"] / amax)
                # while tracking, prefer candidates close to where the car just was
                if self.state is not None:
                    d = math.hypot(r["x"] - self.state[0] * scale, r["y"] - self.state[1] * scale)
                    r["score"] += 0.15 * max(0.0, 1.0 - d / (0.25 * diag))
            best = max(cands, key=lambda r: r["score"])
        if best and best["score"] < self.cfg.min_score:
            best = None

        # scale back to full-resolution pixels
        if best:
            inv = 1.0 / scale
            best["x"] *= inv; best["y"] *= inv; best["w"] *= inv; best["h"] *= inv
            (rx, ry), (rw, rh), ra = best["rect"]
            best["rect"] = ((rx * inv, ry * inv), (rw * inv, rh * inv), ra)
        return best, mask, cands

    def track(self, det):
        """Exponential smoothing + lost-target counter."""
        a = self.cfg.smooth
        if det is None:
            self.missed += 1
            if self.missed > self.cfg.lost_frames:
                self.state = None
            return self.state is not None and self.missed == 0
        self.missed = 0
        new = np.array([det["x"], det["y"], det["angle"], det["w"], det["h"]], float)
        if self.state is None:
            self.state = new
        else:
            # unwrap angle to the nearest equivalent (axis is 180-deg periodic)
            d = (new[2] - self.state[2] + 90.0) % 180.0 - 90.0
            new[2] = self.state[2] + d
            self.state = a * self.state + (1 - a) * new
            self.state[2] = (self.state[2] + 90.0) % 180.0 - 90.0
        return True


# ----------------------------------------------------------------------------- io helpers
def open_source(src, w, h):
    if src.isdigit():
        cap = cv2.VideoCapture(int(src), cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))  # cheaper USB bandwidth
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # always process the newest frame
        return cap, False
    if src.lower().endswith((".jpg", ".jpeg", ".png", ".bmp")):
        img = cv2.imread(src)
        if img is None:
            sys.exit("Could not read image: " + src)
        return img, True
    if "!" in src:                            # GStreamer pipeline string
        return cv2.VideoCapture(src, cv2.CAP_GSTREAMER), False
    return cv2.VideoCapture(src), False


def draw(frame, det, tracker, fps, cands):
    out = frame.copy()
    H, W = out.shape[:2]
    cv2.drawMarker(out, (W // 2, H // 2), (255, 255, 0), cv2.MARKER_CROSS, 20, 1)
    if det:
        box = cv2.boxPoints(det["rect"]).astype(np.int32)
        cv2.polylines(out, [box], True, (0, 0, 255), 2)
    if tracker.state is not None:
        x, y, ang, w, _ = tracker.state
        dx, dy = math.cos(math.radians(ang)) * w / 2, math.sin(math.radians(ang)) * w / 2
        cv2.line(out, (int(x - dx), int(y - dy)), (int(x + dx), int(y + dy)), (0, 255, 255), 2)
        cv2.circle(out, (int(x), int(y)), 5, (0, 255, 0), -1)
        cv2.line(out, (W // 2, H // 2), (int(x), int(y)), (0, 255, 0), 1)
    txt = "FPS %.1f  cands %d  %s" % (fps, len(cands),
                                      "score %.2f" % det["score"] if det else "NO TARGET")
    cv2.putText(out, txt, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
    cv2.putText(out, txt, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    return out


class MjpegStreamer:
    """Tiny MJPEG-over-HTTP server: open http://<ip>:<port>/ in any browser."""

    def __init__(self, port, quality):
        import threading
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
        self.quality = quality
        self.jpg = None
        self.cond = threading.Condition()
        streamer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path != "/stream":
                    page = (b"<html><body style='margin:0;background:#111'>"
                            b"<img src='/stream' style='width:100%;height:auto'></body></html>")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.send_header("Content-Length", str(len(page)))
                    self.end_headers()
                    self.wfile.write(page)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                try:
                    while True:
                        with streamer.cond:
                            streamer.cond.wait(timeout=2.0)
                            jpg = streamer.jpg
                        if jpg is None:
                            continue
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                         b"Content-Length: " + str(len(jpg)).encode() +
                                         b"\r\n\r\n" + jpg + b"\r\n")
                except OSError:          # viewer left / Wi-Fi dropped: just stop this viewer
                    pass

        self.server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        print("Streaming on http://<this-device-ip>:%d/" % port, file=sys.stderr, flush=True)

    def push(self, img):
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if ok:
            with self.cond:
                self.jpg = buf.tobytes()
                self.cond.notify_all()


class Recorder:
    """
    Records video to disk in a background thread so slow SD-card writes never
    stall detection. Each run gets its own folder:
        <record_dir>/YYYYmmdd_HHMMSS/
            annotated_000.avi, annotated_001.avi, ...   (boxes/overlay drawn)
            raw_000.avi, ...                            (clean camera frames)
            detections.jsonl                            (one JSON line per frame)
    Files are split into short segments so a crash or power cut only loses
    the segment that was being written.
    """

    def __init__(self, cfg):
        import os
        import queue
        import threading
        self.os = os
        self.cfg = cfg
        self.dir = os.path.join(os.path.expanduser(cfg.record_dir),
                                time.strftime("%Y%m%d_%H%M%S"))
        os.makedirs(self.dir, exist_ok=True)
        self.log = open(os.path.join(self.dir, "detections.jsonl"), "w", buffering=1)
        self.q = queue.Queue(maxsize=60)
        self.dropped = 0
        self.stopped = False
        self.fps = cfg.record_fps if cfg.record_fps > 0 else None
        self.writers = {}
        self.seg_idx = 0
        self.seg_start = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()
        print("Recording to " + self.dir, file=sys.stderr, flush=True)

    def push(self, t, frames, line):
        """frames: dict name -> BGR image, e.g. {'annotated': vis, 'raw': frame}"""
        if self.stopped:
            return
        try:
            self.q.put_nowait((t, frames, line))
        except Exception:
            self.dropped += 1   # disk can't keep up: drop rather than lag the detector

    def _free_mb(self):
        st = self.os.statvfs(self.dir)
        return st.f_bavail * st.f_frsize / 1e6

    def _open_segment(self):
        for w in self.writers.values():
            w.release()
        # use the real frame rate of the segment just finished for the next one
        if self.cfg.record_fps <= 0 and self.seg_start is not None and self.seg_frames > 10:
            span = self.seg_last - self.seg_start
            if span > 0:
                self.fps = max(1.0, min(60.0, (self.seg_frames - 1) / span))
        self.writers = {}
        self.seg_start = None
        self.seg_frames = 0
        self.seg_name = "%03d" % self.seg_idx
        self.seg_idx += 1

    def _write(self, t, frames):
        if self.seg_start is None:
            self.seg_start = t
        self.seg_last = t
        self.seg_frames += 1
        for name, img in frames.items():
            w = self.writers.get(name)
            if w is None:
                h, wd = img.shape[:2]
                path = self.os.path.join(self.dir, "%s_%s.avi" % (name, self.seg_name))
                w = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), self.fps, (wd, h))
                self.writers[name] = w
            w.write(img)
        if t - self.seg_start >= self.cfg.record_segment:
            self._open_segment()

    def _run(self):
        warmup = []           # first frames, used to measure the real frame rate
        self._open_segment()
        n = 0
        while True:
            item = self.q.get()
            if item is None:
                break
            t, frames, line = item
            self.log.write(line + "\n")
            if self.fps is None:
                warmup.append((t, frames))
                if len(warmup) >= 30:
                    span = warmup[-1][0] - warmup[0][0]
                    self.fps = max(1.0, min(60.0, (len(warmup) - 1) / span)) if span > 0 else 15.0
                    print("Recording at %.1f fps" % self.fps, file=sys.stderr, flush=True)
                    for wt, wf in warmup:
                        self._write(wt, wf)
                    warmup = []
                continue
            self._write(t, frames)
            n += 1
            if n % 100 == 0 and self._free_mb() < self.cfg.record_min_free_mb:
                print("Disk almost full - recording stopped", file=sys.stderr, flush=True)
                self.stopped = True
                break
        if warmup:            # very short run: still save what we have
            self.fps = self.fps or 15.0
            for wt, wf in warmup:
                self._write(wt, wf)
        for w in self.writers.values():
            w.release()
        self.log.close()

    def close(self):
        if not self.stopped:
            self.q.put(None)
        self.thread.join(timeout=10)
        if self.dropped:
            print("Recorder dropped %d frames (disk too slow)" % self.dropped,
                  file=sys.stderr, flush=True)


def setup_tuning(cfg):
    cv2.namedWindow("tune")
    cv2.createTrackbar("S max", "tune", cfg.s_max, 255, lambda v: setattr(cfg, "s_max", v))
    cv2.createTrackbar("V min", "tune", cfg.v_min, 255, lambda v: setattr(cfg, "v_min", v))


# ----------------------------------------------------------------------------- main
def main():
    cfg = parse_args()
    det_ = PlateDetector(cfg)

    sock, addr = None, None
    if cfg.udp:
        host, port = cfg.udp.rsplit(":", 1)
        sock, addr = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), (host, int(port))

    src, is_image = open_source(cfg.source, cfg.cam_width, cfg.cam_height)
    if not is_image and not src.isOpened():
        sys.exit("Could not open source: " + cfg.source)
    if cfg.show and cfg.tune:
        setup_tuning(cfg)

    streamer = MjpegStreamer(cfg.stream, cfg.stream_quality) if cfg.stream else None
    recorder = None if (cfg.no_record or is_image) else Recorder(cfg)

    # make `kill` / systemd stop close the video files cleanly
    import signal
    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt()))
    # keep running (and recording) if the SSH / remote-desktop session that started us dies
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    if hasattr(signal, "SIGPIPE"):
        signal.signal(signal.SIGPIPE, signal.SIG_IGN)

    writer = None
    fps, t_prev = 0.0, time.time()
    try:
        while True:
            if is_image:
                frame = src
            else:
                ok, frame = src.read()
                if not ok:
                    break
            H, W = frame.shape[:2]

            det, mask, cands = det_.detect(frame)
            found = det_.track(det)

            now = time.time()
            fps = 0.9 * fps + 0.1 * (1.0 / max(now - t_prev, 1e-6)) if fps else 1.0 / max(now - t_prev, 1e-6)
            t_prev = now

            msg = {"found": bool(found), "fps": round(fps, 1), "t": round(now, 3)}
            if det_.state is not None:
                x, y, ang, w, h = det_.state
                msg.update(px=int(x), py=int(y),
                           cx=round((x - W / 2) / (W / 2), 4),
                           cy=round((y - H / 2) / (H / 2), 4),
                           angle=round(float(ang), 1), w=round(float(w), 1),
                           h=round(float(h), 1), stale=det_.missed)
                if det:
                    msg["score"] = round(det["score"], 3)
            line = json.dumps(msg)
            if not cfg.quiet:
                try:
                    print(line, flush=True)
                except OSError:          # terminal is gone: stop printing, keep working
                    cfg.quiet = True
            if sock:
                try:
                    sock.sendto(line.encode(), addr)
                except OSError:          # network down: skip this packet, keep recording
                    pass

            if cfg.show or cfg.save or streamer or recorder:
                vis = draw(frame, det, det_, fps, cands)
                if recorder:
                    frames = {"annotated": vis}
                    if not cfg.no_raw:
                        frames["raw"] = frame
                    recorder.push(now, frames, line)
                if streamer:
                    sw = cfg.stream_width
                    sh = int(round(H * sw / float(W)))
                    small_vis = cv2.resize(vis, (sw, sh), interpolation=cv2.INTER_AREA)
                    if cfg.stream_mask:
                        m = cv2.resize(mask, (sw, sh), interpolation=cv2.INTER_NEAREST)
                        small_vis = np.hstack([small_vis, cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)])
                    streamer.push(small_vis)
                if cfg.save:
                    if is_image:
                        cv2.imwrite(cfg.save, vis)
                    else:
                        if writer is None:
                            writer = cv2.VideoWriter(cfg.save, cv2.VideoWriter_fourcc(*"MJPG"),
                                                     20, (W, H))
                        writer.write(vis)
                if cfg.show:
                    cv2.imshow("detector", vis)
                    cv2.imshow("white mask", mask)
                    key = cv2.waitKey(0 if is_image and not cfg.tune else 1) & 0xFF
                    if key in (27, ord("q")):
                        break
            if is_image and not (cfg.show and cfg.tune):
                break
    except KeyboardInterrupt:
        pass
    finally:
        if not is_image:
            src.release()
        if writer:
            writer.release()
        if recorder:
            recorder.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
