#!/usr/bin/env python3
"""
field_mapper.py - live crop/straw mapping + UGV detection from the drone camera,
WITHOUT the flight controller (frames are lined up by image matching).

Use it for tests and when the flight controller is not connected. For the mission,
the map is built in metres from a ugv_localizer.py recording instead (build_map.py),
so it lines up with the UGV position fixes - see ../README.md and ../../MISSION.md.

Every frame:
  1. finds the UGV (car_detector.py from ugv_pose_estimation/uav/xu4)
  2. segments crop (green, occupied) and straw/soil (free), finds the beds, scores
     their health and highlights the priority strip next to the chosen beds
  3. stitches the frame into a map of everything seen so far

Outputs
  - live stream  : http://<xu4-ip>:PORT   (camera view | stitched map)
  - recordings   : ~/recordings/<time>/  annotated_*.avi, raw_*.avi, detections.jsonl,
                   global_map.png, occupancy.npy, beds.json  (map files every 30 s)
  - UDP (option) : one JSON per frame

Usage (from this folder)
  python3 field_mapper.py --stream 8080 --quiet --map-every 2 --no-annotated
  python3 field_mapper.py --source ~/recordings/<run>/raw_000.avi --stream 8080 --no-record
"""

import argparse
import json
import math
import os
import signal
import socket
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "..", "ugv_pose_estimation", "uav", "xu4")))
sys.path.insert(0, HERE)
import car_detector as cd                                   # noqa: E402
import field_segmentation as fs                             # noqa: E402
from field_segmentation import CROP, FREE, health_color     # noqa: E402
from field_map import StitchedMap                           # noqa: E402

MAP_DEFAULTS = dict(
    map_size=1400,          # stitched map size in cells (square)
    map_scale=0.5,          # map cells per segmentation pixel of the first frame
    map_every=1,            # update the map every N frames (raise if fps is low)
    map_min_beds=1,         # only add frames with this many beds in view (0 = every frame)
    map_save_every=30.0,    # save map files every N seconds
)

# =============================================================================== drawing
def draw_view(frame, scale, labels, res, det, fps, map_ok):
    """Camera view with segmentation, beds, priority lane and car."""
    H, W = frame.shape[:2]
    out = frame.copy()
    big = lambda a: cv2.resize(a, (W, H), interpolation=cv2.INTER_NEAREST)
    lab = big(labels)
    tint = out.copy()
    tint[lab == CROP] = (0, 160, 0)
    tint[lab == FREE] = (230, 230, 230)
    out = cv2.addWeighted(out, 0.6, tint, 0.4, 0)
    tgt = big(res["target"])
    out[tgt > 0] = (0, 220, 255)
    bl = big(res["bed_labels"].astype(np.uint16))
    for b in res["beds"]:
        m = (bl == b["id"]).astype(np.uint8)
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(out, cnts, -1, health_color(b["health"]), 2)
        px, py = int(b["cx"] / scale), int(b["cy"] / scale)
        t = "#%d %.0f%%" % (b["priority_rank"], 100 * b["health"])
        cv2.putText(out, t, (px - 25, py), 0, 0.5, (0, 0, 0), 3)
        cv2.putText(out, t, (px - 25, py), 0, 0.5, (255, 255, 255), 1)
    if det:
        cv2.polylines(out, [cv2.boxPoints(det["rect"]).astype(np.int32)], True, (0, 0, 255), 2)
    # row direction arrow
    a = math.radians(res["angle"])
    cv2.arrowedLine(out, (W - 40 - int(25 * math.cos(a)), 40 - int(25 * math.sin(a))),
                    (W - 40 + int(25 * math.cos(a)), 40 + int(25 * math.sin(a))), (255, 255, 0), 2)
    txt = "FPS %.1f  beds %d  car %s  map %s" % (fps, len(res["beds"]), "YES" if det else "no",
                                               "OK" if map_ok else "LOST")
    cv2.rectangle(out, (0, 0), (W, 24), (40, 40, 40), -1)
    cv2.putText(out, txt, (6, 16), 0, 0.45, (255, 255, 255), 1)
    return out


# =============================================================================== main
def parse_args():
    p = argparse.ArgumentParser(description="Crop-bed mapper + UGV detector")
    p.add_argument("--source", default="0")
    p.add_argument("--cam-width", type=int, default=640)
    p.add_argument("--cam-height", type=int, default=480)
    p.add_argument("--stream", type=int, default=0)
    p.add_argument("--stream-width", type=int, default=800, help="width of the streamed view+map")
    p.add_argument("--stream-quality", type=int, default=60)
    p.add_argument("--stream-every", type=int, default=2, help="send every Nth frame to the stream")
    p.add_argument("--udp", default=None)
    p.add_argument("--quiet", action="store_true")
    p.add_argument("--show", action="store_true")
    p.add_argument("--no-record", action="store_true")
    p.add_argument("--no-raw", action="store_true", help="don't record the plain camera video")
    p.add_argument("--no-annotated", action="store_true",
                   help="don't record the overlay view (faster; it can be regenerated from raw)")
    p.add_argument("--record-dir", default="~/recordings")
    p.add_argument("--record-fps", type=float, default=0)
    p.add_argument("--record-segment", type=float, default=60)
    p.add_argument("--record-min-free-mb", type=float, default=500)
    p.add_argument("--max-frames", type=int, default=0, help="stop after N frames (testing)")
    for d in (cd.DEFAULTS, MAP_DEFAULTS):
        for k, v in d.items():
            p.add_argument("--" + k.replace("_", "-"), type=type(v), default=v)
    fs.add_args(p)
    return p.parse_args()


def main():
    cfg = parse_args()
    detector = cd.PlateDetector(cfg)
    seg = fs.Segmenter(cfg)
    beds = fs.BedAnalyzer(cfg)

    src, is_image = cd.open_source(cfg.source, cfg.cam_width, cfg.cam_height)
    if not is_image and not src.isOpened():
        sys.exit("Could not open source: " + cfg.source)

    sock = addr = None
    if cfg.udp:
        host, port = cfg.udp.rsplit(":", 1)
        sock, addr = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), (host, int(port))
    streamer = cd.MjpegStreamer(cfg.stream, cfg.stream_quality) if cfg.stream else None
    recorder = None if (cfg.no_record or is_image) else cd.Recorder(cfg)
    out_dir = recorder.dir if recorder else os.path.expanduser(
        os.path.join("~/maps", time.strftime("%Y%m%d_%H%M%S")))
    os.makedirs(out_dir, exist_ok=True)
    print("Map files will be saved to " + out_dir, file=sys.stderr, flush=True)

    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt()))
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    if hasattr(signal, "SIGPIPE"):
        signal.signal(signal.SIGPIPE, signal.SIG_IGN)

    gmap = None
    fps, t_prev, t_save, n = 0.0, time.time(), time.time(), 0
    map_img = None
    try:
        while True:
            if is_image:
                frame = src
            else:
                ok, frame = src.read()
                if not ok:
                    break
            n += 1
            H, W = frame.shape[:2]

            # --- job 1: the car
            det, _, _ = detector.detect(frame)
            found = detector.track(det)

            # --- job 2: crop / straw segmentation and beds in this frame
            scale = cfg.seg_width / float(W)
            small = cv2.resize(frame, (cfg.seg_width, int(round(H * scale))), interpolation=cv2.INTER_AREA)
            labels, vari = seg.run(small)
            valid = np.ones(labels.shape, np.uint8)
            if det:                                   # the car is not part of the field
                box = (cv2.boxPoints(det["rect"]) * scale)
                (bx, by), (bw, bh), ba = cv2.minAreaRect(box.astype(np.float32))
                big_box = cv2.boxPoints(((bx, by), (bw * 1.8 + 4, bh * 1.8 + 4), ba)).astype(np.int32)
                cv2.fillPoly(valid, [big_box], 0)
                labels[valid == 0] = 0
            res = beds.run(labels, vari)

            # --- global map
            if gmap is None:
                gmap = StitchedMap(cfg.map_size, cfg.map_scale, labels.shape)
            if n % cfg.map_every == 0 or n == 1:
                gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
                fmask = (valid * 255).astype(np.uint8)
                fmask[:8], fmask[-8:], fmask[:, :8], fmask[:, -8:] = 0, 0, 0, 0
                if gmap.register(gray, fmask) and len(res["beds"]) >= cfg.map_min_beds:
                    gmap.integrate(labels, vari, valid)
            car_map = None
            if gmap.ok and detector.state is not None:
                car_map = gmap.to_map(detector.state[0] * scale, detector.state[1] * scale)
                pt = (int(car_map[0]), int(car_map[1]))
                if not gmap.track or math.hypot(pt[0] - gmap.track[-1][0], pt[1] - gmap.track[-1][1]) > 2:
                    gmap.track.append(pt)
            if n % 30 == 1:
                gmap.analyse(beds)

            # next target for the car: nearest priority-lane cell on the global map
            target_map = None
            a = gmap.analysis
            if a is not None and car_map is not None and a["target"].any():
                ty, tx = np.where(a["target"] > 0)
                mx, my = tx / a["f"] + a["x0"], ty / a["f"] + a["y0"]
                i = int(np.argmin((mx - car_map[0]) ** 2 + (my - car_map[1]) ** 2))
                target_map = (round(float(mx[i]), 1), round(float(my[i]), 1))

            now = time.time()
            dt = max(now - t_prev, 1e-6); t_prev = now
            fps = 0.9 * fps + 0.1 / dt if fps else 1.0 / dt

            msg = {"t": round(now, 3), "fps": round(fps, 1), "found": bool(found),
                   "map_ok": gmap.ok, "row_angle": round(res["angle"], 1),
                   "beds_in_view": [{k: b[k] for k in ("priority_rank", "health", "cover", "cx", "cy")}
                                    for b in res["beds"][:5]]}
            if detector.state is not None:
                x, y, ang, w, h = detector.state
                msg.update(px=int(x), py=int(y), angle=round(float(ang), 1),
                           cx=round((x - W / 2) / (W / 2), 4), cy=round((y - H / 2) / (H / 2), 4))
            if car_map:
                msg["car_map"] = [round(car_map[0], 1), round(car_map[1], 1)]
            if target_map:
                msg["target_map"] = target_map
            line = json.dumps(msg)
            if not cfg.quiet:
                try:
                    print(line, flush=True)
                except OSError:
                    cfg.quiet = True
            if sock:
                try:
                    sock.sendto(line.encode(), addr)
                except OSError:
                    pass

            # --- visuals (stream / record / window)
            stream_now = streamer is not None and n % max(1, cfg.stream_every) == 0
            need_panel = stream_now or cfg.show or (recorder and not cfg.no_annotated)
            panel = None
            if need_panel:
                view = draw_view(frame, scale, labels, res, det, fps, gmap.ok)
                if map_img is None or n % 5 == 0:
                    map_img = gmap.render(H)
                panel = np.hstack([view, map_img])
            if recorder:
                frames = {}
                if not cfg.no_annotated:
                    frames["annotated"] = panel
                if not cfg.no_raw:
                    frames["raw"] = frame
                recorder.push(now, frames, line)
            if need_panel:
                if stream_now:
                    sw = cfg.stream_width
                    streamer.push(cv2.resize(panel, (sw, int(panel.shape[0] * sw / panel.shape[1])),
                                             interpolation=cv2.INTER_AREA))
                if cfg.show:
                    cv2.imshow("field mapper", panel)
                    if (cv2.waitKey(0 if is_image else 1) & 0xFF) in (27, ord("q")):
                        break
            if now - t_save > cfg.map_save_every:
                gmap.save(out_dir); t_save = now
            if is_image or (cfg.max_frames and n >= cfg.max_frames):
                break
    except KeyboardInterrupt:
        pass
    finally:
        if gmap is not None:
            gmap.analyse(beds)
            gmap.save(out_dir)
            print("Saved map to " + out_dir, file=sys.stderr, flush=True)
        if not is_image:
            src.release()
        if recorder:
            recorder.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
