#!/usr/bin/env python3
"""
build_map.py - build the field map (in metres) from a ugv_localizer.py recording.

Phase 1 of the mission (see ../../MISSION.md): the drone flies the survey grid while
ugv_localizer.py records the raw camera video and, for every frame, the drone's
position and attitude from the flight controller (detections.jsonl). This script
projects every frame onto the ground with that pose, so the map lands in the same
takeoff/EKF frame as the UGV position fixes, and writes the map package for the UGV.

    python3 build_map.py ~/recordings/20261205_101500
    python3 build_map.py ~/recordings/20261205_101500 --out ~/maps/field_a --step 2

The recording must have raw video (do not run the localizer with --no-raw or
--no-record) and a GPS position (world = true). Only frames flown at a steady survey
height are used (takeoff, climb and landing are skipped automatically).

Output folder (default <run>/map_package), described in ../MAP_FORMAT.md:
    map.json  map.yaml  occupancy.png  layers.npz  preview.png  MANIFEST.sha256
"""

import argparse
import glob
import json
import math
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
XU4 = os.path.normpath(os.path.join(HERE, "..", "..", "ugv_pose_estimation", "uav", "xu4"))
sys.path.insert(0, XU4)
sys.path.insert(0, HERE)
_argv, sys.argv = sys.argv, sys.argv[:1]     # ugv_localizer parses nothing at import, but be safe
import car_detector as cd                    # noqa: E402
import ugv_localizer as L                    # noqa: E402
sys.argv = _argv
import field_segmentation as fs              # noqa: E402
from field_map import CROP as fm_CROP  # noqa: E402
from field_map import GroundMap, SegCamera, centre_weight, ground_points, write_package  # noqa: E402


def parse_args():
    p = argparse.ArgumentParser(description="Build the metric field map from a localizer recording")
    p.add_argument("run", help="recording folder from ugv_localizer.py (has raw_*.avi, detections.jsonl)")
    p.add_argument("--out", default=None, help="map package folder (default <run>/map_package)")
    p.add_argument("--res", type=float, default=0.05, help="map cell size, metres")
    p.add_argument("--step", type=int, default=2, help="use every Nth frame (speed)")
    p.add_argument("--min-height", type=float, default=4.0, help="ignore frames below this height (m)")
    p.add_argument("--height-band", type=float, default=1.5,
                   help="only use frames within +/- this many metres of the survey height "
                        "(the median height above --min-height); 0 = use all")
    p.add_argument("--max-tilt", type=float, default=12.0, help="ignore frames tilted more (deg)")
    p.add_argument("--edge-trim", type=float, default=0.04, help="ignore this fraction at the image edges")
    p.add_argument("--t-start", type=float, default=None, help="only frames after this time (unix s)")
    p.add_argument("--t-end", type=float, default=None, help="only frames before this time (unix s)")
    p.add_argument("--calib", default=None, help="camera_calib.json (default: the one the run used)")
    p.add_argument("--hfov", type=float, default=None, help="if no calibration: horizontal FOV, deg")
    p.add_argument("--row-smooth-m", type=float, default=2.0, help="along-row smoothing length, m")
    p.add_argument("--lane-m", type=float, default=0.5, help="width of the priority strip, m")
    p.add_argument("--min-bed-m2", type=float, default=1.0, help="smallest bed kept, m^2")
    p.add_argument("--lane-search-m", type=float, default=1.5,
                   help="a lane is free ground with a bed directly beside it within this distance, m")
    p.add_argument("--survey", default=None,
                   help="survey.json from survey_mission.py: keep only the surveyed field (+ --crop-margin). "
                        "Default: survey.json in this folder if it was written in the 12 h before the recording")
    p.add_argument("--crop-margin", type=float, default=1.0, help="metres kept around the surveyed field")
    p.add_argument("--field", default=None,
                   help="HEADING,CORNER_N,CORNER_E,LENGTH,WIDTH: the field to keep, relative to the takeoff point "
                        "(as survey_mission.py takes them), instead of the one in survey.json. For when the real "
                        "field turns out bigger or offset from what was planned; no need to fly again")
    p.add_argument("--no-crop", action="store_true", help="map everything the camera saw (no survey.json)")
    p.add_argument("--home-ne", default=None,
                   help="N,E of the takeoff point in the map frame, if the recording started in the air")
    p.add_argument("--max-frames", type=int, default=0, help="stop after N frames (testing)")
    p.add_argument("--quiet", action="store_true")
    fs.add_args(p)
    return p.parse_args()


def load_run(run):
    info_path = os.path.join(run, "run_info.json")
    info = {}
    if os.path.exists(info_path):
        with open(info_path) as f:
            info = json.load(f).get("args", {})
    lines = []
    with open(os.path.join(run, "detections.jsonl")) as f:
        for ln in f:
            ln = ln.strip()
            if ln:
                try:
                    lines.append(json.loads(ln))
                except ValueError:
                    lines.append({})            # keep the index in step with the video
    videos = sorted(glob.glob(os.path.join(run, "raw_*.avi")))
    return info, lines, videos


def load_intrinsics(args, info, W, H):
    cands = [args.calib] if args.calib else []
    c = info.get("calib")
    if c:
        cands += [c, os.path.join(XU4, c), os.path.join(XU4, os.path.basename(c))]
    for path in cands:
        if path and os.path.exists(os.path.expanduser(path)):
            ns = argparse.Namespace(calib=os.path.expanduser(path), hfov=None)
            K, D = L.load_camera(ns, W, H)
            return K, D, path
    hfov = args.hfov or info.get("hfov")
    if hfov is None:
        sys.exit("No camera calibration found (tried %s). Pass --calib or --hfov." % cands)
    fx = (W / 2.0) / math.tan(math.radians(hfov) / 2)
    print("WARNING: no calibration, using hfov %.1f deg without distortion correction" % hfov,
          file=sys.stderr)
    return np.array([[fx, 0, W / 2.0], [0, fx, H / 2.0], [0, 0, 1]]), np.zeros(5), "hfov %.1f" % hfov


def find_survey(args, lines):
    """The survey.json to crop to, or None. Explicit --survey, else ./survey.json if it was
    written in the 12 h before the recording started (a later or older one is another survey)."""
    if args.no_crop:
        return None
    if args.survey:
        return os.path.expanduser(args.survey)
    path = "survey.json"
    if not os.path.exists(path):
        return None
    try:
        with open(path) as f:
            created = time.mktime(time.strptime(json.load(f)["created"], "%Y-%m-%d %H:%M:%S"))
    except (ValueError, KeyError, OSError):
        return None
    t0 = next((m["t"] for m in lines if m.get("t")), None)
    if t0 is None or not (t0 - 12 * 3600 <= created <= t0 + 60):
        print("note: ./survey.json is from another time than this recording; not cropping "
              "(pass --survey to use it anyway)", file=sys.stderr)
        return None
    return path


def takeoff_point(lines):
    """(north, east) of the takeoff point in the map frame: the drone's position in the frames
    recorded on the ground before it climbed (the localizer is started before arming)."""
    pts = [(m["drone"]["n"], m["drone"]["e"], m["drone"]["d"]) for m in lines
           if m.get("world") and m.get("drone")]
    if len(pts) < 5:
        return None
    d0 = float(np.median([p[2] for p in pts[:10]]))
    if -d0 > 3.0:                                  # already well up when the recording started
        return None
    ground = []
    for n, e, d in pts:
        if d0 - d > 1.5:                           # climbed: the ground frames are over
            break
        ground.append((n, e))
    if not ground:
        return None
    g = np.array(ground[-25:])
    return float(np.median(g[:, 0])), float(np.median(g[:, 1]))


def field_mask(gm, shape, survey, home, margin):
    """True for map cells inside the surveyed field rectangle (+ margin)."""
    f = survey["field"]
    h = math.radians(f["heading_deg"])
    u = np.array([math.cos(h), math.sin(h)])          # along the beds
    v = np.array([-math.sin(h), math.cos(h)])         # to the right, across
    c = np.array(home, float) + np.array(f["corner_ne"], float)
    rows, cols = shape
    n = gm.north_max - (np.arange(rows) + 0.5) * gm.res
    e = gm.east_min + (np.arange(cols) + 0.5) * gm.res
    dn, de = n[:, None] - c[0], e[None, :] - c[1]
    along, across = dn * u[0] + de * u[1], dn * v[0] + de * v[1]
    return ((along >= -margin) & (along <= f["length_m"] + margin) &
            (across >= -margin) & (across <= f["width_m"] + margin))


def frame_pose(msg, r_body_cam, lever):
    """(R_nc, p_cam, ground_d, height, tilt_deg) from one detections.jsonl line, or None."""
    d = msg.get("drone")
    if not d or not msg.get("world"):
        return None
    roll, pitch, yaw = (math.radians(d[k]) for k in ("roll", "pitch", "yaw"))
    R_nb = L.r_ned_body(roll, pitch, yaw)
    p_cam = np.array([d["n"], d["e"], d["d"]], float) + R_nb @ lever
    if d.get("rng") is not None:              # rangefinder: real height above this ground
        h = d["rng"] * math.cos(roll) * math.cos(pitch)
        ground_d = p_cam[2] + h
    else:                                     # flat field at the origin's ground level
        ground_d = 0.0
        h = -p_cam[2]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, math.cos(roll) * math.cos(pitch)))))
    return R_nb @ r_body_cam, p_cam, ground_d, h, tilt


def main():
    args = parse_args()
    run = os.path.expanduser(args.run)
    out = os.path.expanduser(args.out) if args.out else os.path.join(run, "map_package")
    info, lines, videos = load_run(run)
    if not videos:
        sys.exit("No raw_*.avi in %s: run ugv_localizer.py without --no-raw / --no-record." % run)
    if info.get("origin") not in (None, "ekf"):
        print("WARNING: this run used --origin %s. For the two-phase mission use --origin ekf so "
              "the map and the UGV fixes share the same origin (see MISSION.md)." % info.get("origin"),
              file=sys.stderr)
    if info.get("enu"):
        print("note: run used --enu; the drone pose in the log is NED either way, the map is NED.",
              file=sys.stderr)

    lever = np.array([float(v) for v in str(info.get("cam_offset", "0,0,0")).split(",")])
    r_body_cam = (L.rot_x(math.radians(info.get("cam_roll", 0.0))) @
                  L.rot_y(math.radians(info.get("cam_pitch", 0.0))) @
                  L.rot_z(math.radians(info.get("cam_rot", 0.0))) @ L.R_BODY_CAM0)

    cap0 = cv2.VideoCapture(videos[0])
    ok, f0 = cap0.read()
    cap0.release()
    if not ok:
        sys.exit("Could not read " + videos[0])
    H, W = f0.shape[:2]
    K, D, calib_src = load_intrinsics(args, info, W, H)
    sw = args.seg_width
    sh = int(round(H * sw / float(W)))
    cam = SegCamera(K, D, (W, H), (sw, sh))

    # ---- pass 1: which frames to use, and how big the map must be
    poses = [frame_pose(m, r_body_cam, lever) if m else None for m in lines]
    heights = [p[3] for p in poses if p is not None and p[3] >= args.min_height]
    if not heights:
        sys.exit("No frames with a GPS position above %.1f m. Was the flight controller connected "
                 "with a GPS fix (world = true in detections.jsonl)?" % args.min_height)
    survey_h = float(np.median(heights))
    use = []
    for i, (p, m) in enumerate(zip(poses, lines)):
        if p is None or i % args.step:
            continue
        _, _, _, h, tilt = p
        t = m.get("t", 0)
        if h < args.min_height or tilt > args.max_tilt:
            continue
        if args.height_band > 0 and abs(h - survey_h) > args.height_band:
            continue
        if (args.t_start and t < args.t_start) or (args.t_end and t > args.t_end):
            continue
        use.append(i)
    if args.max_frames:
        use = use[:args.max_frames]
    if not use:
        sys.exit("No usable frames (check --min-height / --height-band / --max-tilt).")
    corners = np.float32([[0, 0], [sw - 1, 0], [sw - 1, sh - 1], [0, sh - 1]])
    ne = []
    for i in use:
        R_nc, p_cam, ground_d, _, _ = poses[i]
        g = ground_points(cam, R_nc, p_cam, ground_d, corners)
        if g is not None:
            ne.append(g)
    ne = np.vstack(ne)
    margin = 1.0
    n0, e0 = ne.min(0) - margin
    n1, e1 = ne.max(0) + margin
    if (n1 - n0) > 300 or (e1 - e0) > 300:
        sys.exit("Map would be %.0f x %.0f m - check the pose log (GPS glitch?)." % (n1 - n0, e1 - e0))
    gm = GroundMap(n0, n1, e0, e1, args.res)
    if not args.quiet:
        print("Survey height %.1f m, %d of %d frames used, map %.1f x %.1f m at %.0f cm cells"
              % (survey_h, len(use), len(lines), n1 - n0, e1 - e0, 100 * args.res), file=sys.stderr)

    # ---- pass 2: segment and place every used frame
    seg = fs.Segmenter(args)
    detector = cd.PlateDetector(argparse.Namespace(**cd.DEFAULTS))
    weight0 = centre_weight((sw, sh), args.edge_trim)
    want = set(use)
    idx, used, t0 = -1, 0, time.time()
    for vpath in videos:
        cap = cv2.VideoCapture(vpath)
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            idx += 1
            if idx >= len(lines):
                break
            if idx not in want:
                continue
            small = cv2.resize(frame, (sw, sh), interpolation=cv2.INTER_AREA)
            labels, vari = seg.run(small)
            weight = weight0.copy()
            det, _, _ = detector.detect(frame)
            if det:                         # the UGV is not part of the field
                (bx, by), (bw, bh), ba = det["rect"]
                s = sw / float(W)
                box = cv2.boxPoints(((bx * s, by * s), (bw * s * 1.8 + 4, bh * s * 1.8 + 4), ba))
                m = np.ones((sh, sw), np.uint8)
                cv2.fillPoly(m, [box.astype(np.int32)], 0)
                weight *= m
                labels[m == 0] = 0
            R_nc, p_cam, ground_d, _, _ = poses[idx]
            if gm.integrate(cam, labels, vari, weight, R_nc, p_cam, ground_d):
                used += 1
            if not args.quiet and used and used % 100 == 0:
                print("  %d frames placed (%.1f s)" % (used, time.time() - t0), file=sys.stderr)
        cap.release()
    if idx + 1 != len(lines) and not args.quiet:
        print("note: %d video frames vs %d log lines (a recording cut short?); used the overlap"
              % (idx + 1, len(lines)), file=sys.stderr)

    # ---- analyse the whole map and save the package
    lab, vari, seen = gm.labels()
    survey_path = find_survey(args, lines)
    if args.field:
        v = [float(x) for x in args.field.split(",")]
        if len(v) != 5:
            sys.exit("--field needs HEADING,CORNER_N,CORNER_E,LENGTH,WIDTH")
        survey = dict(field=dict(heading_deg=v[0], corner_ne=[v[1], v[2]], length_m=v[3], width_m=v[4]))
        survey_path = "--field"
    elif survey_path:
        with open(survey_path) as f:
            survey = json.load(f)
    if survey_path:
        home = tuple(float(v) for v in args.home_ne.split(",")) if args.home_ne else takeoff_point(lines)
        if home is None:
            sys.exit("Can't tell where the drone took off (the recording started in the air?). "
                     "Pass --home-ne N,E, or --no-crop.")
        keep = field_mask(gm, lab.shape, survey, home, args.crop_margin)
        # crop just outside the cut: the field may be bigger than, or offset from, what was planned
        ring = field_mask(gm, lab.shape, survey, home, args.crop_margin + 1.5) & ~keep
        cut = float((ring & (lab == fm_CROP)).sum()) * gm.res ** 2
        inside = float((keep & (lab == fm_CROP)).sum()) * gm.res ** 2
        lab = np.where(keep, lab, 0).astype(lab.dtype)
        seen = seen & keep
        vari = np.where(keep, vari, np.nan)
        meta_crop = dict(survey=os.path.abspath(survey_path), takeoff_ne=[round(home[0], 2), round(home[1], 2)],
                         margin_m=args.crop_margin, field=survey["field"])
        meta_crop["crop_cut_m2"] = round(cut, 1)
        if not args.quiet:
            f_ = survey["field"]
            print("Cropped to the surveyed field: %.0f x %.0f m from %s (+%.1f m), takeoff at N %.1f E %.1f"
                  % (f_["length_m"], f_["width_m"], survey_path, args.crop_margin, home[0], home[1]),
                  file=sys.stderr)
        if cut > max(2.0, 0.05 * inside):
            print("WARNING: %.0f m^2 of crop lies just outside the crop (%.0f m^2 inside). The field may be "
                  "bigger than, or offset from, the planned one: check preview.png of a --no-crop build, then "
                  "give the real field with --field HEADING,CORNER_N,CORNER_E,LENGTH,WIDTH or a bigger "
                  "--crop-margin." % (cut, inside), file=sys.stderr)
    else:
        meta_crop = None
        if not args.quiet:
            print("note: not cropped to the field (no survey.json); everything the camera saw is mapped. "
                  "Pass --survey <path to survey.json> to keep only the field.", file=sys.stderr)
    an = fs.BedAnalyzer(args).run(lab, vari, valid=seen, max_width=10 ** 9,
                                  kernel_px=args.row_smooth_m / args.res,
                                  lane_px=args.lane_m / args.res,
                                  min_area_px=args.min_bed_m2 / (args.res ** 2),
                                  lane_search_px=args.lane_search_m / args.res)
    track = [(p[1][0], p[1][1]) for p in (poses[i] for i in use)]
    ugv, ugv_dets = [], []
    for m in lines:
        if m.get("found") and m.get("world") and "ugv" in m:
            g = m["ugv"]
            enu = m.get("frame") == "takeoff_enu"
            ugv.append((g["y"], g["x"]) if enu else (g["x"], g["y"]))
            yaw = float(g.get("yaw", 0.0))
            ugv_dets.append((ugv[-1][0], ugv[-1][1], (90.0 - yaw) if enu else yaw))
    meta = dict(run=os.path.abspath(run), origin=info.get("origin", "unknown"), frames_used=used,
                survey_height_m=round(survey_h, 2), calibration=str(calib_src),
                priority=args.priority, segmentation={k: getattr(args, k) for k in fs.DEFAULTS},
                built=time.strftime("%Y-%m-%d %H:%M:%S"), crop=meta_crop)
    summary = write_package(out, gm, lab, vari, seen, an, meta, track=track, ugv=ugv[::5], ugv_dets=ugv_dets)
    print("Map package written to %s  (%d frames, %.0f s)" % (out, used, time.time() - t0))
    print("  %d beds, %d lanes, crop %.1f m^2, free %.1f m^2"
          % (len(summary["beds"]), len(summary["lanes"]), summary["stats"]["crop_m2"],
             summary["stats"]["free_m2"]))
    for b in summary["beds"][:5]:
        print("  bed  #%d  health %3.0f%%  centre N %.1f E %.1f  length %.1f m"
              % (b["priority_rank"], 100 * b["health"], b["centre_ne"][0], b["centre_ne"][1], b["length_m"]))
    us = summary.get("ugv_start")
    if us is None:
        print("  UGV: not seen during the survey (the UGV side needs --start-lane then)")
    else:
        print("  UGV: parked at N %.1f E %.1f (%d detections, spread %.2f m)%s"
              % (us["centre_ne"][0], us["centre_ne"][1], us["detections"], us["spread_m"],
                 "" if "lane_id" not in us else ", %.2f m from lane id %d, end %s"
                 % (us["lane_distance_m"], us["lane_id"], us["near_end"])))
        if us["moved"]:
            print("  WARNING: the UGV seems to have moved during the survey; check its start position")
    for Ln in summary["lanes"][:3]:
        print("  lane L%d  next to beds %s  from N %.1f E %.1f to N %.1f E %.1f"
              % (Ln["priority_rank"], Ln["beds"], Ln["end_a_ne"][0], Ln["end_a_ne"][1],
                 Ln["end_b_ne"][0], Ln["end_b_ne"][1]))


if __name__ == "__main__":
    main()
