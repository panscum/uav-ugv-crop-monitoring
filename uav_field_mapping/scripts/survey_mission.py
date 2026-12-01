#!/usr/bin/env python3
"""
survey_mission.py - plan (and optionally upload) the phase 1 survey flight.

The drone flies back-and-forth passes over the field at a fixed height, with enough
side overlap that every part of the field is seen, then returns above the takeoff
point and HOVERS there (it does not land), ready for phase 2. See ../../MISSION.md.

The field is described relative to the takeoff point (where the drone sits when you
run this with --fc, or --home for planning on a laptop):

        --heading  direction of the field's long side, degrees from north
        --corner   N,E metres from the takeoff point to the corner where the passes start
        --length   field length along --heading (m)
        --width    field width to the RIGHT of --heading, looking along it (m)

        corner ---------- length ----------->   (heading)
          |
        width   passes run along the length, stepping to the right
          v

Plan only (writes survey.waypoints + survey.png, nothing is sent anywhere):
    python3 survey_mission.py --home 31.4704,74.4106 --heading 30 --corner 2,-4 \
        --length 30 --width 15 --alt 10

Plan and upload to the flight controller (on the XU4, BEFORE starting ugv_localizer.py,
because only one program can use the flight controller's USB port):
    python3 survey_mission.py --fc /dev/serial/by-id/<ArduPilot> --heading 30 \
        --corner 2,-4 --length 30 --width 15 --alt 10

This script NEVER arms the drone or changes its flight mode. The pilot takes off
(LOITER), switches to AUTO with the transmitter, and can take over at any time by
switching back. The mission ends hovering above the takeoff point (LOITER_UNLIM).
You can also open survey.waypoints in Mission Planner, check it on the map and upload
it from there instead.
"""

import argparse
import json
import math
import os
import sys
import time

import numpy as np

R_EARTH = 6378137.0

# MAVLink numbers used here (so planning works without pymavlink installed)
MAV_FRAME_GLOBAL = 0
MAV_FRAME_GLOBAL_RELATIVE_ALT = 3
MAV_FRAME_GLOBAL_RELATIVE_ALT_INT = 6
CMD_NAV_WAYPOINT = 16
CMD_NAV_LOITER_UNLIM = 17
CMD_NAV_TAKEOFF = 22
CMD_DO_CHANGE_SPEED = 178
CMD_REQUEST_MESSAGE = 512
MSG_ID_HOME_POSITION = 242
MAV_MISSION_ACCEPTED = 0


# =============================================================================== planning
def parse_pair(s):
    a, b = (float(v) for v in s.split(","))
    return a, b


def camera_fov(args):
    """(horizontal, vertical) field of view in degrees, from the calibration or --hfov."""
    if args.calib and os.path.exists(args.calib):
        with open(args.calib) as f:
            c = json.load(f)
        K = np.array(c["K"], float)
        w, h = c["width"], c["height"]
        return (2 * math.degrees(math.atan(w / 2.0 / K[0, 0])),
                2 * math.degrees(math.atan(h / 2.0 / K[1, 1])))
    hfov = args.hfov
    vfov = 2 * math.degrees(math.atan(math.tan(math.radians(hfov) / 2) * args.aspect))
    return hfov, vfov


def plan_survey(corner_ne, heading_deg, length, width, alt, cross_fov_deg, along_fov_deg,
                sidelap=0.6, overrun=3.0, speed=2.0, fps=5.0, cross_px=640):
    """Back-and-forth passes. Returns (list of (n, e) waypoints, stats dict)."""
    h = math.radians(heading_deg)
    u = np.array([math.cos(h), math.sin(h)])          # along the field
    v = np.array([-math.sin(h), math.cos(h)])         # to the right of the heading
    c = np.array(corner_ne, float)
    foot_cross = 2 * alt * math.tan(math.radians(cross_fov_deg) / 2)
    foot_along = 2 * alt * math.tan(math.radians(along_fov_deg) / 2)
    max_spacing = foot_cross * (1 - sidelap)
    n_pass = max(2, int(math.ceil(width / max_spacing)) + 1)
    spacing = width / (n_pass - 1)
    wps = []
    for i in range(n_pass):
        lat = i * spacing
        a0, a1 = (-overrun, length + overrun) if i % 2 == 0 else (length + overrun, -overrun)
        wps.append(tuple(c + u * a0 + v * lat))
        wps.append(tuple(c + u * a1 + v * lat))
    path = sum(math.hypot(wps[i + 1][0] - wps[i][0], wps[i + 1][1] - wps[i][1])
               for i in range(len(wps) - 1))
    step = speed / fps
    stats = dict(passes=n_pass, spacing_m=round(spacing, 2), max_spacing_m=round(max_spacing, 2),
                 footprint_cross_m=round(foot_cross, 2), footprint_along_m=round(foot_along, 2),
                 sidelap=round(1 - spacing / foot_cross, 2),
                 frame_overlap=round(1 - step / foot_along, 2),
                 ground_res_cm=round(100 * foot_cross / float(cross_px), 1),
                 path_m=round(path, 1),
                 est_time_s=int(path / speed + 6 * n_pass + 2 * alt / 1.5 + 20))
    return wps, stats


def ne_to_latlon(lat0, lon0, n, e):
    lat = lat0 + math.degrees(n / R_EARTH)
    lon = lon0 + math.degrees(e / (R_EARTH * math.cos(math.radians(lat0))))
    return lat, lon


def latlon_to_ne(lat0, lon0, lat, lon):
    n = math.radians(lat - lat0) * R_EARTH
    e = math.radians(lon - lon0) * R_EARTH * math.cos(math.radians(lat0))
    return n, e


def mission_items(home_lat, home_lon, wps_ne, alt, speed):
    """ArduPilot mission: home, takeoff, speed, the passes, back above home, hover there.
    Each item: (frame, command, p1, p2, p3, p4, lat, lon, alt).

    The speed is sent twice. ArduPilot runs a DO command while the NAV command before it is
    flying, and the first waypoint after a takeoff re-initialises the waypoint controller to
    its default speed (WPNAV_SPEED), so a speed set only during the takeoff is lost (seen
    1 Dec 2026: flown much faster than --speed). The second one, after the first waypoint,
    runs once the waypoint controller is active and holds for the rest of the mission."""
    speed_item = (MAV_FRAME_GLOBAL_RELATIVE_ALT, CMD_DO_CHANGE_SPEED, 1, speed, -1, 0, 0, 0, 0)
    items = [(MAV_FRAME_GLOBAL, CMD_NAV_WAYPOINT, 0, 0, 0, 0, home_lat, home_lon, 0.0),
             (MAV_FRAME_GLOBAL_RELATIVE_ALT, CMD_NAV_TAKEOFF, 0, 0, 0, 0, home_lat, home_lon, alt),
             speed_item]
    for i, (n, e) in enumerate(wps_ne):
        lat, lon = ne_to_latlon(home_lat, home_lon, n, e)
        items.append((MAV_FRAME_GLOBAL_RELATIVE_ALT, CMD_NAV_WAYPOINT, 0, 0, 0, 0, lat, lon, alt))
        if i == 0:
            items.append(speed_item)
    items.append((MAV_FRAME_GLOBAL_RELATIVE_ALT, CMD_NAV_WAYPOINT, 0, 0, 0, 0, home_lat, home_lon, alt))
    items.append((MAV_FRAME_GLOBAL_RELATIVE_ALT, CMD_NAV_LOITER_UNLIM, 0, 0, 0, 0, home_lat, home_lon, alt))
    return items


def write_wpl(path, items):
    """Mission Planner / QGroundControl 'QGC WPL 110' text file."""
    with open(path, "w") as f:
        f.write("QGC WPL 110\n")
        for i, (frame, cmd, p1, p2, p3, p4, lat, lon, alt) in enumerate(items):
            f.write("%d\t%d\t%d\t%d\t%.6f\t%.6f\t%.6f\t%.6f\t%.8f\t%.8f\t%.3f\t1\n"
                    % (i, 1 if i == 0 else 0, frame, cmd, p1, p2, p3, p4, lat, lon, alt))


def draw_preview(path, corner_ne, heading_deg, length, width, wps_ne, foot_cross, stats):
    import cv2
    pts = np.array(wps_ne + [(0.0, 0.0)])
    h = math.radians(heading_deg)
    u = np.array([math.cos(h), math.sin(h)])
    v = np.array([-math.sin(h), math.cos(h)])
    c = np.array(corner_ne)
    field = np.array([c, c + u * length, c + u * length + v * width, c + v * width])
    allp = np.vstack([pts, field])
    pad = foot_cross
    n0, e0 = allp.min(0) - pad
    n1, e1 = allp.max(0) + pad
    sc = 900.0 / max(n1 - n0, e1 - e0)
    img = np.full((int((n1 - n0) * sc) + 60, int((e1 - e0) * sc) + 20, 3), 255, np.uint8)
    to = lambda p: (int((p[1] - e0) * sc) + 10, int((n1 - p[0]) * sc) + 10)
    for i in range(0, len(wps_ne), 2):          # camera footprint along each pass
        a, b = np.array(wps_ne[i]), np.array(wps_ne[i + 1])
        strip = np.array([a - v * foot_cross / 2, b - v * foot_cross / 2,
                          b + v * foot_cross / 2, a + v * foot_cross / 2])
        overlay = img.copy()
        cv2.fillPoly(overlay, [np.array([to(p) for p in strip], np.int32)], (255, 220, 180))
        img = cv2.addWeighted(overlay, 0.35, img, 0.65, 0)
    cv2.polylines(img, [np.array([to(p) for p in field], np.int32)], True, (40, 140, 40), 2)
    route = [(0.0, 0.0)] + list(wps_ne) + [(0.0, 0.0)]
    for i in range(len(route) - 1):
        cv2.arrowedLine(img, to(route[i]), to(route[i + 1]), (200, 60, 0), 1, tipLength=0.03)
    cv2.drawMarker(img, to((0.0, 0.0)), (0, 0, 220), cv2.MARKER_TRIANGLE_UP, 16, 2)
    cv2.putText(img, "takeoff / home (hover here at the end)", (to((0.0, 0.0))[0] + 10, to((0.0, 0.0))[1]),
                0, 0.45, (0, 0, 220), 1)
    cv2.putText(img, "field corner", to(c), 0, 0.45, (40, 140, 40), 1)
    bar = int(5 * sc)
    y = img.shape[0] - 20
    cv2.line(img, (10, y), (10 + bar, y), (0, 0, 0), 3)
    cv2.putText(img, "5 m", (10, y - 6), 0, 0.45, (0, 0, 0), 1)
    cv2.arrowedLine(img, (img.shape[1] - 25, 50), (img.shape[1] - 25, 15), (0, 0, 0), 2, tipLength=0.35)
    cv2.putText(img, "N", (img.shape[1] - 31, 66), 0, 0.5, (0, 0, 0), 1)
    txt = "%d passes, %.1f m apart, %.0f%% side overlap, %.0f m, ~%d min" % (
        stats["passes"], stats["spacing_m"], 100 * stats["sidelap"], stats["path_m"],
        math.ceil(stats["est_time_s"] / 60.0))
    cv2.putText(img, txt, (10 + bar + 20, y), 0, 0.45, (0, 0, 0), 1)
    cv2.imwrite(path, img)


# =============================================================================== flight controller
def get_home(conn, timeout=5.0):
    """(lat, lon) of the flight controller's home, or its current position as a fallback."""
    conn.mav.command_long_send(conn.target_system, conn.target_component, CMD_REQUEST_MESSAGE,
                               0, MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0)
    msg = conn.recv_match(type="HOME_POSITION", blocking=True, timeout=timeout)
    if msg is not None and (msg.latitude or msg.longitude):
        return msg.latitude / 1e7, msg.longitude / 1e7, "home"
    gps = conn.recv_match(type="GPS_RAW_INT", blocking=True, timeout=timeout)
    if gps is None or gps.fix_type < 3:
        raise RuntimeError("no home position and no 3D GPS fix - wait for GPS lock and try again")
    pos = conn.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=timeout)
    if pos is None:
        raise RuntimeError("no GLOBAL_POSITION_INT from the flight controller")
    return pos.lat / 1e7, pos.lon / 1e7, "current position"


def upload(conn, items, timeout=5.0, log=print):
    """MAVLink mission upload (MISSION_COUNT -> item requests -> MISSION_ACK), then read
    the count back to confirm. Raises RuntimeError on failure."""
    ts, tc = conn.target_system, conn.target_component
    conn.mav.mission_count_send(ts, tc, len(items), 0)
    sent = set()
    while True:
        msg = conn.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"],
                              blocking=True, timeout=timeout)
        if msg is None:
            raise RuntimeError("flight controller stopped responding during upload "
                               "(%d of %d items sent)" % (len(sent), len(items)))
        if msg.get_type() == "MISSION_ACK":
            if msg.type != MAV_MISSION_ACCEPTED:
                raise RuntimeError("mission rejected (MAV_MISSION_RESULT %d)" % msg.type)
            if len(sent) < len(items):
                raise RuntimeError("accepted after only %d of %d items" % (len(sent), len(items)))
            break
        seq = msg.seq
        if seq >= len(items):
            raise RuntimeError("flight controller asked for item %d of %d" % (seq, len(items)))
        frame, cmd, p1, p2, p3, p4, lat, lon, alt = items[seq]
        if frame == MAV_FRAME_GLOBAL_RELATIVE_ALT:
            frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        conn.mav.mission_item_int_send(ts, tc, seq, frame, cmd, 1 if seq == 0 else 0, 1,
                                       p1, p2, p3, p4, int(round(lat * 1e7)), int(round(lon * 1e7)),
                                       alt, 0)
        sent.add(seq)
    conn.mav.mission_request_list_send(ts, tc, 0)
    cnt = conn.recv_match(type="MISSION_COUNT", blocking=True, timeout=timeout)
    if cnt is None or cnt.count != len(items):
        raise RuntimeError("read-back count %s does not match %d" % (getattr(cnt, "count", None), len(items)))
    log("Uploaded and verified %d mission items." % len(items))


# =============================================================================== main
def parse_args(argv=None):
    p = argparse.ArgumentParser(description="Plan / upload the phase 1 survey flight")
    g = p.add_argument_group("field (relative to the takeoff point)")
    g.add_argument("--heading", type=float, required=True, help="field long side, degrees from north")
    g.add_argument("--corner", default="0,0", help="N,E metres from takeoff to the start corner")
    g.add_argument("--length", type=float, required=True, help="field length along --heading, m")
    g.add_argument("--width", type=float, required=True, help="field width to the right, m")
    g = p.add_argument_group("flight")
    g.add_argument("--alt", type=float, default=10.0, help="survey height above takeoff, m")
    g.add_argument("--speed", type=float, default=2.0, help="ground speed, m/s")
    g.add_argument("--sidelap", type=float, default=0.6, help="side overlap between passes (0-0.9)")
    g.add_argument("--overrun", type=float, default=3.0, help="fly this far past each field end, m")
    g.add_argument("--fps", type=float, default=5.0, help="camera frames per second (for the overlap estimate)")
    g = p.add_argument_group("camera")
    g.add_argument("--calib", default=os.path.normpath(os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..", "..", "ugv_pose_estimation", "uav", "xu4",
        "camera_calib.json")), help="camera_calib.json (for the field of view)")
    g.add_argument("--hfov", type=float, default=60.0, help="horizontal FOV if not calibrated, deg")
    g.add_argument("--aspect", type=float, default=0.75, help="image height / width if not calibrated")
    g.add_argument("--cam-rot", type=float, default=0.0,
                   help="as ugv_localizer.py: 0 = image top toward the nose, 90 = toward the right arm")
    g = p.add_argument_group("output / upload")
    g.add_argument("--out", default="survey", help="output name: <out>.waypoints, <out>.png, <out>.json")
    g.add_argument("--home", default=None, help="LAT,LON of the takeoff point (planning without the FC)")
    g.add_argument("--fc", default=None, help="flight controller port: read home and UPLOAD the mission")
    g.add_argument("--fc-baud", type=int, default=115200)
    g.add_argument("--yes", action="store_true", help="upload without asking for confirmation")
    return p.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    if not (0.0 <= args.sidelap < 0.95):
        sys.exit("--sidelap must be between 0 and 0.9")
    if args.alt < 3 or args.alt > 60:
        sys.exit("--alt %.1f m looks wrong (expected 3-60 m)" % args.alt)
    hfov, vfov = camera_fov(args)
    side = abs(((args.cam_rot % 180.0) - 90.0)) < 45.0     # camera turned sideways
    cross, along = (vfov, hfov) if side else (hfov, vfov)
    corner = parse_pair(args.corner)
    wps, stats = plan_survey(corner, args.heading, args.length, args.width, args.alt, cross, along,
                             args.sidelap, args.overrun, args.speed, args.fps,
                             cross_px=480 if side else 640)
    print("Survey plan: %d passes %.2f m apart (max %.2f), footprint %.1f x %.1f m, side overlap %.0f%%"
          % (stats["passes"], stats["spacing_m"], stats["max_spacing_m"], stats["footprint_cross_m"],
             stats["footprint_along_m"], 100 * stats["sidelap"]))
    print("             %.0f m of flying at %.1f m/s, about %d min (plus the hover at the end); "
          "~%.1f cm per pixel; %.0f%% overlap between frames"
          % (stats["path_m"], args.speed, math.ceil(stats["est_time_s"] / 60.0), stats["ground_res_cm"],
             100 * stats["frame_overlap"]))
    if stats["frame_overlap"] < 0.7:
        print("WARNING: low overlap between frames - fly slower (--speed)", file=sys.stderr)

    conn = None
    if args.fc:
        try:
            from pymavlink import mavutil
        except ImportError:
            sys.exit("pymavlink is not installed (pip3 install pymavlink)")
        print("Connecting to %s ..." % args.fc)
        conn = mavutil.mavlink_connection(args.fc, baud=args.fc_baud)
        if conn.wait_heartbeat(timeout=10) is None:
            sys.exit("No heartbeat from the flight controller in 10 s")
        try:
            lat0, lon0, src = get_home(conn)
        except RuntimeError as e:
            sys.exit(str(e))
        print("Takeoff point from the flight controller's %s: %.7f, %.7f" % (src, lat0, lon0))
    elif args.home:
        lat0, lon0 = parse_pair(args.home)
    else:
        sys.exit("Need --home LAT,LON (plan only) or --fc PORT (plan and upload)")

    items = mission_items(lat0, lon0, wps, args.alt, args.speed)
    write_wpl(args.out + ".waypoints", items)
    draw_preview(args.out + ".png", corner, args.heading, args.length, args.width, wps,
                 stats["footprint_cross_m"], stats)
    with open(args.out + ".json", "w") as f:
        json.dump(dict(created=time.strftime("%Y-%m-%d %H:%M:%S"), home=[lat0, lon0],
                       field=dict(heading_deg=args.heading, corner_ne=corner, length_m=args.length,
                                  width_m=args.width),
                       flight=dict(alt_m=args.alt, speed_ms=args.speed, sidelap=args.sidelap),
                       stats=stats, waypoints_ne=[[round(n, 2), round(e, 2)] for n, e in wps]), f, indent=1)
    print("Wrote %s.waypoints (open in Mission Planner to check), %s.png, %s.json"
          % (args.out, args.out, args.out))

    if conn is not None:
        if not args.yes:
            ans = input("Upload %d items to the flight controller? Check %s.png first. [y/N] "
                        % (len(items), args.out))
            if ans.strip().lower() not in ("y", "yes"):
                print("Not uploaded.")
                return
        try:
            upload(conn, items)
        except RuntimeError as e:
            sys.exit("Upload FAILED: %s" % e)
        print("Speed: %.1f m/s, set in the mission after takeoff and again at the first waypoint. If it\n"
              "still flies faster, set WPNAV_SPEED to %d (cm/s) in Mission Planner." % (args.speed, round(args.speed * 100)))
        print("Done. This script does not arm or change mode: take off in LOITER, then switch to\n"
              "AUTO on the transmitter. The drone flies the passes, returns above the takeoff\n"
              "point and hovers (LOITER_UNLIM) until you change mode.")


if __name__ == "__main__":
    main()
