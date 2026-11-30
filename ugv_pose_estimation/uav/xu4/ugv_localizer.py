#!/usr/bin/env python3
"""
ugv_localizer.py - find the UGV in the drone camera and publish its pose live.

Runs on the Odroid XU4. Combines:
  - car_detector.py (must be in the same folder) to find the white plate
  - MAVLink from the flight controller (ATTITUDE, LOCAL_POSITION_NED,
    DISTANCE_SENSOR) for the drone's pose at the moment each frame was taken
  - the camera calibration (camera_calib.json from calibrate_camera.py)

For every frame it casts a ray through the plate's centre, rotates it by the
camera mount and the drone's attitude, and intersects it with the ground.
The result is the UGV position in the TAKEOFF frame (NED by default:
x = north, y = east, z = down, metres from where the drone was armed),
plus the UGV relative to the drone body (FRD: forward, right, down).

Outputs (any combination):
  terminal a live dashboard redrawn in place (--json for one JSON line per
           frame instead, --quiet for nothing; JSON is used automatically
           when the output is piped to a file or another program)
  --udp    the same JSON to host:port (laptop, UGV computer on Wi-Fi)
  --serial a 24-byte binary packet to an ESP32 on USB, for ESP-NOW to the UGV
  --stream annotated video at http://<xu4-ip>:PORT/

Logging and recording (on by default, one folder per run):
  ~/recordings/YYYYmmdd_HHMMSS/
    annotated_000.avi ...  what the drone saw, with detections drawn (60 s segments)
    raw_000.avi ...        clean camera video (skip with --no-raw)
    detections.jsonl       one JSON line per frame (same as --json output)
    sent_packets.csv       every packet written to the ESP32, field by field + hex
    events.log             start/stop, serial disconnects/reconnects, warnings
    run_info.json          the command-line settings for the run
  --no-record turns off the videos (logs are still written); --no-log turns off both.

Binary packet (little-endian, 24 bytes), sent only when the UGV is found:
  0  2  magic   0xAA 0x55
  2  2  uint16  seq
  4  2  uint16  age_ms   time since the camera captured the frame
  6  4  float32 x        metres, takeoff frame (north, or east with --enu)
  10 4  float32 y        metres, takeoff frame (east, or north with --enu)
  14 4  float32 yaw      rad, plate long axis, 180-deg ambiguous
  18 4  float32 sigma    1-sigma horizontal position uncertainty, metres
  22 1  uint8   flags    bit0 world frame valid, bit1 yaw valid, bit2 ENU
  23 1  uint8   check    XOR of bytes 2..22
The UGV computes capture time = arrival time - age_ms - link latency.

Typical use:
  python3 ugv_localizer.py --plate-length 0.30 --plate-width 0.136 --stream 8080
  python3 ugv_localizer.py ... --serial /dev/ttyUSB0 --udp 192.168.1.20:5005 --quiet
Indoor test with no flight controller (camera on a stand, pointing down):
  python3 ugv_localizer.py ... --no-fc --fixed-height 1.5 --serial /dev/ttyUSB0
Bench test without GPS (props off!):
  python3 ugv_localizer.py ... --height-source fixed --fixed-height 1.0
"""

import argparse
import collections
import glob
import json
import math
import os
import socket
import struct
import sys
import threading
import time

import cv2
import numpy as np
try:
    from pymavlink import mavutil
except ImportError:      # only needed to talk to the flight controller; the geometry
    mavutil = None       # below is also used offline (tests, map building)

import car_detector as cd

# camera axes (OpenCV: x right, y down, z out of the lens) expressed in the drone
# body frame (FRD) for a camera pointing straight down with the TOP of the image
# toward the drone's nose. Columns: x_cam -> body right, y_cam -> body back, z_cam -> down.
R_BODY_CAM0 = np.array([[0.0, -1.0, 0.0],
                        [1.0,  0.0, 0.0],
                        [0.0,  0.0, 1.0]])


# ----------------------------------------------------------------------------- maths
def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], float)


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


def r_ned_body(roll, pitch, yaw):
    """Body (FRD) -> NED rotation, ArduPilot Euler convention (Z-Y-X)."""
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def wrap_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def fold_half_pi(a):
    """Fold an axis direction (180-deg ambiguous) into [-pi/2, pi/2)."""
    return (a + math.pi / 2) % math.pi - math.pi / 2


def pixel_rays(pts_px, K, D):
    """Pixels (N,2) -> normalised camera rays (N,3) with z = 1, distortion removed."""
    pts = np.asarray(pts_px, np.float32).reshape(-1, 1, 2)
    n = cv2.undistortPoints(pts, K, D).reshape(-1, 2)
    return np.hstack([n, np.ones((len(n), 1))])


def intersect_plane(p_cam, ray_ned, plane_d):
    """Point where a ray from p_cam hits the horizontal plane z_down = plane_d."""
    if ray_ned[2] < 0.05:              # ray at or above the horizon: no ground hit
        return None
    t = (plane_d - p_cam[2]) / ray_ned[2]
    if t <= 0:
        return None
    return p_cam + t * ray_ned


# ----------------------------------------------------------------------------- MAVLink
class FixedPose:
    """Stands in for the flight controller when there is none (--no-fc): the
    camera is assumed to be on a fixed stand, pointing straight down, at
    --fixed-height metres, with the top of the image facing --fixed-yaw degrees.
    The point on the floor directly below the camera is the origin, so the
    output is a proper fixed frame for indoor tests."""

    def __init__(self, height, yaw_deg):
        self.fd = dict(att=[0.0, 0.0, math.radians(yaw_deg)],
                       pos=np.array([0.0, 0.0, -height]), rng=None, origin=np.zeros(3))

    def sample(self, t):
        return self.fd


class FlightData:
    """Reads MAVLink in a background thread and keeps a short pose history,
    timestamped in this computer's clock, so the pose can be looked up at the
    exact moment a camera frame was captured."""

    def __init__(self, port, baud, origin_mode, rates):
        print("Connecting to flight controller on %s ..." % port, file=sys.stderr)
        self.m = mavutil.mavlink_connection(port, baud=baud)
        hb = self.m.wait_heartbeat(timeout=10)
        if hb is None:
            sys.exit("No heartbeat from the flight controller in 10 s.")
        print("Heartbeat from system %d" % self.m.target_system, file=sys.stderr)
        for msg_id, hz in rates:
            self.m.mav.command_long_send(
                self.m.target_system, self.m.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, int(1e6 / hz), 0, 0, 0, 0, 0)

        self.origin_mode = origin_mode
        self.lock = threading.Lock()
        self.att = collections.deque(maxlen=300)   # (t, roll, pitch, yaw)
        self.pos = collections.deque(maxlen=150)   # (t, n, e, d)
        self.rng = collections.deque(maxlen=150)   # (t, metres)
        self.origin = np.zeros(3) if origin_mode == "ekf" else None
        self.armed = False
        self._off = None                           # local time - FC boot time
        self._offs = collections.deque()
        self._off_recalc = 0.0
        threading.Thread(target=self._run, daemon=True).start()

    def _local_time(self, boot_ms, t_recv):
        """Map FC boot time to local time. The smallest observed offset is the
        message that arrived with the least delay, so it is the best estimate."""
        off = t_recv - boot_ms / 1000.0
        self._offs.append((t_recv, off))
        while self._offs and t_recv - self._offs[0][0] > 10.0:
            self._offs.popleft()
        if self._off is None or t_recv - self._off_recalc > 1.0:
            self._off = min(o for _, o in self._offs)
            self._off_recalc = t_recv
        else:
            self._off = min(self._off, off)
        return boot_ms / 1000.0 + self._off

    def _run(self):
        types = ["ATTITUDE", "LOCAL_POSITION_NED", "DISTANCE_SENSOR", "HEARTBEAT"]
        while True:
            msg = self.m.recv_match(type=types, blocking=True, timeout=1)
            if msg is None:
                continue
            t_recv = time.monotonic()
            typ = msg.get_type()
            if typ == "HEARTBEAT":
                if msg.get_srcSystem() != self.m.target_system or msg.get_srcComponent() != 1:
                    continue
                armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                with self.lock:
                    if armed and not self.armed and self.origin_mode == "arm" and self.pos:
                        self.origin = np.array(self.pos[-1][1:])
                        print("Armed: takeoff origin set", file=sys.stderr)
                    self.armed = armed
                continue
            t = self._local_time(msg.time_boot_ms, t_recv)
            with self.lock:
                if typ == "ATTITUDE":
                    self.att.append((t, msg.roll, msg.pitch, msg.yaw))
                elif typ == "LOCAL_POSITION_NED":
                    self.pos.append((t, msg.x, msg.y, msg.z))
                    if self.origin is None:
                        self.origin = np.array([msg.x, msg.y, msg.z])
                        print("Takeoff origin set at first position", file=sys.stderr)
                elif typ == "DISTANCE_SENSOR":
                    # only a downward rangefinder (orientation 25 = PITCH_270)
                    d = msg.current_distance
                    if msg.orientation == 25 and msg.min_distance < d < msg.max_distance:
                        self.rng.append((t, d / 100.0))

    @staticmethod
    def _interp(hist, t, wrap=()):
        if not hist:
            return None, None
        if t <= hist[0][0]:
            return list(hist[0][1:]), abs(t - hist[0][0])
        if t >= hist[-1][0]:
            return list(hist[-1][1:]), t - hist[-1][0]
        lo, hi = 0, len(hist) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if hist[mid][0] <= t:
                lo = mid
            else:
                hi = mid
        a, b = hist[lo], hist[hi]
        f = (t - a[0]) / (b[0] - a[0])
        out = []
        for i, (va, vb) in enumerate(zip(a[1:], b[1:])):
            out.append(va + f * (wrap_pi(vb - va) if i in wrap else vb - va))
        return out, 0.0

    def sample(self, t):
        """Drone state at local time t, or None if attitude is missing or stale."""
        with self.lock:
            att, pos, rng = list(self.att), list(self.pos), list(self.rng)
            origin = None if self.origin is None else self.origin.copy()
        a, a_gap = self._interp(att, t, wrap=(2,))
        if a is None or a_gap > 0.5:
            return None
        p, p_gap = self._interp(pos, t)
        if p is not None and p_gap > 1.0:
            p = None
        r = None
        if rng and abs(rng[-1][0] - t) < 0.3:
            r, _ = self._interp(rng, t)
            r = r[0]
        return dict(att=a, pos=None if p is None else np.array(p), rng=r, origin=origin)


# ----------------------------------------------------------------------------- geometry
def locate(det, fd, K, D, r_body_cam, lever, cfg):
    """Detection + drone state -> UGV pose. Returns (result dict, None) or (None, error)."""
    roll, pitch, yaw = fd["att"]
    R_nb = r_ned_body(roll, pitch, yaw)
    R_nc = R_nb @ r_body_cam

    world = fd["pos"] is not None and fd["origin"] is not None
    p_drone = (fd["pos"] - fd["origin"]) if world else np.zeros(3)
    p_cam = p_drone + R_nb @ lever

    # rays: plate centre, two points along its long axis, its 4 corners
    u, v = det["x"], det["y"]
    a = math.radians(det["angle"])
    hx, hy = math.cos(a) * det["w"] / 2, math.sin(a) * det["w"] / 2
    corners = cv2.boxPoints(det["rect"])
    rays_c = pixel_rays(np.vstack([[u, v], [u - hx, v - hy], [u + hx, v + hy], corners]), K, D)
    rays_n = (R_nc @ rays_c.T).T

    # candidate camera heights above the ground
    h = {}
    if fd["rng"] is not None:
        h["rangefinder"] = fd["rng"] * math.cos(roll) * math.cos(pitch)
    if world:
        h["local"] = -p_cam[2]
    if cfg.plate_length and cfg.plate_width:
        c = rays_c[3:, :2]
        # the detector's mask makes small plates look slightly bigger; remove that
        pad = cfg.plate_pad_px / K[0, 0]
        sides = [max(1e-6, np.linalg.norm(c[i] - c[(i + 1) % 4]) - pad) for i in range(2)]
        depth = (cfg.plate_length + cfg.plate_width) / (max(sides) + min(sides))
        h["plate"] = (R_nc @ (rays_c[0] * depth))[2] + cfg.plate_height
    if cfg.fixed_height is not None:
        h["fixed"] = cfg.fixed_height

    order = (["rangefinder", "local", "plate", "fixed"]
             if cfg.height_source == "auto" else [cfg.height_source])
    src_h = next((k for k in order if k in h and h[k] > 0.2), None)
    if src_h is None:
        return None, "no height source"

    h_cam = h[src_h]
    ground_d = p_cam[2] + h_cam
    plane_d = ground_d - cfg.plate_height
    pts = [intersect_plane(p_cam, r, plane_d) for r in rays_n[:3]]
    if any(q is None for q in pts):
        return None, "ray misses the ground"
    centre, end_a, end_b = pts
    ugv = np.array([centre[0], centre[1], ground_d])
    yaw_ugv = fold_half_pi(math.atan2(end_b[1] - end_a[1], end_b[0] - end_a[0]))
    rel = R_nb.T @ (ugv - p_drone)                       # UGV in drone body FRD

    # 1-sigma horizontal error
    r_h = math.hypot(*(centre[:2] - p_cam[:2]))
    rel_h_err = {"rangefinder": 0.03, "local": 1.0 / max(h_cam, 1.0),
                 "plate": 0.05, "fixed": 0.1}[src_h]
    att_sig = math.radians(cfg.att_sigma_deg)
    var = ((h_cam * att_sig) ** 2 + (h_cam * cfg.pix_sigma / K[0, 0]) ** 2 +
           (r_h * rel_h_err) ** 2 + (cfg.pos_sigma ** 2 if world else 0.0))
    sigma = math.sqrt(var)

    x, y, z, yaw_out = ugv[0], ugv[1], ugv[2], yaw_ugv
    if cfg.enu:
        x, y, z = ugv[1], ugv[0], -ugv[2]
        yaw_out = fold_half_pi(math.pi / 2 - yaw_ugv)

    return dict(world=world, x=x, y=y, z=z, yaw=yaw_out, sigma=sigma, rel=rel,
                h=h_cam, h_src=src_h, h_all=h, p_drone=p_drone,
                att=(roll, pitch, yaw), px=(u, v)), None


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


# ----------------------------------------------------------------------------- setup
def find_fc_port():
    c = sorted(glob.glob("/dev/serial/by-id/*ArduPilot*")) + sorted(glob.glob("/dev/ttyACM*"))
    if not c:
        sys.exit("No flight controller port found; pass --fc /dev/ttyACM0")
    return c[0]


def load_camera(args, W, H):
    if args.calib:
        try:
            with open(args.calib) as f:
                c = json.load(f)
            K = np.array(c["K"], float)
            D = np.array(c["D"], float).ravel()
            if (c["width"], c["height"]) != (W, H):
                K[0] *= W / float(c["width"])
                K[1] *= H / float(c["height"])
                print("Calibration scaled from %dx%d to %dx%d" % (c["width"], c["height"], W, H),
                      file=sys.stderr)
            return K, D
        except FileNotFoundError:
            if args.hfov is None:
                sys.exit("Calibration file %s not found. Run calibrate_camera.py, "
                         "or pass --hfov for a rough test." % args.calib)
    print("WARNING: no calibration, using --hfov %.1f and no distortion correction. "
          "Positions near the image edge will be off." % args.hfov, file=sys.stderr)
    fx = (W / 2.0) / math.tan(math.radians(args.hfov) / 2)
    return np.array([[fx, 0, W / 2.0], [0, fx, H / 2.0], [0, 0, 1]]), np.zeros(5)


def open_serial(port, baud):
    import serial
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, baud, 0
    s.dtr = s.rts = False            # don't reset the ESP32 when opening
    s.open()
    return s


def parse_args():
    p = argparse.ArgumentParser(description="Locate the UGV from the drone and publish its pose.")
    g = p.add_argument_group("camera")
    g.add_argument("--source", default="0", help="camera index, video file or GStreamer pipeline")
    g.add_argument("--cam-width", type=int, default=640)
    g.add_argument("--cam-height", type=int, default=480)
    g.add_argument("--calib", default="camera_calib.json", help="from calibrate_camera.py")
    g.add_argument("--hfov", type=float, default=None,
                   help="horizontal field of view in degrees, only if not calibrated")
    g.add_argument("--cam-latency", type=float, default=0.06,
                   help="seconds from exposure to frame arriving in OpenCV")
    g.add_argument("--cam-rot", type=float, default=0.0,
                   help="camera rotation about its axis, degrees: 0 = image top toward nose, "
                        "90 = toward right arm, 180 = toward tail")
    g.add_argument("--cam-roll", type=float, default=0.0, help="mount tilt about the body x axis, deg")
    g.add_argument("--cam-pitch", type=float, default=0.0, help="mount tilt about the body y axis, deg")
    g.add_argument("--cam-offset", default="0,0,0",
                   help="camera position from the FC, metres forward,right,down")
    g = p.add_argument_group("UGV plate")
    g.add_argument("--plate-length", type=float, default=None, help="plate long side, metres")
    g.add_argument("--plate-width", type=float, default=None, help="plate short side, metres")
    g.add_argument("--plate-height", type=float, default=0.0,
                   help="height of the plate above the ground, metres")
    g.add_argument("--plate-pad-px", type=float, default=1.0,
                   help="pixels the detector adds to each plate side (tune: make h_all.plate "
                        "match the rangefinder)")
    g = p.add_argument_group("flight controller")
    g.add_argument("--fc", default=None, help="FC port (default: auto-detect)")
    g.add_argument("--no-fc", action="store_true",
                   help="no flight controller: camera fixed, pointing straight down at "
                        "--fixed-height (indoor tests)")
    g.add_argument("--fixed-yaw", type=float, default=0.0,
                   help="with --no-fc: direction the top of the image faces, degrees "
                        "(0 = the output x axis)")
    g.add_argument("--fc-baud", type=int, default=115200)
    g.add_argument("--origin", choices=["arm", "start", "ekf"], default="arm",
                   help="takeoff origin: pose when armed, first pose seen, or the EKF origin")
    g.add_argument("--height-source", default="auto",
                   choices=["auto", "rangefinder", "local", "plate", "fixed"],
                   help="auto = rangefinder, then FC position, then plate size")
    g.add_argument("--fixed-height", type=float, default=None,
                   help="camera height above ground in metres, for bench tests")
    g = p.add_argument_group("uncertainty model")
    g.add_argument("--att-sigma-deg", type=float, default=1.5)
    g.add_argument("--pos-sigma", type=float, default=1.0, help="drone position error, metres")
    g.add_argument("--pix-sigma", type=float, default=2.0, help="detection error, pixels")
    g = p.add_argument_group("output")
    g.add_argument("--enu", action="store_true", help="publish ENU (ROS convention) instead of NED")
    g.add_argument("--udp", default=None, help="host:port for JSON output")
    g.add_argument("--serial", default=None, help="ESP32 port for binary packets, e.g. /dev/ttyUSB0")
    g.add_argument("--serial-baud", type=int, default=921600)
    g = p.add_argument_group("logging / recording")
    g.add_argument("--record-dir", default="~/recordings", help="parent folder for run folders")
    g.add_argument("--no-record", action="store_true", help="don't record video (still log)")
    g.add_argument("--no-raw", action="store_true", help="record only the annotated video")
    g.add_argument("--no-log", action="store_true", help="no logs and no video at all")
    g.add_argument("--record-fps", type=float, default=0, help="video fps (0 = measure)")
    g.add_argument("--record-segment", type=float, default=60, help="new video file every N s")
    g.add_argument("--record-min-free-mb", type=float, default=500,
                   help="stop recording video when free disk space drops below this")
    g.add_argument("--stream", type=int, default=0, help="serve annotated video on this port")
    g.add_argument("--quiet", action="store_true", help="print nothing per frame")
    g.add_argument("--json", action="store_true",
                   help="print one JSON line per frame instead of the live dashboard")
    g.add_argument("--display-rate", type=float, default=5.0,
                   help="dashboard refreshes per second")
    return p.parse_args()


# ----------------------------------------------------------------------------- run log
class RunLog:
    """Text logs for one run: per-frame JSON, every sent packet, and events."""

    def __init__(self, run_dir, args):
        self.dir = run_dir
        os.makedirs(run_dir, exist_ok=True)
        self.sent = open(os.path.join(run_dir, "sent_packets.csv"), "w", buffering=1)
        self.sent.write("wall_time,mono_time,seq,age_ms,x,y,yaw_rad,sigma,flags,"
                        "world_valid,enu,written,packet_hex\n")
        self.events = open(os.path.join(run_dir, "events.log"), "w", buffering=1)
        self.frames = None                      # detections.jsonl, if no Recorder writes it
        with open(os.path.join(run_dir, "run_info.json"), "w") as f:
            json.dump({"started": time.strftime("%Y-%m-%d %H:%M:%S"),
                       "argv": sys.argv, "args": vars(args)}, f, indent=2, default=str)
        self.event("run started")

    def own_frames_log(self):
        self.frames = open(os.path.join(self.dir, "detections.jsonl"), "w", buffering=1)

    def frame(self, line):
        if self.frames:
            self.frames.write(line + "\n")

    def packet(self, seq, age_ms, x, y, yaw, sigma, flags, raw, written):
        self.sent.write("%.3f,%.3f,%d,%d,%.4f,%.4f,%.5f,%.4f,%d,%d,%d,%d,%s\n" % (
            time.time(), time.monotonic(), seq, age_ms, x, y, yaw, sigma, flags,
            flags & 1, (flags >> 2) & 1, 1 if written else 0, raw.hex()))

    def event(self, text):
        self.events.write("%s  %s\n" % (time.strftime("%Y-%m-%d %H:%M:%S"), text))

    def close(self):
        self.event("run stopped")
        for f in (self.sent, self.events, self.frames):
            if f:
                f.close()


class SerialOut:
    """Serial port to the ESP32 that survives unplug/reset: on a write error it
    closes the port and quietly reopens it once a second until it is back."""

    def __init__(self, port, baud, on_event):
        self.port, self.baud, self.on_event = port, baud, on_event
        self.s, self.next_try, self.ok = None, 0.0, False
        self._open(first=True)

    def _open(self, first=False):
        try:
            self.s = open_serial(self.port, self.baud)
            self.ok = True
            if not first:
                self.on_event("serial reconnected: %s" % self.port)
        except Exception as e:
            self.s, self.ok = None, False
            self.next_try = time.monotonic() + 1.0
            if first:
                self.on_event("serial not available yet (%s); will keep retrying" % e)

    def write(self, data):
        if self.s is None:
            if time.monotonic() < self.next_try:
                return False
            self._open()
            if self.s is None:
                return False
        try:
            self.s.write(data)
            return True
        except Exception as e:
            self.on_event("serial write failed (%s); reconnecting" % e)
            try:
                self.s.close()
            except Exception:
                pass
            self.s, self.ok = None, False
            self.next_try = time.monotonic() + 1.0
            return False

    def close(self):
        if self.s is not None:
            try:
                self.s.close()
            except Exception:
                pass


# ----------------------------------------------------------------------------- dashboard
class Dashboard:
    """Redraws one screen in place in the terminal instead of scrolling."""

    def __init__(self, args):
        self.args = args
        self.period = 1.0 / max(args.display_rate, 0.5)
        self.t_last = 0.0
        self.last_found = None          # (time, msg) of the last detection
        self.warnings = []
        self.first = True
        ax = ("east", "north") if args.enu else ("north", "east")
        self.ax = ax
        outs = []
        if args.udp:
            outs.append("UDP " + args.udp)
        if args.serial:
            outs.append("serial " + args.serial)
        if args.stream:
            outs.append("video http://<xu4-ip>:%d/" % args.stream)
        self.outputs = "  |  ".join(outs) if outs else "none (add --udp / --serial / --stream)"

    def warn(self, text):
        if text not in self.warnings:
            self.warnings.append(text)

    @staticmethod
    def _f(v, width=7, nd=2):
        return ("%*.*f" % (width, nd, v)) if v is not None else "%*s" % (width, "--")

    def update(self, msg):
        now = time.monotonic()
        if msg.get("found"):
            self.last_found = (now, msg)
        if now - self.t_last < self.period:
            return
        self.t_last = now
        f = self._f
        L = []
        L.append("UGV LOCALIZER   %s   frame %-6d  %5.1f fps   delay %3d ms   (Ctrl+C to stop)"
                 % (time.strftime("%H:%M:%S"), msg["seq"], msg["fps"], msg.get("age", 0) * 1000))
        L.append("=" * 78)

        if msg.get("found"):
            g, r = msg["ugv"], msg["rel_frd"]
            L.append("UGV          FOUND   (detection score %.2f)" % msg["score"])
            # north/east regardless of --enu, for distance and compass bearing
            n, e = (g["y"], g["x"]) if self.args.enu else (g["x"], g["y"])
            dist = math.hypot(n, e)
            brg = math.degrees(math.atan2(e, n)) % 360.0
            if msg.get("world"):
                L.append("  WORLD FRAME  (origin = drone takeoff point)")
            else:
                L.append("  WORLD FRAME  unavailable - no GPS; showing offset from the point below the drone")
            L.append("    Position %s m %-6s %s m %-6s   +/- %.2f m"
                     % (f(g["x"]), self.ax[0], f(g["y"]), self.ax[1], g["sigma"]))
            L.append("    Distance %s m   bearing %5.1f deg   (0 = north, 90 = east)"
                     % (f(dist), brg))
            L.append("    Heading  %s deg   (could be +180: front/back look alike)" % f(g["yaw"], 7, 1))
            L.append("  RELATIVE TO DRONE  (origin = flight controller)")
            L.append("    Body     %s m fwd  %s m right  %s m down"
                     % (f(r["x"]), f(r["y"]), f(r["z"])))
            d = msg.get("drone")
            if d:
                L.append("    Ground   %s m north  %s m east"
                         % (f(n - d["n"]), f(e - d["e"])))
            L.append("  In image   pixel (%d, %d)" % tuple(msg["px"]))
        else:
            reason = msg.get("error", "not in view")
            L.append("UGV          NOT FOUND   (%s)" % reason)
            if self.last_found:
                t0, m0 = self.last_found
                g = m0["ugv"]
                L.append("  Last seen  %.1f s ago at %s m %s, %s m %s"
                         % (now - t0, f(g["x"], 0), self.ax[0], f(g["y"], 0), self.ax[1]))
            else:
                L.append("  Last seen  never")
            L.extend([""] * 3)
        L.append("")

        d = msg.get("drone")
        L.append("DRONE")
        if d:
            if msg.get("world"):
                L.append("  Position   %s m north  %s m east  %s m up   (from takeoff)"
                         % (f(d["n"]), f(d["e"]), f(-d["d"])))
            else:
                L.append("  Position   unknown - no GPS position from the flight controller")
            L.append("  Attitude   roll %s   pitch %s   yaw %s deg"
                     % (f(d["roll"], 6, 1), f(d["pitch"], 6, 1), f(d["yaw"], 6, 1)))
        else:
            L.append("  no attitude from the flight controller")
            L.append("")
        L.append("")

        h_all = msg.get("h_all") or (self.last_found[1].get("h_all") if self.last_found else None)
        L.append("HEIGHT (camera above ground)")
        if msg.get("found"):
            L.append("  Using      %s m  from %s" % (f(msg["h"]), msg["h_src"]))
        else:
            L.append("  Using      --")
        if h_all:
            L.append("  Sources    " + "   ".join("%s %.2f m" % (k, v) for k, v in h_all.items()))
        else:
            L.append("  Sources    --")
        L.append("")
        L.append("OUTPUT       " + self.outputs)
        if msg.get("serial") is not None:
            L.append("SERIAL       " + ("connected" if msg["serial"] else
                                        "DISCONNECTED - retrying every second")
                     + "   packets sent %d" % msg.get("sent_total", 0))
        if getattr(self, "rec_dir", None):
            L.append("LOGGING      " + self.rec_dir + (self.rec_note or ""))
        L.append("FRAME        takeoff %s, metres" % ("ENU (x east, y north)" if self.args.enu
                                                    else "NED (x north, y east)"))
        if self.warnings:
            L.append("")
            L.append("WARNINGS")
            for w in self.warnings[-4:]:
                L.append("  ! " + w)

        out = ("\033[2J" if self.first else "") + "\033[H" + \
            "\n".join(line + "\033[K" for line in L) + "\n\033[J"
        self.first = False
        sys.stdout.write(out)
        sys.stdout.flush()


# ----------------------------------------------------------------------------- main
def main():
    args = parse_args()
    if args.no_fc and args.fixed_height is None:
        sys.exit("--no-fc needs --fixed-height (camera height above the floor, metres)")
    if args.height_source == "fixed" and args.fixed_height is None:
        sys.exit("--height-source fixed needs --fixed-height")
    plate_ok = args.plate_length and args.plate_width
    if args.height_source == "plate" and not plate_ok:
        sys.exit("--height-source plate needs --plate-length and --plate-width")

    lever = np.array([float(v) for v in args.cam_offset.split(",")])
    r_body_cam = (rot_x(math.radians(args.cam_roll)) @ rot_y(math.radians(args.cam_pitch)) @
                  rot_z(math.radians(args.cam_rot)) @ R_BODY_CAM0)

    if mavutil is None and not args.no_fc:
        sys.exit("pymavlink is not installed (pip3 install pymavlink); use --no-fc for bench tests")
    M = mavutil.mavlink if mavutil is not None else None
    if args.no_fc:
        print("No flight controller: camera fixed at %.2f m, pointing down, image top at %.0f deg"
              % (args.fixed_height, args.fixed_yaw), file=sys.stderr)
        flight = FixedPose(args.fixed_height, args.fixed_yaw)
        args.pos_sigma = 0.0          # a fixed stand has no GPS position error
    else:
        flight = FlightData(args.fc or find_fc_port(), args.fc_baud, args.origin,
                            [(M.MAVLINK_MSG_ID_ATTITUDE, 50),
                             (M.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20),
                             (M.MAVLINK_MSG_ID_DISTANCE_SENSOR, 20)])

    det_cfg = argparse.Namespace(**cd.DEFAULTS)
    detector = cd.PlateDetector(det_cfg)
    src, is_image = cd.open_source(args.source, args.cam_width, args.cam_height)
    if not is_image and not src.isOpened():
        sys.exit("Could not open camera/source " + args.source)

    sock = addr = ser = streamer = None
    if args.udp:
        host, port = args.udp.rsplit(":", 1)
        sock, addr = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), (host, int(port))
    # ---- logs / video for this run
    runlog = recorder = None
    if not args.no_log and not is_image:
        if not args.no_record:
            rcfg = argparse.Namespace(record_dir=args.record_dir, record_fps=args.record_fps,
                                      record_segment=args.record_segment,
                                      record_min_free_mb=args.record_min_free_mb)
            recorder = cd.Recorder(rcfg)          # creates the run folder + detections.jsonl
            runlog = RunLog(recorder.dir, args)
        else:
            runlog = RunLog(os.path.join(os.path.expanduser(args.record_dir),
                                         time.strftime("%Y%m%d_%H%M%S")), args)
            runlog.own_frames_log()
        print("Logging to " + runlog.dir, file=sys.stderr, flush=True)

    def log_event(text):
        if runlog:
            runlog.event(text)

    if args.serial:
        ser = SerialOut(args.serial, args.serial_baud, log_event)
    if args.stream:
        streamer = cd.MjpegStreamer(args.stream, 60)

    K = D = None
    seq, fps, t_prev = 0, 0.0, time.monotonic()
    warned = set()
    dashboard = None
    if not args.quiet and not args.json and sys.stdout.isatty():
        dashboard = Dashboard(args)
        if runlog:
            dashboard.rec_dir = runlog.dir
            dashboard.rec_note = ("  (video + logs)" if recorder else "  (logs only, no video)")
    sent_total = 0

    def warn_once(key, text):
        if key not in warned:
            warned.add(key)
            log_event("WARNING: " + text)
            if dashboard:
                dashboard.warn(text)
            else:
                print("WARNING: " + text, file=sys.stderr, flush=True)

    try:
        while True:
            if is_image:
                frame = src
                time.sleep(0.05)
            else:
                ok, frame = src.read()
                if not ok:
                    break
            t_cap = time.monotonic() - args.cam_latency
            H, W = frame.shape[:2]
            if K is None:
                K, D = load_camera(args, W, H)
                apply_cam_settings(args.source)      # stream is running now

            det, mask, cands = detector.detect(frame)
            detector.track(det)                      # keeps the detector's own tracking hints
            fd = flight.sample(t_cap)

            now = time.monotonic()
            fps = 0.9 * fps + 0.1 / max(now - t_prev, 1e-6) if fps else 1.0 / max(now - t_prev, 1e-6)
            t_prev = now
            seq += 1
            msg = {"seq": seq, "t": round(time.time(), 3), "fps": round(fps, 1),
                   "frame": "takeoff_enu" if args.enu else "takeoff_ned", "found": False}

            if fd is not None:                       # drone state, even without a detection
                world_ok = fd["pos"] is not None and fd["origin"] is not None
                pd = (fd["pos"] - fd["origin"]) if world_ok else np.zeros(3)
                msg["world"] = world_ok
                msg["drone"] = {"n": round(pd[0], 2), "e": round(pd[1], 2), "d": round(pd[2], 2),
                                "roll": round(math.degrees(fd["att"][0]), 1),
                                "pitch": round(math.degrees(fd["att"][1]), 1),
                                "yaw": round(math.degrees(fd["att"][2]), 1)}
                if fd.get("rng") is not None:        # rangefinder: height above the ground
                    msg["drone"]["rng"] = round(fd["rng"], 2)
            if fd is None:
                msg["error"] = "no attitude from FC"
            elif det is not None:
                res, err = locate(det, fd, K, D, r_body_cam, lever, args)
                if res is None:
                    msg["error"] = err
                    if err == "no height source":
                        warn_once("height", "no usable height source yet (no rangefinder, no GPS "
                                            "position, no plate size). Try --fixed-height for bench tests.")
                else:
                    x, y, yaw_out, sigma, world = res["x"], res["y"], res["yaw"], res["sigma"], res["world"]
                    roll, pitch, yaw = res["att"]
                    rel, p_drone = res["rel"], res["p_drone"]
                    msg.update(found=True, world=world,
                               ugv={"x": round(x, 3), "y": round(y, 3), "z": round(res["z"], 3),
                                    "yaw": round(math.degrees(yaw_out), 1),
                                    "q": [round(math.cos(yaw_out / 2), 4), 0.0, 0.0,
                                          round(math.sin(yaw_out / 2), 4)],
                                    "sigma": round(sigma, 2)},
                               rel_frd={"x": round(rel[0], 3), "y": round(rel[1], 3),
                                        "z": round(rel[2], 3)},
                               h=round(res["h"], 2), h_src=res["h_src"],
                               h_all={k: round(val, 2) for k, val in res["h_all"].items()},
                               drone={"n": round(p_drone[0], 2), "e": round(p_drone[1], 2),
                                      "d": round(p_drone[2], 2),
                                      "roll": round(math.degrees(roll), 1),
                                      "pitch": round(math.degrees(pitch), 1),
                                      "yaw": round(math.degrees(yaw), 1)},
                               px=[int(res["px"][0]), int(res["px"][1])], score=round(det["score"], 3))
                    if fd.get("rng") is not None:
                        msg["drone"]["rng"] = round(fd["rng"], 2)
                    if not world:
                        warn_once("world", "no LOCAL_POSITION_NED (no GPS fix / EKF origin): "
                                           "positions are relative to the point below the drone.")

                    if ser is not None:
                        age_ms = int(min(65535, (time.monotonic() - t_cap) * 1000))
                        flags = (1 if world else 0) | 2 | (4 if args.enu else 0)
                        body = struct.pack("<HHffffB", seq & 0xFFFF, age_ms, x, y, yaw_out,
                                           sigma, flags)
                        chk = 0
                        for b in body:
                            chk ^= b
                        raw = b"\xAA\x55" + body + bytes([chk])
                        written = ser.write(raw)
                        if written:
                            sent_total += 1
                        if runlog:
                            runlog.packet(seq & 0xFFFF, age_ms, x, y, yaw_out, sigma, flags,
                                          raw, written)
                        msg["sent"] = {"seq": seq & 0xFFFF, "age_ms": age_ms, "ok": written}

            msg["age"] = round(time.monotonic() - t_cap, 3)
            if ser is not None:
                msg["serial"] = ser.ok
                msg["sent_total"] = sent_total
            line = json.dumps(msg)
            if runlog and not recorder:
                runlog.frame(line)
            if dashboard:
                dashboard.update(msg)
            elif not args.quiet:
                print(line, flush=True)
            if sock:
                try:
                    sock.sendto(line.encode(), addr)
                except OSError:
                    pass
            if streamer or recorder:
                vis = cd.draw(frame, det, detector, fps, cands)
                if msg["found"]:
                    g = msg["ugv"]
                    txt = "UGV x %.2f  y %.2f m  yaw %.0f  +/-%.2f m  h %.1f (%s)" % (
                        g["x"], g["y"], g["yaw"], g["sigma"], msg["h"], msg["h_src"])
                else:
                    txt = msg.get("error", "searching")
                stamp = "%s  frame %d%s" % (time.strftime("%H:%M:%S"), seq,
                                            ("  SENT %d" % (seq & 0xFFFF)) if msg.get("sent", {}).get("ok") else "")
                for t_, yy in ((txt, H - 12), (stamp, H - 32)):
                    cv2.putText(vis, t_, (8, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
                    cv2.putText(vis, t_, (8, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
                if recorder:
                    frames = {"annotated": vis}
                    if not args.no_raw:
                        frames["raw"] = frame
                    recorder.push(time.time(), frames, line)
                if streamer:
                    streamer.push(cv2.resize(vis, (480, int(round(H * 480.0 / W)))))
    except KeyboardInterrupt:
        pass
    finally:
        if not is_image:
            src.release()
        if ser is not None:
            ser.close()
        if recorder:
            recorder.close()
            if recorder.dropped:
                log_event("recorder dropped %d frames (disk too slow)" % recorder.dropped)
        if runlog:
            runlog.close()
            print("Run saved in " + runlog.dir, file=sys.stderr, flush=True)


if __name__ == "__main__":
    main()
