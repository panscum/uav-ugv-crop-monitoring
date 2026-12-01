#!/usr/bin/env python3
"""
Tests for survey_mission.py without a flight controller: the passes cover the whole
field, the spacing respects the side overlap, lat/lon conversion is exact enough,
the Mission Planner file is valid, and the MAVLink upload sequence works against a
fake flight controller.

    python3 tests/test_survey_mission.py
"""
import math
import os
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))
import survey_mission as SM        # noqa: E402

results = []


def check(name, cond, detail=""):
    print("%-44s %s  %s" % (name, "PASS" if cond else "FAIL", detail))
    results.append(cond)


def coverage(wps, foot_cross, corner, heading, length, width):
    """Fraction of field points within half a footprint of a pass (and within its length)."""
    h = math.radians(heading)
    u = np.array([math.cos(h), math.sin(h)])
    v = np.array([-math.sin(h), math.cos(h)])
    c = np.array(corner)
    covered = total = 0
    for a in np.linspace(0, length, 61):
        for b in np.linspace(0, width, 31):
            p = c + u * a + v * b
            total += 1
            for i in range(0, len(wps), 2):
                p0, p1 = np.array(wps[i]), np.array(wps[i + 1])
                d = p1 - p0
                t = np.clip((p - p0) @ d / (d @ d), 0, 1)
                if np.linalg.norm(p - (p0 + t * d)) <= foot_cross / 2:
                    covered += 1
                    break
    return covered / float(total)


# ---- planning: several fields, headings and overlaps
for heading, length, width, alt, sidelap in [(30, 30, 15, 10, 0.6), (0, 30, 15, 10, 0.7),
                                             (115, 40, 22, 8, 0.5), (270, 12, 5, 12, 0.6)]:
    wps, st = SM.plan_survey((2, -4), heading, length, width, alt, 64.0, 50.0, sidelap)
    cov = coverage(wps, st["footprint_cross_m"], (2, -4), heading, length, width)
    check("plan h%d %gx%g m alt %g: covered" % (heading, length, width, alt), cov == 1.0,
          "%.1f%% of the field, %d passes" % (100 * cov, st["passes"]))
    check("plan h%d: spacing within overlap" % heading, st["spacing_m"] <= st["max_spacing_m"] + 1e-9,
          "%.2f <= %.2f m, side overlap %.0f%%" % (st["spacing_m"], st["max_spacing_m"], 100 * st["sidelap"]))

# ---- lat/lon round trip (Lahore-ish latitude)
lat0, lon0 = 31.4704, 74.4106
err = 0.0
for n, e in [(0, 0), (30, 15), (-12.5, 40.2), (100, -100)]:
    lat, lon = SM.ne_to_latlon(lat0, lon0, n, e)
    n2, e2 = SM.latlon_to_ne(lat0, lon0, lat, lon)
    err = max(err, math.hypot(n2 - n, e2 - e))
check("lat/lon round trip", err < 0.01, "max %.4f m" % err)
lat, lon = SM.ne_to_latlon(lat0, lon0, 111.32, 0)
check("1 mrad of latitude ~ 111 m north", abs(lat - lat0 - 0.001) < 2e-5, "%.6f deg" % (lat - lat0))

# ---- mission items and the .waypoints file
wps, st = SM.plan_survey((2, -4), 30, 30, 15, 10, 64.0, 50.0, 0.6)
items = SM.mission_items(lat0, lon0, wps, 10.0, 2.0)
cmds = [it[1] for it in items]
check("mission order", cmds[:5] == [SM.CMD_NAV_WAYPOINT, SM.CMD_NAV_TAKEOFF, SM.CMD_DO_CHANGE_SPEED,
                                    SM.CMD_NAV_WAYPOINT, SM.CMD_DO_CHANGE_SPEED]
      and cmds[-1] == SM.CMD_NAV_LOITER_UNLIM and items[-1][6:8] == (lat0, lon0),
      "home, takeoff, speed, waypoint 1, speed again, %d more waypoints, back home, hover" % (len(wps) - 1))
spd = [it for it in items if it[1] == SM.CMD_DO_CHANGE_SPEED]
check("speed set twice, ground speed 2.0 m/s", len(spd) == 2 and all(it[2] == 1 and it[3] == 2.0 for it in spd),
      "%d speed items" % len(spd))
check("ends hovering above takeoff, no landing", 21 not in cmds and 20 not in cmds,
      "no NAV_LAND / RTL in the mission")
with tempfile.TemporaryDirectory() as td:
    path = os.path.join(td, "s.waypoints")
    SM.write_wpl(path, items)
    lines = open(path).read().strip().split("\n")
    ok = lines[0] == "QGC WPL 110" and len(lines) == len(items) + 1 and \
        all(len(ln.split("\t")) == 12 for ln in lines[1:])
    check("QGC WPL 110 file", ok, "%d items" % (len(lines) - 1))


# ---- MAVLink upload against a fake flight controller
class Msg:
    def __init__(self, typ, **kw):
        self._t = typ
        self.__dict__.update(kw)

    def get_type(self):
        return self._t


class FakeFC:
    """Answers MISSION_COUNT with item requests (optionally repeating one, as real
    links do on a lost packet), then ACKs, then reports the count back."""

    def __init__(self, reject=False, repeat=None):
        self.target_system, self.target_component = 1, 1
        self.mav = self
        self.queue, self.items, self.count = [], {}, None
        self.reject, self.repeat = reject, repeat

    def mission_count_send(self, ts, tc, count, mtype=0):
        self.count = count
        self.queue.append(Msg("MISSION_REQUEST_INT", seq=0))

    def mission_item_int_send(self, ts, tc, seq, frame, cmd, cur, auto, p1, p2, p3, p4, x, y, z, mtype=0):
        first_time = seq not in self.items
        self.items[seq] = (frame, cmd, x, y, z)
        if seq == self.repeat and first_time:
            self.queue.append(Msg("MISSION_REQUEST_INT", seq=seq))
        elif seq + 1 < self.count:
            self.queue.append(Msg("MISSION_REQUEST_INT", seq=seq + 1))
        else:
            self.queue.append(Msg("MISSION_ACK", type=3 if self.reject else 0))

    def mission_request_list_send(self, ts, tc, mtype=0):
        self.queue.append(Msg("MISSION_COUNT", count=len(self.items)))

    def recv_match(self, type=None, blocking=True, timeout=None):
        return self.queue.pop(0) if self.queue else None


fc = FakeFC(repeat=5)
SM.upload(fc, items, log=lambda *a: None)
got = [fc.items[i] for i in range(len(items))]
ok = all(g[1] == it[1] for g, it in zip(got, items)) and \
    abs(got[4][2] / 1e7 - items[4][6]) < 1e-7 and got[4][0] == SM.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
check("upload sequence (with a repeated request)", ok, "%d items received" % len(fc.items))
try:
    SM.upload(FakeFC(reject=True), items, log=lambda *a: None)
    check("rejected mission is reported", False)
except RuntimeError as e:
    check("rejected mission is reported", "rejected" in str(e), str(e))

print("ALL PASSED" if all(results) else "SOME FAILED")
sys.exit(0 if all(results) else 1)
