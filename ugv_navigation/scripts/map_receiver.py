#!/usr/bin/env python3
"""
map_receiver.py - load and check the field map the drone sends (phase 1 -> phase 2).

The drone's send_map.py delivers map packages to ~/maps/incoming/<name>/ and creates
a READY file inside each one when it is complete. This script:

  - picks the newest READY package (or waits for one with --watch),
  - checks every file against MANIFEST.sha256,
  - points ~/maps/current at it, so other programs always load the current map,
  - prints a summary: beds by priority, the lanes next to them, the map extent.

    python3 map_receiver.py                      # newest map in ~/maps/incoming
    python3 map_receiver.py --watch              # wait for maps and switch to each new one
    python3 map_receiver.py --where 12.5,8.0     # what is at north 12.5 m, east 8.0 m?
    python3 map_receiver.py --check <package>    # just verify a package

As a library (for the planner):
    from map_receiver import FieldMap
    m = FieldMap.load(os.path.expanduser("~/maps/current"))
    m.state(n, e)              -> "crop" / "free" / "unknown"
    m.nearest_lane(n, e)       -> (lane dict, distance from its centre line, metres along it)
    m.lanes_by_priority()      -> lanes next to the priority beds first

Positions are metres north / east from the drone's origin (takeoff_ned), the same
frame as the drone's UGV position fixes. Format: uav_field_mapping/MAP_FORMAT.md.
"""

import argparse
import hashlib
import json
import math
import os
import sys
import time

import cv2
import numpy as np

SUPPORTED_VERSION = 1


def verify_manifest(pkg):
    """List of problems; empty if every file matches MANIFEST.sha256."""
    man = os.path.join(pkg, "MANIFEST.sha256")
    if not os.path.exists(man):
        return ["MANIFEST.sha256 missing"]
    problems = []
    with open(man) as f:
        for line in f:
            if not line.strip():
                continue
            digest, name = line.split(None, 1)
            name = name.strip()
            path = os.path.join(pkg, name)
            if not os.path.exists(path):
                problems.append(name + " missing")
                continue
            h = hashlib.sha256()
            with open(path, "rb") as g:
                for chunk in iter(lambda: g.read(1 << 16), b""):
                    h.update(chunk)
            if h.hexdigest() != digest:
                problems.append(name + " does not match its checksum")
    return problems


class FieldMap:
    def __init__(self, folder, meta, occupancy, layers):
        self.folder = folder
        self.meta = meta
        g = meta["grid"]
        self.res = float(g["resolution_m"])
        self.north_max = float(g["north_max"])
        self.east_min = float(g["east_min"])
        self.rows, self.cols = int(g["rows"]), int(g["cols"])
        self.occupancy = occupancy            # 0 crop, 254 free, 205 unknown (ROS trinary)
        self.layers = layers
        self.beds = meta.get("beds", [])
        self.lanes = meta.get("lanes", [])
        self.ugv_start = meta.get("ugv_start")    # where the drone saw the UGV parked, or None

    @classmethod
    def load(cls, folder, verify=True):
        folder = os.path.realpath(os.path.expanduser(folder))
        if verify:
            problems = verify_manifest(folder)
            if problems:
                raise ValueError("map package %s is not valid: %s" % (folder, "; ".join(problems)))
        with open(os.path.join(folder, "map.json")) as f:
            meta = json.load(f)
        if meta.get("version") != SUPPORTED_VERSION:
            raise ValueError("map package version %s, this receiver reads version %d"
                             % (meta.get("version"), SUPPORTED_VERSION))
        occ = cv2.imread(os.path.join(folder, "occupancy.png"), cv2.IMREAD_GRAYSCALE)
        if occ is None or occ.shape != (meta["grid"]["rows"], meta["grid"]["cols"]):
            raise ValueError("occupancy.png missing or the wrong size")
        layers = dict(np.load(os.path.join(folder, "layers.npz")))
        return cls(folder, meta, occ, layers)

    # ---- coordinates
    def ne_to_cell(self, n, e):
        """(row, col) of the cell containing north n, east e (may be outside the map)."""
        return int(math.floor((self.north_max - n) / self.res)), int(math.floor((e - self.east_min) / self.res))

    def cell_to_ne(self, row, col):
        return self.north_max - (row + 0.5) * self.res, self.east_min + (col + 0.5) * self.res

    def inside(self, n, e):
        r, c = self.ne_to_cell(n, e)
        return 0 <= r < self.rows and 0 <= c < self.cols

    # ---- queries
    def state(self, n, e):
        if not self.inside(n, e):
            return "unknown"
        v = self.occupancy[self.ne_to_cell(n, e)]
        return "crop" if v < 100 else ("free" if v > 250 else "unknown")

    def bed_at(self, n, e):
        if not self.inside(n, e):
            return None
        bid = int(self.layers["bed_id"][self.ne_to_cell(n, e)])
        return next((b for b in self.beds if b["id"] == bid), None)

    def lanes_by_priority(self):
        return sorted(self.lanes, key=lambda L: L["priority_rank"])

    def nearest_lane(self, n, e):
        """(lane, distance to its centre line in m, metres along it from end_a)."""
        best = None
        p = np.array([n, e], float)
        for L in self.lanes:
            a, b = np.array(L["end_a_ne"], float), np.array(L["end_b_ne"], float)
            d = b - a
            length = float(np.linalg.norm(d))
            if length < 1e-6:
                continue
            t = float(np.clip((p - a) @ d / length ** 2, 0, 1))
            dist = float(np.linalg.norm(p - (a + t * d)))
            if best is None or dist < best[1]:
                best = (L, dist, t * length)
        return best

    def summary(self):
        g = self.meta["grid"]
        s = ["Map %s" % self.folder,
             "  frame %s (origin: %s), %.1f x %.1f m, %d cm cells, built %s"
             % (self.meta["frame"]["name"], self.meta["frame"]["origin"],
                g["north_max"] - g["north_min"], g["east_max"] - g["east_min"], round(100 * self.res),
                self.meta.get("created", "?")),
             "  crop %.0f m^2, free %.0f m^2, %d beds, %d lanes, priority: %s first"
             % (self.meta["stats"]["crop_m2"], self.meta["stats"]["free_m2"], len(self.beds),
                len(self.lanes), self.meta.get("priority", "?"))]
        for b in self.beds[:5]:
            s.append("  bed  #%d  health %3.0f%%  centre N %6.1f E %6.1f  %4.1f m long"
                     % (b["priority_rank"], 100 * b["health"], b["centre_ne"][0], b["centre_ne"][1],
                        b["length_m"]))
        for L in self.lanes_by_priority()[:5]:
            s.append("  lane L%d  beside beds %-8s from N %6.1f E %6.1f to N %6.1f E %6.1f  (%.1f m wide)"
                     % (L["priority_rank"], L["beds"], L["end_a_ne"][0], L["end_a_ne"][1],
                        L["end_b_ne"][0], L["end_b_ne"][1], L["width_m"]))
        u = self.ugv_start
        if u:
            s.append("  UGV start (seen by the drone): N %.1f E %.1f, %d detections%s%s"
                     % (u["centre_ne"][0], u["centre_ne"][1], u["detections"],
                        "" if "lane_id" not in u else ", lane id %d end %s (%.2f m away)"
                        % (u["lane_id"], u["near_end"], u["lane_distance_m"]),
                        "  WARNING: it moved during the survey" if u.get("moved") else ""))
        else:
            s.append("  UGV start: not seen during the survey (give lane_mission.py --start-lane)")
        if self.meta["frame"]["origin"] != "ekf":
            s.append("  WARNING: map origin is '%s'. For phase 2 the drone must use the same origin "
                     "(use --origin ekf for both phases)." % self.meta["frame"]["origin"])
        return "\n".join(s)


# =============================================================================== incoming folder
def ready_packages(incoming):
    if not os.path.isdir(incoming):
        return []
    out = []
    for name in os.listdir(incoming):
        path = os.path.join(incoming, name)
        if os.path.isdir(path) and os.path.exists(os.path.join(path, "READY")):
            out.append((os.path.getmtime(os.path.join(path, "READY")), path))
    return [p for _, p in sorted(out)]


def make_current(path, link):
    """Point `link` (e.g. ~/maps/current) at path, atomically."""
    tmp = link + ".tmp"
    if os.path.lexists(tmp):
        os.remove(tmp)
    os.symlink(path, tmp)
    os.replace(tmp, link)


def main():
    p = argparse.ArgumentParser(description="Receive and check the drone's field map")
    p.add_argument("--dir", default="~/maps/incoming", help="where send_map.py delivers packages")
    p.add_argument("--current", default="~/maps/current", help="link to the map in use")
    p.add_argument("--watch", action="store_true", help="keep waiting for new maps")
    p.add_argument("--check", default=None, help="only verify this package folder")
    p.add_argument("--where", default=None, help="N,E: report what is at this position")
    args = p.parse_args()

    if args.check:
        problems = verify_manifest(os.path.expanduser(args.check))
        if problems:
            sys.exit("INVALID: " + "; ".join(problems))
        print(FieldMap.load(args.check).summary())
        return

    incoming = os.path.expanduser(args.dir)
    link = os.path.expanduser(args.current)
    os.makedirs(os.path.dirname(link), exist_ok=True)
    loaded = None
    while True:
        pk = ready_packages(incoming)
        if pk and pk[-1] != loaded:
            try:
                m = FieldMap.load(pk[-1])
                make_current(pk[-1], link)
                loaded = pk[-1]
                print(m.summary())
                print("  -> %s now points to this map" % link)
                if args.where:
                    n, e = (float(v) for v in args.where.split(","))
                    lane = m.nearest_lane(n, e)
                    print("  at N %.1f E %.1f: %s%s" % (n, e, m.state(n, e),
                          "" if lane is None else "; nearest lane L%d is %.2f m away, %.1f m along it"
                          % (lane[0]["priority_rank"], lane[1], lane[2])))
                sys.stdout.flush()
            except (ValueError, OSError) as e:
                print("Ignoring %s: %s" % (pk[-1], e), file=sys.stderr)
                loaded = pk[-1]
        if not args.watch:
            if loaded is None:
                sys.exit("No complete map in %s yet (send one with send_map.py on the drone)." % incoming)
            return
        time.sleep(2)


if __name__ == "__main__":
    main()
