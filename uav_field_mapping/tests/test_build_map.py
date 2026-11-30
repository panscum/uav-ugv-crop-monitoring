#!/usr/bin/env python3
"""
Synthetic end-to-end test of phase 1 (no camera, flight controller or drone needed).

Renders a survey flight over a known field (sim_field.py) into a folder that looks
exactly like a ugv_localizer.py recording, runs build_map.py on it, and checks that
the map package puts every bed in the right place in metres, finds the deliberately
unhealthy bed, and ignores the climb at the start.

    python3 tests/test_build_map.py
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_field as S              # noqa: E402

BUILD = os.path.join(HERE, "..", "scripts", "build_map.py")
POS_TOL = 0.25                     # m, bed centre across the rows
BEARING_TOL = 2.0                  # deg


def check(name, cond, detail=""):
    print("%-48s %s  %s" % (name, "PASS" if cond else "FAIL", detail))
    return cond


def run_case(label, renderer, cam_rot=0.0, rangefinder=False, ground_d=0.0):
    tmp = tempfile.mkdtemp(prefix="buildmap_")
    try:
        S.write_recording(tmp, S.survey_poses(), renderer, cam_rot=cam_rot,
                          rangefinder=rangefinder, ground_d=ground_d)
        r = subprocess.run([sys.executable, BUILD, tmp, "--quiet"], capture_output=True, text=True)
        if r.returncode != 0:
            print(r.stdout, r.stderr)
            return [check(label + ": build_map ran", False, r.stderr.strip()[-200:])]
        with open(os.path.join(tmp, "map_package", "map.json")) as f:
            m = json.load(f)
        files = sorted(os.listdir(os.path.join(tmp, "map_package")))
        results = [check(label + ": package files", set(files) >= {"map.json", "map.yaml", "occupancy.png",
                                                                 "layers.npz", "preview.png",
                                                                 "MANIFEST.sha256"}, str(files))]
        truth = S.bed_truth()
        beds = m["beds"]
        # across-field position of each detected bed vs the nearest true bed
        errs, matched = [], {}
        for b in beds:
            c = np.array(b["centre_ne"]) - S.ORIGIN_NE
            s = float(c @ S.V)
            j = int(np.argmin([abs(s - t["s"]) for t in truth]))
            errs.append(abs(s - truth[j]["s"]))
            matched[b["id"]] = truth[j]["k"]
        full = [t for t in truth]
        results.append(check(label + ": all beds found", len(beds) == len(full),
                             "%d of %d" % (len(beds), len(full))))
        results.append(check(label + ": bed positions", max(errs) < POS_TOL,
                             "worst %.2f m across the rows" % max(errs)))
        bear = [abs(((b["bearing_deg"] - S.BEARING) + 90) % 180 - 90) for b in beds]
        results.append(check(label + ": bed direction", max(bear) < BEARING_TOL,
                             "worst %.1f deg" % max(bear)))
        lens = [b["length_m"] for b in beds]
        results.append(check(label + ": bed length", min(lens) > 0.85 * S.LENGTH,
                             "%.1f-%.1f m (true %.0f)" % (min(lens), max(lens), S.LENGTH)))
        worst = beds[0]
        results.append(check(label + ": unhealthy bed ranked #1",
                             matched[worst["id"]] == S.UNHEALTHY_BED,
                             "#1 = bed %d, health %.2f vs next %.2f" % (matched[worst["id"]],
                                                                       worst["health"], beds[1]["health"])))
        results.append(check(label + ": climb frames ignored",
                             m["source"]["survey_height_m"] > 9.0,
                             "survey height %.1f m" % m["source"]["survey_height_m"]))
        lanes = m["lanes"]
        inner = [Ln for Ln in lanes if len(Ln["beds"]) == 2]
        results.append(check(label + ": lanes separate", len(inner) == len(full) - 1 and
                             all(0.3 < Ln["width_m"] < 0.9 for Ln in inner),
                             "%d lanes between beds, %.2f-%.2f m wide (true %.1f)"
                             % (len(inner), min(Ln["width_m"] for Ln in inner) if inner else 0,
                                max(Ln["width_m"] for Ln in inner) if inner else 0, S.LANE_W)))
        top = lanes[0] if lanes else None
        results.append(check(label + ": priority lane borders bed #1",
                             top is not None and worst["id"] in top["beds"],
                             "L1 beds %s" % (top["beds"] if top else None)))
        return results
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def main():
    renderer = S.Renderer(S.make_texture())
    res = []
    res += run_case("level ground, FC height", renderer)
    res += run_case("camera rotated 90, rangefinder", renderer, cam_rot=90.0, rangefinder=True)
    res += run_case("field 1 m below origin, rangefinder", renderer, rangefinder=True, ground_d=1.0)
    print("ALL PASSED" if all(res) else "SOME FAILED")
    sys.exit(0 if all(res) else 1)


if __name__ == "__main__":
    main()
