#!/usr/bin/env python3
"""
Tests the live mapper's building blocks (field_mapper.py, no flight controller):
segmentation, bed health ranking on single frames, and image-stitched mapping of a
simulated survey (sim_field.py).

    python3 tests/test_field_mapper.py
"""
import argparse
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))
sys.path.insert(0, HERE)
import field_segmentation as fs    # noqa: E402
from field_map import StitchedMap  # noqa: E402
import sim_field as S              # noqa: E402

results = []


def check(name, cond, detail=""):
    print("%-44s %s  %s" % (name, "PASS" if cond else "FAIL", detail))
    results.append(cond)


cfg = argparse.Namespace(**fs.DEFAULTS)
seg, an = fs.Segmenter(cfg), fs.BedAnalyzer(cfg)
ren = S.Renderer(S.make_texture())

# one frame straight above the unhealthy bed
c = S.bed_truth()[S.UNHEALTHY_BED]["centre"]
img = ren.render(0, 0, S.BEARING, np.array([c[0], c[1], -10.0]))
small = cv2.resize(img, (320, 240), interpolation=cv2.INTER_AREA)
lab, vari = seg.run(small)
crop_share = float((lab == fs.CROP).mean())
true_share = S.BED_W / (S.BED_W + S.LANE_W)
check("crop share of a frame", abs(crop_share - true_share) < 0.1,
      "%.2f (true about %.2f)" % (crop_share, true_share))
res = an.run(lab, vari)
centre_beds = [b for b in res["beds"] if abs(b["cx"] - 160) < 25 and abs(b["cy"] - 120) < 60]
check("bed under the drone is priority #1", bool(centre_beds) and centre_beds[0]["priority_rank"] == 1,
      "beds in view %d, ranks under drone %s" % (len(res["beds"]), [b["priority_rank"] for b in centre_beds]))
check("row direction", abs(((res["angle"] - 90.0) + 90) % 180 - 90) < 5,
      "%.1f deg in the image (rows run up the image when flying along them)" % res["angle"])

# stitched map along one straight pass. (The simulated drone flips 180 deg instantly at the
# end of each pass, which image stitching can't follow; a real drone turns gradually. The
# mission map uses the flight controller's pose instead - see test_build_map.py.)
poses = S.survey_poses()
first_pass = [p for p in poses[25:] if abs(p["yaw"] - S.BEARING) < 30][:85]
sm, ok = None, 0
for p in first_pass[::2]:
    f = ren.render(p["roll"], p["pitch"], p["yaw"], np.array([p["n"], p["e"], p["d"]]))
    s = cv2.resize(f, (320, 240), interpolation=cv2.INTER_AREA)
    l, v = seg.run(s)
    if sm is None:
        sm = StitchedMap(1400, 0.5, l.shape)
    if sm.register(cv2.cvtColor(s, cv2.COLOR_BGR2GRAY), np.full(l.shape, 255, np.uint8)):
        ok += 1
        sm.integrate(l, v, np.ones(l.shape, np.uint8))
n = len(first_pass[::2])
check("stitching keeps up", ok > 0.85 * n, "%d of %d frames placed" % (ok, n))
a = sm.analyse(an)
h = sorted(b["health"] for b in a["beds"])
check("stitched map finds the beds in view", 3 <= len(a["beds"]) <= 5,
      "%d beds (the first pass runs along the field edge)" % len(a["beds"]))
check("unhealthy bed stands out", h[0] < np.median(h) - 0.15, "lowest %.2f, median %.2f" % (h[0], np.median(h)))

print("ALL PASSED" if all(results) else "SOME FAILED")
sys.exit(0 if all(results) else 1)
