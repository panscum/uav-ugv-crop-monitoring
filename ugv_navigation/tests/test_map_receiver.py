#!/usr/bin/env python3
"""
Tests the hand-over between the drone and the UGV: a map package written by the drone
side (uav_field_mapping, from a simulated survey) is delivered the way send_map.py
does it, then loaded and queried by map_receiver.py.

    python3 tests/test_map_receiver.py
"""
import os
import shutil
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))
sys.path.insert(0, os.path.join(REPO, "uav_field_mapping", "tests"))
import map_receiver as MR          # noqa: E402
import sim_field as S              # noqa: E402

results = []


def check(name, cond, detail=""):
    print("%-44s %s  %s" % (name, "PASS" if cond else "FAIL", detail))
    results.append(cond)


tmp = tempfile.mkdtemp(prefix="maprx_")
try:
    # drone side: simulated survey -> build_map.py -> package
    run = os.path.join(tmp, "run")
    # the UGV parked 1 m inside the start of the lane between beds 3 and 4 (counted from 0)
    lane_s = 4 * (S.BED_W + S.LANE_W) - S.LANE_W / 2
    UGV_NE = S.ORIGIN_NE + S.U * 1.0 + S.V * lane_s
    S.write_recording(run, S.survey_poses(), S.Renderer(S.make_texture()),
                      ugv=(UGV_NE[0], UGV_NE[1], S.BEARING), false_ugv=0.08)    # + stray false detections
    r = subprocess.run([sys.executable, os.path.join(REPO, "uav_field_mapping", "scripts", "build_map.py"),
                        run, "--quiet"], capture_output=True, text=True)
    check("drone builds a package", r.returncode == 0, r.stderr.strip()[-200:])

    # delivery the way send_map.py does it: copy as .partial, rename, then READY
    incoming = os.path.join(tmp, "maps", "incoming")
    os.makedirs(incoming)
    partial = os.path.join(incoming, "field_map_a.partial")
    shutil.copytree(os.path.join(run, "map_package"), partial)
    check("half-delivered package is ignored", MR.ready_packages(incoming) == [])
    final = os.path.join(incoming, "field_map_a")
    os.rename(partial, final)
    open(os.path.join(final, "READY"), "w").close()
    check("complete package is found", MR.ready_packages(incoming) == [final])

    m = MR.FieldMap.load(final)
    check("loads and verifies", len(m.beds) == 9 and len(m.lanes) >= 8,
          "%d beds, %d lanes" % (len(m.beds), len(m.lanes)))

    # queries at known places of the simulated field
    truth = S.bed_truth()
    on_beds = [m.state(*t["centre"]) for t in truth]
    check("bed centres are crop", all(s == "crop" for s in on_beds), str(on_beds))
    lane_pts = [S.ORIGIN_NE + S.U * 15 + S.V * (k * (S.BED_W + S.LANE_W) + S.BED_W + S.LANE_W / 2)
                for k in range(8)]
    on_lanes = [m.state(*p) for p in lane_pts]
    check("lane centres are free", all(s == "free" for s in on_lanes), str(on_lanes))
    lane, dist, along = m.nearest_lane(*lane_pts[2])
    check("nearest lane from a lane centre", dist < 0.15 and 12 < along < 18,
          "%.2f m off its centre line, %.1f m along" % (dist, along))
    worst = m.bed_at(*truth[S.UNHEALTHY_BED]["centre"])
    check("unhealthy bed has priority #1", worst is not None and worst["priority_rank"] == 1,
          "rank %s" % (worst or {}).get("priority_rank"))
    top = m.lanes_by_priority()[0]
    check("top lane is beside bed #1", worst["id"] in top["beds"], "L1 beside %s" % top["beds"])
    check("far away is unknown", m.state(500.0, 500.0) == "unknown")
    u = m.ugv_start
    check("UGV start saved from the detections", u is not None and u["detections"] >= 3,
          "" if u is None else "%d detections" % u["detections"])
    if u is not None:
        err = float(np.hypot(*(np.array(u["centre_ne"]) - UGV_NE)))
        ax = abs(((u["plate_axis_deg"] - S.BEARING) + 90) % 180 - 90)
        lane = next((L for L in m.lanes if L["id"] == u.get("lane_id")), None)
        check("UGV start position", err < 0.15, "%.2f m off" % err)
        check("stray detections don't look like it moved", not u["moved"] and u["spread_m"] < 0.2,
              "%d of %d in the cluster, spread %.2f m" % (u["in_cluster"], u["detections"], u["spread_m"]))
        check("UGV start heading axis", ax < 3, "%.1f deg off" % ax)
        check("UGV start lane = the lane it is in", lane is not None and u["lane_distance_m"] < 0.3
              and m.state(*u["centre_ne"]) == "free", "lane %s, %.2f m" % (u.get("lane_id"), u.get("lane_distance_m", -1)))
    r0, c0 = m.ne_to_cell(*truth[0]["centre"])
    n0, e0 = m.cell_to_ne(r0, c0)
    check("cell <-> metres", np.hypot(n0 - truth[0]["centre"][0], e0 - truth[0]["centre"][1]) < m.res,
          "%.3f m" % np.hypot(n0 - truth[0]["centre"][0], e0 - truth[0]["centre"][1]))

    # tampering is detected
    with open(os.path.join(final, "map.json"), "a") as f:
        f.write(" ")
    try:
        MR.FieldMap.load(final)
        check("changed file is rejected", False)
    except ValueError as e:
        check("changed file is rejected", "checksum" in str(e), str(e)[-60:])

    # ROS map_server yaml is consistent with map.json
    yml = open(os.path.join(final, "map.yaml")).read()
    origin = [float(v) for v in yml.split("origin: [")[1].split("]")[0].split(",")]
    g = m.meta["grid"]
    check("map.yaml origin = lower-left corner (ENU)",
          abs(origin[0] - g["east_min"]) < 1e-3 and abs(origin[1] - g["north_min"]) < 1e-3, str(origin[:2]))
finally:
    shutil.rmtree(tmp, ignore_errors=True)

print("ALL PASSED" if all(results) else "SOME FAILED")
sys.exit(0 if all(results) else 1)
