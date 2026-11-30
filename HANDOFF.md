# Handoff: UAV–UGV crop monitoring, field-mapping work (30 Nov 2026)

Give this file (and the zip it came in) to the next assistant. It summarises everything
needed to continue.

## Project and user

- Repo: `github.com/panscum/uav-ugv-crop-monitoring` (user: PanScum / Abdullah, Lahore, Asia/Karachi).
- Drone: Odroid XU4 (32-bit ARM, Ubuntu), Logitech C920 pointing down (640x480), Matek H743-MINI
  ArduPilot flight controller **with GPS and compass** (exact GPS/compass model not recorded in the repo:
  ask the user), optional downward rangefinder. Drone ESP32-S3 sends UGV fixes over ESP-NOW.
- UGV: white top plate 0.438 x 0.204 m, 0.184 m above ground; ESP8266 + Orange Pi 5 Plus
  (user `orangepi`, access point 192.168.4.1), ROS 2 Humble, stereo row follower already in repo.
- Field: about 30 m x 15 m; green crop beds separated by straw lanes (UGV drives on straw).
- User communicates casually, often from Windows (Command Prompt) and remote desktop to the XU4;
  can't easily use terminal editors (prefers scp / one-line commands). Explain plainly, step by step.
- Network so far: iPhone hotspot (laptop 172.20.10.4, XU4 was 172.20.10.2/.6, Orange Pi 172.20.10.5).

## The agreed mission workflow (user's design)

Phase 1, make the map: script plans/uploads a survey grid → drone flies it (AUTO) → maps the field →
returns above home and **hovers (does not land)** → map sent to the UGV.
Phase 2, drive: drone localises the UGV in the global map; UGV fuses its odometry + drone fixes and
plans its path. Both phases must use the same origin: `ugv_localizer.py --origin ekf`.

## Agreed repo structure

```
MISSION.md                    NEW (still to write): field-day run of both phases
uav_field_mapping/            NEW, phase 1 (drone)   <- written, tested
  README.md, MAP_FORMAT.md
  scripts/ field_segmentation.py  field_map.py  build_map.py  field_mapper.py
           survey_mission.py  send_map.py
  tests/   sim_field.py  test_build_map.py  test_survey_mission.py  test_send_map.py  test_field_mapper.py
ugv_pose_estimation/          existing, phase 2 drone side
  uav/xu4/car_detector.py     the ONLY copy (cleaned: repo copy had doubled line breaks; straw fix added)
  uav/xu4/ugv_localizer.py    pymavlink import now optional; logs drone.rng (rangefinder) every frame
  uav/xu4/follow_ugv.py       PLANNED (not written): drone keeps UGV in view
ugv_navigation/               NEW, phase 2 car side
  scripts/map_receiver.py     written, tested
  tests/test_map_receiver.py  written, tested
  README.md                   STILL TO WRITE
  (global_ekf.py, lane_planner.py PLANNED, not written)
```

## Status of this branch (`field-mapping`)

Done and passing (run from repo root):
- `python3 ugv_pose_estimation/tests/test_localizer_synthetic.py` (existing test, still passes)
- `cd uav_field_mapping && python3 tests/test_build_map.py` (beds within 3-4 cm, unhealthy bed #1, lanes separate)
- `python3 tests/test_survey_mission.py`, `tests/test_send_map.py`, `tests/test_field_mapper.py`
- `cd ugv_navigation && python3 tests/test_map_receiver.py`

Remaining to finish this PR:
1. Write `ugv_navigation/README.md` (map_receiver usage; planned EKF/planner).
2. Write root `MISSION.md` (exact commands for both phases; see uav_field_mapping/README.md "Running").
3. Update root `README.md` sections table + layout (add uav_field_mapping, ugv_navigation, MISSION.md).
4. `.gitignore`: add `maps/`, `map_package/`.
5. `ugv_pose_estimation/README.md`: mention `--origin ekf` for the mission, map building uses the recording.
6. Run all tests, commit (attribution lines), push, open PR to main. Note in PR: survey upload only
   tested against a fake flight controller (pymavlink not available in the sandbox) — test with
   ArduPilot SITL or props-off bench test before flying.

## Key decisions and findings

- Map is built **offline from the localizer recording** (raw video + per-frame drone pose in
  detections.jsonl), projected with the flight controller pose → metres in the same frame as UGV fixes.
  Image-stitching (`field_mapper.py`) kept only for tests without the FC (drifts, loses track on turns).
- Survey script never arms or changes mode; pilot takes off in LOITER and switches to AUTO. Upload must
  happen before starting the localizer (one program per FC USB port). Mission ends NAV_LOITER_UNLIM above home.
- Map package = ROS-compatible occupancy (0 crop, 254 free, 205 unknown) + map.yaml (ENU) + map.json
  (beds/lanes in north/east metres, sorted by priority) + layers.npz + preview + MANIFEST; READY marker on
  delivery. Default priority = least healthy bed first (`--priority healthy` flips). Confirm with the user.
- Colour thresholds tuned on the real 30 Nov flight: crop hue 20-90, saturation >= 20 (pale green counts).
- Health = 0.5 * green cover + 0.5 * clip(VARI / vari_good); relative ranking only.
- 30 Nov flight (no FC): ~5 fps on XU4, stitching held 76%, 9 beds after retuning.
- For a 30x15 m field at 10 m: 5 passes, ~195 m, ~3 min, ~1.8 cm/pixel.

## Open questions for the user

- GPS/compass model (add to the hardware table).
- Is "priority" = least healthy first (default) or healthiest first?
- Phase 2: will the pilot follow the UGV manually until `follow_ugv.py` exists?
