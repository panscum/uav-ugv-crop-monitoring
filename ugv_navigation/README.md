# UGV navigation

The car side of the mission (see [`../MISSION.md`](../MISSION.md)): the UGV receives the field
map the drone built, and drives the straw lanes one after another, U-turning between them,
**using its own camera only** (no drone overhead needed).

```
drone survey ─▶ build_map.py ─▶ send_map.py ─Wi-Fi─▶ map_receiver.py ─▶ ~/maps/current
                (the drone also saw where the car was parked: ugv_start)          │
RealSense ─┬▶ row_fusion.py      ─▶ /corridor/state  (where the furrow is)  ──────┤
           └▶ ground_odometry.py ─▶ /ugv/odom        (how far it moved)    ──────┤
                                                                                 ▼
                                lane_mission.py ─USB─▶ ESP8266 ─▶ steering, throttle
            (in a lane: the row follower steers; at the lane end: U-turn into the next one)
```

| File | Status | What it does |
|---|---|---|
| `scripts/map_receiver.py` | Written, tested | Picks up map packages from the drone, verifies them, keeps `~/maps/current` pointing at the newest valid one; `FieldMap` library |
| `scripts/ground_odometry.py` (+ `_core.py`) | **Written, tested in simulation** | Odometry from the RealSense: ground corners tracked in the colour image, placed on the ground plane from depth, turns from the gyro. Publishes `/ugv/odom` |
| `scripts/replay_odometry.py` | Written | Runs the odometry on a RealSense recording: check it against a measured distance before driving |
| `scripts/lane_mission.py` (+ `_core.py`) | **Written, tested in simulation** | Drives the lanes from the map: row follower in each lane, lane end from the follower + odometry, U-turns in the headland. Dry run by default |
| `launch/field_nav.launch.py` | Written | Camera, furrow follower and odometry in one command |
| `scripts/global_ekf.py` | Planned | Later: the drone's fixes as one more correction, when the drone can stay up |

**Not tried on the robot yet.** Everything above has been tested on simulated images, a
simulated car and simulated fields. The furrow follower itself has driven short runs on the real
row (29 Nov 2026, [`../ugv_corridor_following/FIELD_STRAW.md`](../ugv_corridor_following/FIELD_STRAW.md)),
but not whole lanes or turns.
The exact field-day steps are in [`../MISSION.md`](../MISSION.md#car-only-run-map-with-the-drone-drive-without-it).

- [Setup](#setup)
- [Receiving the map](#receiving-the-map)
- [Ground odometry](#ground-odometry)
- [Lane mission](#lane-mission)
- [Using the map in code](#using-the-map-in-code)
- [Tests](#tests)
- [How it works](#how-it-works)
- [Limitations](#limitations)

---

## Setup

Runs on the UGV's Orange Pi 5 Plus, next to [`ugv_corridor_following`](../ugv_corridor_following/)
(same ROS 2 Humble, RealSense driver, `cv_bridge`, OpenCV, NumPy; nothing new to install).

```bash
cd ~/uav-ugv-crop-monitoring/ugv_navigation
python3 tests/test_map_receiver.py       # each ends with ALL PASSED
python3 tests/test_ground_odometry.py
python3 tests/test_lane_mission.py
```

The drone copies maps in over SSH as user `orangepi`: on the XU4, once,
`ssh-copy-id orangepi@192.168.4.1` (see [`uav_field_mapping` Setup](../uav_field_mapping/README.md#setup)).

---

## Receiving the map

```bash
python3 scripts/map_receiver.py --watch          # waits for maps; each new one becomes ~/maps/current
python3 scripts/map_receiver.py --check ~/maps/current
```

The summary lists the beds, the lanes (`L1` = the lane beside the top-priority bed) and, if the
drone saw the car during the survey, `UGV start (seen by the drone): ... lane id 5 end b`.

| Option | Default | Description |
|---|---|---|
| `--dir` | `~/maps/incoming` | where `send_map.py` delivers packages |
| `--current` | `~/maps/current` | link to the map in use |
| `--watch` | off | keep waiting and switch to each new map |
| `--check` | — | only verify this package and print its summary |
| `--where N,E` | — | crop / free / unknown and the nearest lane at this position |

---

## Ground odometry

Started by `launch/field_nav.launch.py`; logs about once a second:

```
ok: speed 1.05 m/s, 84/96 corners | path 12.40 m, at x +12.31 y -0.40 m, turned -3 deg | 97% frames ok (31 ms)
```

Check it once against a tape before driving: record while pushing the car 10 m in a straight
line, then

```bash
bash ~/uav-ugv-crop-monitoring/ugv_stereo/scripts/record.sh          # while field_nav is running; Ctrl+C to stop
python3 scripts/replay_odometry.py $(ls -td ~/bags/stereo_* | head -1) --plot ~/odom_path.png
```

`path length` should be within about 3 % of the tape. If it is consistently off, the camera
height is probably wrong (`camera_z` in the launch command).

| Parameter | Default | Description |
|---|---|---|
| `camera_height` / `camera_x` | 0.17 / 0.20 | m; set by the launch file from `camera_z` / `camera_x` |
| `near` / `far` / `side` | 0.30 / 2.5 / 1.2 | m; where on the ground corners are used |
| `green_split` | 0.09 | greener pixels are plants (they sway) and are not used |
| `min_inliers` / `inlier_tol` | 12 / 0.03 | how many corners must agree, and how closely (m) |

`/ugv/odom` (Float64MultiArray): `[stamp, valid, dx, dy, dyaw, inliers, total_x, total_y, total_yaw, distance]`,
dx/dy since the previous message in the robot frame (x forward, y left), dyaw + = left.

---

## Lane mission

```bash
python3 scripts/lane_mission.py                   # dry run: prints the plan and what it would send
python3 scripts/lane_mission.py --lanes 1 --drive # one lane, stops at its end
python3 scripts/lane_mission.py --lanes 2 --drive # one lane, a U-turn, the next lane
python3 scripts/lane_mission.py --drive           # every lane in the plan
```

Keys: **g** = go / resume (only with both sides of a furrow in view), **any other key = STOP**,
**q** = quit. Run it directly in the SSH terminal, as `row_drive.py`.

It starts where the drone saw the car parked (`ugv_start`); without that, give the lane:
`--start-lane L3 --start-end a` (`L3` as `map_receiver.py` prints it; end `a`/`b` as in `map.json`).
The car must be at the start of that lane, pointing into it, with the furrow in view.

| Option | Default | Description |
|---|---|---|
| `--map` | `~/maps/current` | map package |
| `--start-lane` / `--start-end` / `--start-along` | from `ugv_start` | where the car starts (metres in from that end; default 0.5) |
| `--lanes` | all | drive this many lanes |
| `--order` | `sweep` | `sweep` = neighbouring lanes across the field (towards the side with more lanes); `priority` = by priority rank, with longer headland crossings |
| `--skip` | 1 | sweep every Nth lane: `2` if the U-turn is too wide for the next lane |
| `--exit` | 1.0 | m driven out of a lane before turning |
| `--turn-radius` | 0.7 | first guess (m); measured during each first 90° turn |
| `--odometry` | `camera` | `speed`: assume `--speed` m/s (default 0.5) and the gyro (no camera odometry; much less accurate) |
| `--max-time` | 600 | s |
| `--throttle` | 1650 | µs, 1550–1650 (needs firmware V8, or the 1650 µs V7 build). The car does not drive properly in the straw field below 1650 |
| `--drive`, `--port`, `--centre`, `--steer-range`, `--steer-direction`, `--k-offset`, `--k-heading` | as `row_drive.py --profile field` | the car and its steering |

**Stops** (car neutral; press g to resume once the furrow is in view): every `row_drive.py`
failsafe while in a lane (furrow lost *before* the lane end, one side only, turned or off-centre
too far, gyro, steering against the gyro, full lock), and: camera odometry silent; **stalled**
(moved under 10 cm in 2 s while driving, e.g. thick straw); **tilted** over 12° (climbing a bed;
not checked during the 90° turns, where cornering looks like tilt); a headland
step taking too long; a U-turn too wide for the next lane (stops in the headland); not lined up
at the next lane's mouth; no furrow found 2.5 m into the next lane; the map saying it is on a bed
during a turn; the time limit; the ESP's 250 ms watchdog; any key, Ctrl+C, closing the terminal,
`ros2 topic pub --once /lane_mission/stop std_msgs/msg/Empty`. After a stop in the headland,
carry the car to the start of the **next** lane, pointing in, and press g.

Each run is logged to `~/row_logs/mission_<time>.csv` (phase, lane, position along it, pose,
commands, odometry age) and the headland steps are printed as they happen:

```
--- lane end L2: furrow ended at 29.6 of 30.2 m
--- EXIT L2 -> L7, U-turn right
--- TURN1 towards L7
--- CROSS turn radius about 0.84 m
--- TURN2 0.92 m to the next lane
--- ENTER L7
--- IN_LANE L7 (2 of 6)
```

---

## Using the map in code

```python
from map_receiver import FieldMap
m = FieldMap.load(os.path.expanduser("~/maps/current"))
m.state(n, e)              # "crop" / "free" / "unknown"
m.nearest_lane(n, e)       # (lane, distance from its centre line, metres along it)
m.lanes_by_priority(); m.ugv_start; m.occupancy; m.layers["bed_id"]
```

Positions are metres north and east of the drone's origin; format:
[`../uav_field_mapping/MAP_FORMAT.md`](../uav_field_mapping/MAP_FORMAT.md). `map.yaml` loads in
`nav2_map_server` (ENU: x = east, y = north).

---

## Tests

```bash
python3 tests/test_map_receiver.py     # drone -> car hand-over, incl. the car's start pose
python3 tests/test_ground_odometry.py  # synthetic RealSense images: straight and U-turn
python3 tests/test_lane_mission.py     # simulated car, field and follower: lanes, U-turns, stops
```

- **Map receiver:** package from a simulated survey with a parked car: start pose 2 cm off,
  in the right lane.
- **Odometry:** rendered colour + depth of straw with plants from the real camera height and
  tilt: 4.01 m measured over 4 m; 8 cm off after a 6.5 m drive with a U-turn, heading exact.
- **Lane mission:** a car with steering lag, a 0.7 m turn radius and a steering trim error, on
  a field of 6 lanes 1.65 m apart; the map 15 cm off sideways with lane ends ±0.4 m, odometry
  5 % long: every lane driven, at most 11 cm off the furrow centre, never on a bed. Over 20
  random variations: 18 finished, 2 stopped mid-lane (odometry 5 % short and the map's lane end
  0.4 m long made the furrow end look early: a stop, not a turn), none touched a bed. A car whose
  turn is too wide (1.3 m radius) stops in the headland; a furrow lost mid-lane stops it; a car
  stuck in straw stops after 2 s; odometry dropouts like those of 29 Nov (24 % of frames, 44 % while
  turning): 4 lanes finished in 10 of 10 runs; tilting over 12° in a lane stops it; no odometry: it won't start.

---

## How it works

**Odometry.** Each frame: fit the ground plane in the depth image (the furrow follower's fit),
track corners on straw from the last colour frame (green pixels are left out: plants sway),
predict where each corner should be from the gyro and the last speed (fast turns move the image
50+ pixels a frame), put the tracked corners on the ground plane, drop those whose depth says
they are not on the ground, take the turn from the gyro and the move as the robust average of
the corners' shift.

**Where it is.** Start at the drone's `ugv_start` (or the given lane), heading into the lane.
Add up the odometry. While the follower sees both sides of the furrow, pull the sideways
position and heading onto the lane's centre line (the follower measures both), so only the
distance along the lane and the headland turns rely on odometry alone.
Every turn comes from the gyro. A frame that gives no movement (see Limitations) is a piece of
movement no later frame includes, so its distance is filled in from the last speed.

**Lane end.** The follower stops seeing the furrow (no green beside it) **and** the odometry
says the car is within 1.5 m (or 10 %) of the lane's end on the map. Earlier = stop. Odometry
1.5 m past the map's end while the furrow continues = lane end anyway.

**U-turn.** Drive on until 1 m past the map's lane end *and* 1 m since the furrow ended; full
lock towards the next lane until turned 90° (minus a lead for the steering delay), measuring
the turn radius; straight across until the next lane is one radius away (stop if the turn would
overshoot it by more than 0.45 m); full lock again until facing into the next lane; steer onto
its centre line, then onto the furrow once the follower sees it; hand over to the follower.

---

## Limitations

- **Not tried on the robot.** Start with `--lanes 1`, then `--lanes 2`, with someone beside it.
- **U-turn radius.** The 29 Nov straw runs measured 0.27 °/s of turn per µs of steering at 0.8 m/s:
  roughly 0.5 m radius at full left (350 µs) and 0.7 m at full right (250 µs), under half the lane
  spacing (about 0.8–0.9 m), so U-turns into the next lane should fit. If it stops with "U-turn too
  wide", use `--skip 2` (every other lane).
- **Speed in straw** varies (0.15–1.1 m/s at the same throttle on 29 Nov) and so does how strongly the
  steering acts; the camera odometry measures the real speed, and the stall stop catches thick straw.
- **Headlands** need about 2–2.5 m of open ground past the bed ends (run-out + turn radius).
- **Sweep** covers the lanes on one side of the start lane: park the car in an edge lane to
  cover the whole field.
- **Odometry** needs texture on the ground (straw is good) and light; it is worse on bare,
  smooth soil, in deep shadow, or with dust on the lens. With no camera odometry, `--odometry speed`
  works but its lane-end and turn distances are rough.
- **Headland obstacles** are not detected (the furrow follower's obstacle check only works in a
  lane): the person beside it is the obstacle check.
- **Odometry dropouts.** Replayed on the 29 Nov drives, 3-30 % of frames gave no movement, most in the
  fast, swinging runs (longest gap 0.93 s). Until this was handled the heading was up to 31° off after
  10 s. In a turn, 0.8 s without odometry stops the car. Distances have not been checked against a tape.
- **After carrying the car** to the next lane, the position along the lane is not reset: it keeps what the
  odometry made of being carried. Safer: quit and restart with `--start-lane` / `--start-end`.
- **CPU.** The odometry adds a second image-processing node: check its `(.. ms)` in the log stays
  under about 60 ms alongside the follower.
