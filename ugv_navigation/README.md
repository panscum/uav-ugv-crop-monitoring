# UGV navigation

Phase 2 of the mission, the car side (see [`../MISSION.md`](../MISSION.md)): the UGV receives
the field map the drone built in phase 1, and (planned) fuses its own odometry with the drone's
position fixes to drive along the straw lanes in priority order.

```
drone: send_map.py ─Wi-Fi─▶ ~/maps/incoming/<name>/ (+ READY)
                                   │
                      map_receiver.py  checks MANIFEST, points ~/maps/current at it
                                   │
                 (planned) lane_planner.py ◀── global_ekf.py ◀── drone fixes (ESP-NOW) + odometry
```

| File | Status | What it does |
|---|---|---|
| `scripts/map_receiver.py` | **Written, tested** | Picks up map packages from the drone, verifies them, keeps `~/maps/current` pointing at the newest valid one, prints a summary; also a small library (`FieldMap`) for the planner |
| `tests/test_map_receiver.py` | **Written, tested** | Builds a package with the real `build_map.py`, delivers it, checks verification, queries and the ROS map file |
| `scripts/global_ekf.py` | Planned | Fuses the drone's UGV fixes with the UGV's IMU/odometry into one pose in the map frame |
| `scripts/lane_planner.py` | Planned | Orders the lanes by priority and plans the route between them over the headlands |

- [Setup](#setup)
- [Receiving the map](#receiving-the-map)
- [Using the map in code](#using-the-map-in-code)
- [Coordinates](#coordinates)
- [Tests](#tests)
- [Planned: global EKF and lane planner](#planned-global-ekf-and-lane-planner)

---

## Setup

Runs on the UGV's Orange Pi 5 Plus. Needs only Python 3, OpenCV and NumPy (already installed for
`ugv_stereo`); no ROS needed for the receiver.

```bash
cd uav-ugv-crop-monitoring/ugv_navigation
python3 tests/test_map_receiver.py       # quick check that everything imports and works
```

The drone copies maps in over SSH as user `orangepi`, so the XU4's key must be accepted once
(on the XU4: `ssh-copy-id orangepi@192.168.4.1`, see
[`uav_field_mapping` Setup](../uav_field_mapping/README.md#setup)). Both computers must be on
the same Wi-Fi network: the UGV's access point (UGV at `192.168.4.1`) or the phone hotspot (use
the Orange Pi's hotspot address in `send_map.py --to` instead).

---

## Receiving the map

```bash
cd uav-ugv-crop-monitoring/ugv_navigation/scripts
python3 map_receiver.py --watch          # start before phase 1 ends; waits for maps
```

When the drone's `send_map.py` finishes, the receiver prints something like:

```
Map /home/orangepi/maps/incoming/field_map_20261205_102140
  frame takeoff_ned (origin: ekf), 53.4 x 48.8 m, 5 cm cells, built 2026-12-05 10:21:40
  crop 325 m^2, free 922 m^2, 9 beds, 8 lanes, priority: unhealthy first
  bed  #1  health  50%  centre N   12.0 E    8.7  30.1 m long
  ...
  lane L1  beside beds [4, 3]   from N   -0.6 E    1.9 to N   25.5 E   17.0  (0.5 m wide)
  -> /home/orangepi/maps/current now points to this map
```

Leave it running: each new map that arrives replaces the old one in `~/maps/current`. A package
without `READY`, or whose files don't match `MANIFEST.sha256`, is ignored with a message.

Other uses:

```bash
python3 map_receiver.py                          # load the newest map once and exit
python3 map_receiver.py --where 12.5,8.0         # also: what is at north 12.5 m, east 8.0 m?
python3 map_receiver.py --check ~/maps/current   # verify one package and print its summary
```

| Option | Default | Description |
|---|---|---|
| `--dir` | `~/maps/incoming` | where `send_map.py` delivers packages |
| `--current` | `~/maps/current` | link to the map in use (other programs load this) |
| `--watch` | off | keep waiting and switch to each new map |
| `--check` | — | only verify this package folder and print its summary |
| `--where N,E` | — | report crop / free / unknown and the nearest lane at this position |

If the summary ends with **`WARNING: map origin is 'arm'`** (or `start`), the survey was recorded
without `--origin ekf`. Phase 2 fixes would then be in a different frame: re-record the survey
with `--origin ekf`.

To look at the map, copy `~/maps/current/preview.png` to a laptop
(`scp orangepi@192.168.4.1:maps/current/preview.png .` from Command Prompt).

---

## Using the map in code

```python
import os, sys
sys.path.insert(0, os.path.expanduser("~/uav-ugv-crop-monitoring/ugv_navigation/scripts"))
from map_receiver import FieldMap

m = FieldMap.load(os.path.expanduser("~/maps/current"))   # raises ValueError if damaged
m.state(n, e)              # "crop" / "free" / "unknown"
m.bed_at(n, e)             # bed dict from map.json, or None
m.nearest_lane(n, e)       # (lane dict, distance from its centre line m, metres along it from end_a)
m.lanes_by_priority()      # lanes beside the priority beds first
m.ne_to_cell(n, e), m.cell_to_ne(r, c)
m.occupancy                # uint8 grid: 0 crop, 254 free, 205 unknown
m.layers["bed_id"]         # per-cell arrays from layers.npz
```

For ROS 2, `~/maps/current/map.yaml` loads directly in `nav2_map_server` (ENU: x = east,
y = north).

---

## Coordinates

Everything is **metres north and east of the drone's EKF origin**, the same frame as the UGV
position fixes the drone sends over ESP-NOW in phase 2 (when `ugv_localizer.py` runs with
`--origin ekf`). Full description of every file and field:
[`../uav_field_mapping/MAP_FORMAT.md`](../uav_field_mapping/MAP_FORMAT.md).

---

## Tests

```bash
python3 tests/test_map_receiver.py
```

Builds a map from a simulated survey (`uav_field_mapping/tests/sim_field.py`) with the real
`build_map.py`, delivers it like `send_map.py` does and checks: a half-delivered package
(no READY) is ignored, a complete one is found and verified, a changed file is refused, bed
centres read `crop` and lane centres `free`, the unhealthy bed is priority #1 with the top lane
beside it, the nearest lane is found, and `map.yaml` has the lower-left origin ROS expects.
No hardware needed. (Switching to a newer map with `--watch` is not covered by the test yet.)

---

## Planned: global EKF and lane planner

Not written yet. The intended design:

- **`global_ekf.py`**: state = UGV north, east, heading, speed in the map frame. Predict with the
  UGV's IMU yaw rate and commanded/estimated speed (no wheel encoders; optical flow later).
  Update with the drone's fixes from `espnow_monitor.py`'s output (about 5 Hz, sigma in each
  packet, 0.5–2 m absolute error from the drone's GPS). The plate looks the same front and back,
  so the fix's heading is ambiguous by 180°: pick the one nearer the IMU heading.
- **`lane_planner.py`**: take `m.lanes_by_priority()`, visit each lane end to end, and join lanes
  over the headlands (free cells outside the beds). Within a lane the existing stereo row
  follower ([`../ugv_corridor_following`](../ugv_corridor_following/)) keeps the UGV centred,
  because the map is only accurate to the drone's GPS error; the global pose decides which lane,
  which direction and when the lane has ended.

Until these exist, phase 2 is: the drone sends fixes, the UGV shows the map and the fixes, and
the row follower drives one lane at a time (see [`../MISSION.md`](../MISSION.md)).
