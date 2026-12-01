# UGV corridor following

Keeps the UGV centred between two walls using the stereo point cloud from
[`ugv_stereo`](../ugv_stereo/). It's a rehearsal for following furrows between crop rows:
the same problem, with walls instead of raised ridges.

```
ugv_stereo ─▶ /points2 ─▶ corridor_follower.py ─▶ /corridor/steering, /corridor/cmd_vel
                              │                           (to the car's controller)
                              ├─▶ /corridor/state        (offset, heading, wall distances)
                              └─▶ /corridor/debug_image  (top-down view)
```

**Taking it to the field to follow crop rows: see [FIELD_CHECKLIST.md](FIELD_CHECKLIST.md) (every command and what you should see) and [FIELD_GUIDE.md](FIELD_GUIDE.md)** (what to
switch on, the commands, how it drives the car, and the failsafes). In short:
`ros2 launch launch/row_follow.launch.py camera_z:=... camera_pitch_deg:=...` (15 Hz depth + row
follower with `config/row_params.yaml`) and `python3 scripts/row_drive.py --drive` (drives the
car through the ESP8266; `g` = go, any key = stop).

- [Setup](#setup)
- [Running](#running)
- [Testing on the robot](#testing-on-the-robot)
- [Driving the car](#driving-the-car)
- [Parameters](#parameters)
- [Tests](#tests)
- [How it works](#how-it-works)
- [Limitations and findings](#limitations-and-findings)

---

## Setup

Needs the stereo pipeline from [`ugv_stereo`](../ugv_stereo/) running, which publishes
`/points2`, and nothing else beyond what that section installs (ROS 2 Humble, `cv_bridge`,
NumPy, OpenCV).

All commands below are run from this folder (`uav-ugv-crop-monitoring/ugv_corridor_following`).

Set your camera mounting in `config/corridor_params.yaml`: **`camera_height`** (lens above
the floor, in metres) and **`camera_pitch_deg`** (how far the cameras tilt down). These are
used to find the floor, and as a fallback when the floor can't be seen.

---

## Running

```bash
# 1-2. the stereo pipeline (see ugv_stereo/README.md)
python3 ../ugv_stereo/scripts/stereo_capture.py
python3 ../ugv_stereo/scripts/stereo_depth.py --ros-args --params-file ../ugv_stereo/config/stereo_depth.yaml

# 3. the corridor follower
python3 scripts/corridor_follower.py --ros-args --params-file config/corridor_params.yaml
```

It logs a line about once a second:

```
offset -0.20 m, heading -5.0 deg, steer -0.26 rad/s (22 ms)
```

**Driving is off by default.** `/corridor/cmd_vel` stays at zero until you set `drive` to `true`.

### Viewing what it sees

| What | Command |
|---|---|
| Top-down view | `ros2 run rqt_image_view rqt_image_view` → `/corridor/debug_image` (or an Image panel in Foxglove) |
| Numbers | `ros2 topic echo /corridor/state` |
| Steering output | `ros2 topic echo /corridor/steering` |

In the top-down view the robot is at the bottom centre, looking up the image:

| Colour | Meaning |
|---|---|
| Green dots | floor |
| Orange / blue dots | points used for the left / right wall |
| Grey dots | everything else |
| Red lines | fitted walls |
| Yellow line | estimated corridor centre |
| White arrow | the robot |
| Green arrow | steering direction |

### Outputs

| Topic | Type | Content |
|---|---|---|
| `/corridor/steering` | `std_msgs/Float32` | steering from −1 (full right) to +1 (full left); 0 when there's no estimate |
| `/corridor/cmd_vel` | `geometry_msgs/Twist` | `linear.x` = `speed`, `angular.z` = steering in rad/s (+ = left); all zero unless `drive` is true |
| `/corridor/state` | `std_msgs/Float32MultiArray` | `[valid, offset_m, heading_deg, left_wall_m, right_wall_m, width_m, angular_rad_s]`, NaN where unknown |
| `/corridor/debug_image` | `sensor_msgs/Image` | top-down view, only drawn when something is watching |

If no valid estimate arrives for `timeout` seconds (0.5 by default), both `/corridor/cmd_vel`
and `/corridor/steering` drop to zero.

---

## Testing on the robot

Check that each step works before moving to the next.

1. **Signs, with the wheels off the ground or the car stationary.** In the corridor, watch
   `/corridor/state` and the debug image:
   - Slide the robot towards the **left** wall: `offset` should go **negative** and the
     steering arrow should point **right**.
   - Turn the robot to face the **left** wall: `heading` should go **negative** (steer right).
   - Do the same towards the right: the signs should flip.
2. **Width.** Start roughly centred, so both walls are visible. `width_m` should match the
   real corridor width within a few centimetres. If it's off by a few percent, check
   `--square` in the stereo calibration.
3. **Driving, at low speed, with someone ready to stop the car.**
   `ros2 param set /corridor_follower speed 0.2`, then `ros2 param set /corridor_follower drive true`.
   Set `drive` back to `false` to stop.
4. **Tune the gains.** If the robot is slow to return to the centre, raise `k_offset`. If it
   weaves from side to side, lower `k_offset`, or lower `smoothing` (e.g. 0.3) to average over
   more frames. If it points away from the corridor direction, raise `k_heading`. Change one
   at a time.

---

## Driving the car

`scripts/row_drive.py` is the bridge described below, with failsafes; see
[FIELD_GUIDE.md](FIELD_GUIDE.md). It needs the car's ESP to run firmware UGV_SERIAL_V5 or newer
(V8 for throttle up to 1650 us).
When running `corridor_follower.py` by hand rather than through a launch file, set
`OPENBLAS_NUM_THREADS=1` first: otherwise NumPy spreads its maths over all cores and the
follower used 545% CPU (35% with one thread, and faster).

The rest of this section is the original note. On this robot, steering and throttle go
through the ESP8266's serial protocol in
[`ugv_pose_estimation/ugv/pose_receiver`](../ugv_pose_estimation/ugv/pose_receiver/)
(ARM / CMD / STOP, session tokens and a 250 ms command watchdog). A small bridge is needed
that reads `/corridor/steering` and sends it as steering commands over that protocol.

That protocol documents driving steering of **1400–1900 µs with centre 1700 µs**. A mapping
from `/corridor/steering` (−1 to +1) would be, for example, `1700 + 200 × steering`, clipped
to 1400–1900 µs. **Check which direction is left on your servo first**; if it's reversed,
use `1700 − 200 × steering`. Make the bridge stop the car whenever `/corridor/steering`
stops updating, as well as relying on the ESP's own watchdog.

---

## Parameters

All can be set in `config/corridor_params.yaml` or changed while running with
`ros2 param set /corridor_follower <name> <value>`. Decimal parameters must be given as
decimals (`1.0`, not `1`).

### Camera mounting

| Parameter | Default | Description |
|---|---|---|
| `camera_height` | `0.30` | m, lens above the floor; fallback when the floor isn't found |
| `camera_pitch_deg` | `0.0` | degrees the cameras tilt down; used to find the floor and as a fallback |
| `cloud_topic` | `/points2` | input point cloud (set at startup) |

### Floor

| Parameter | Default | Description |
|---|---|---|
| `floor_min_forward` / `floor_max_forward` | `0.4` / `3.0` | m ahead to search for the floor |
| `floor_tolerance` | `0.03` | m, how far a point may be from the floor plane |
| `floor_max_tilt_deg` | `25.0` | reject planes tilted more than this from the expected floor (stops a wall being taken as the floor) |
| `floor_min_inliers` | `300` | points needed to accept a floor |

### Walls

| Parameter | Default | Description |
|---|---|---|
| `wall_min_height` / `wall_max_height` | `0.20` / `1.50` | m above the floor; points outside this band are ignored (removes floor points and reflections below a shiny floor) |
| `wall_min_forward` / `wall_max_forward` | `0.5` / `3.0` | m ahead; stereo is unreliable closer than 0.5 m and noisy beyond 3 m |
| `wall_min_lateral` / `wall_max_lateral` | `0.15` / `2.5` | m to each side |
| `wall_tolerance` | `0.05` | m, how far a point may be from the wall line |
| `wall_min_inliers` | `60` | points needed to accept a wall |
| `wall_min_extent` | `0.8` | m of wall that must be visible along the corridor, for a reliable angle |
| `wall_max_angle_deg` | `40.0` | reject wall lines at more than this angle to the robot |
| `ransac_iterations` | `150` | line and plane fitting attempts per frame |
| `max_points` | `20000` | the cloud is randomly thinned to this many points, for speed |

### Steering and driving

| Parameter | Default | Description |
|---|---|---|
| `k_offset` | `1.0` | rad/s of steering per metre off-centre |
| `k_heading` | `1.5` | rad/s of steering per radian turned away from the corridor direction |
| `max_angular` | `1.0` | rad/s limit; also scales `/corridor/steering` to −1…+1 |
| `smoothing` | `0.5` | weight of the newest frame in the running average (1 = no smoothing) |
| `drive` | `false` | publish speed and steering on `/corridor/cmd_vel` |
| `speed` | `0.3` | m/s forward when `drive` is true |
| `timeout` | `0.5` | s without a valid estimate before everything drops to zero |

---

## Tests

```bash
python3 tests/test_corridor_geometry.py
```

Builds simulated corridors as the stereo camera would see them (walls, floor, depth noise
that grows with distance, stray points, reflections below a shiny floor), with the robot
off-centre and turned by known amounts, and checks the estimates. Current results:
offsets within ~1 cm and headings within ~0.2°, including the shiny-floor, no-floor and
one-wall cases. It also checks the steering signs. No ROS or cameras needed.

---

## How it works

1. **Floor.** A plane is fitted to the points below the camera (RANSAC), accepting only
   planes close to the expected floor angle. The floor gives the ground-aligned frame
   (forward, left, height), so the robot pitching and rolling doesn't tilt the result. If
   no floor is found, `camera_height` and `camera_pitch_deg` are used instead.
2. **Wall points.** Points between `wall_min_height` and `wall_max_height` above the floor,
   0.5–3 m ahead, are kept and split into left and right of the robot. The height band
   removes the floor and any reflections below it.
3. **Wall lines.** A straight line is fitted to each side, seen from above, with RANSAC, so
   people, doors and posters on the wall don't pull it off.
4. **Offset and heading.**
   - **Offset** is how far the corridor centre is from the robot, sideways (+ = centre is to the left).
   - **Heading** is the angle between the robot and the walls (+ = corridor runs to the left).

   With both walls visible, the offset is midway between them and the width is remembered.
   With one wall, the remembered width is used. With neither, or one wall and no width yet,
   there's no estimate and the robot stops.
5. **Steering.** `angular = k_offset × offset + k_heading × heading`, smoothed over frames
   and limited to `max_angular`.

---

## Limitations and findings

- **Narrow field of view.** The C920s see about 56° across. When the robot is turned more
  than about 10°, the near part of one wall leaves the view, so the estimate continues from
  the other wall plus the remembered width. **Start the robot roughly centred and pointing
  down the corridor**, so it can learn the width; with one wall visible and no width yet,
  it won't steer.
- **Plain walls.** Large plain panels give few stereo matches. The line fit only needs a
  scatter of points along each wall, so posters, edges and door frames are usually enough.
  Check the debug image if a wall isn't found.
- **Shiny floors.** Reflections appear as points below the floor. The height band removes
  them; in the simulated test they shifted the offset by about 1 cm.
- **Not yet run on the real robot.** Tested on simulated corridors and with a simulated ROS
  node only. Expect to tune `camera_height`, `camera_pitch_deg` and the gains on the robot.
- **No IMU yet.** Steering is updated at the stereo frame rate. Adding the WHEELTEC N100's
  yaw rate (damping the steering between frames) would reduce weaving.

### For the furrow follower

This is a starting point for following furrows. The main change is the height band: ridges are only
~15–25 cm high, so the "walls" become the raised ground on each side of the furrow
(`wall_min_height` around 0.05–0.08 m, `wall_max_height` around 0.4 m), and the furrow
floor is the lowest band between them. Sloped ridge sides and uneven soil will need testing
on field recordings.
