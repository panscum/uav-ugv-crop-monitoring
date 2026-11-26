# Crop-row following: field guide

Everything needed to take the robot out and have it drive along a crop row by itself:
what to switch on, which commands to run, how it controls the car, and how it stops.

**Just the steps, with exactly what you should see at each one: [FIELD_CHECKLIST.md](FIELD_CHECKLIST.md).**

- [What runs](#what-runs)
- [How it controls the car](#how-it-controls-the-car)
- [Failsafes: how it stops](#failsafes-how-it-stops)
- [Tonight, before the field](#tonight-before-the-field)
- [In the field, step by step](#in-the-field-step-by-step)
- [Adjusting it in the field](#adjusting-it-in-the-field)
- [Troubleshooting](#troubleshooting)
- [Command reference](#command-reference)

---

## What runs

```
RealSense D435i ─▶ realsense2_camera ─▶ /points2 ─▶ corridor_follower.py ─▶ /corridor/state
 (depth, 6 Hz)      (low power)          (point      (finds the furrow floor     (valid, offset,
                                          cloud)       and the raised sides,      heading, steering)
                                                       6 estimates a second)            │
                                                                                         ▼
                        car ◀── ESP8266 ◀── USB serial, 20 commands/s ◀── row_drive.py (your terminal:
                    (ESC + steering servo)  (throttle, steering)            g = go, any key = STOP)
```

Two terminals on the Pi, both opened over SSH from the laptop:

| Terminal | Command | What it does |
|---|---|---|
| 1 | `ros2 launch launch/row_follow.launch.py ...` | camera, depth, row follower, remote view, Foxglove bridge. Never moves the car. |
| 2 | `python3 scripts/row_drive.py --drive` | the only thing that drives the car. Its keyboard is the controls. |

Foxglove on the laptop (`ws://<pi-ip>:8765`) shows what the robot sees: `/remote/disparity/compressed`
(depth), `/remote/points` (3D), `/corridor/debug_image` (top-down view of the furrow and the
two side lines it found), `/row_drive/status`.

---

## How it controls the car

**The row follower** (`corridor_follower.py`, settings in `config/row_params.yaml`), for every
depth frame:
1. finds the furrow floor (a plane fit, every frame, so the robot pitching and rolling doesn't matter);
2. takes the points 6–60 cm above that floor and 0.4–2.0 m ahead as the raised sides;
3. fits a line to each side and works out **offset** (how far the robot is from the middle,
   + = the middle is to its left) and **heading** (how far it's turned from the row, + = the
   row turns left);
4. computes a turn rate: `angular = 1.0 × offset + 1.5 × heading` (rad/s, + = turn left),
   limited to ±1.0, and publishes it on `/corridor/state` with a "valid" flag.

**The driver** (`row_drive.py`) turns that into what the ESP8266 understands, 20 times a second:

| | Value | Notes |
|---|---|---|
| Throttle | **1560 µs** while driving, 1500 µs = stop (neutral) | fixed: there is no speed sensor, so speed isn't regulated. It depends on the ground, slope and battery. `--throttle 1550`–`1560` |
| Steering | `1700 + 200 × (angular / 1.0)` µs, clipped to 1500–1900 | 1700 = straight. `--steer-range` sets the 200, `--steer-direction -1` flips left/right |

It talks to the ESP with the existing USB protocol (`ugv_pose_estimation/ugv/pose_receiver`):
`ARM <ms>` opens a driving session with a random session token, then
`CMD <id> <token> <seq> <throttle_us> <steering_us>` 20 times a second, then `STOP`. The ESP
checks every command (token, increasing sequence number, limits) and goes neutral on anything wrong.

**Firmware.** The car's ESP must run **UGV_SERIAL_V5** (this repository). V5 differs from the
V4 that was on the car only in two limits: forward throttle may be 1550–1560 µs (V4: 1550 only),
and a driving session may last up to 5 minutes (V4: 10 s). Everything else (the 250 ms
watchdog, tokens, sequence numbers, steering limits 1400–1900, STOP) is unchanged. With V4 on
the board, `row_drive.py --drive` refuses to start and says so.

---

## Failsafes: how it stops

Every stop puts the throttle to **1500 µs (neutral)** and the steering to **centre**. Neutral is
not a brake: **the car coasts** to a halt, further when it's heavier or going downhill. After
any stop it stays stopped until you press `g` again.

| Failsafe | Triggers when | Reaction time |
|---|---|---|
| **Any key** in the `row_drive` terminal (except `g`) | you press it | at once (next command, ≤ 50 ms) |
| `q`, Ctrl+C, closing the terminal | you do it | at once; STOP is sent twice |
| **SSH connection lost** / laptop Wi-Fi drops | the terminal hangs up | at once (STOP) |
| **ESP watchdog** (in the car's firmware) | no valid command for 250 ms: `row_drive.py` crashed or froze, the Pi crashed or browned out, USB unplugged | 250 ms |
| **Row lost** | no valid row estimate for 1 s (`--lost`) | 1 s |
| **Camera/follower silent** | no message from the follower for 1 s (`--stale`): camera unplugged, follower crashed | 1 s |
| **Steering at full lock** | steering stuck at full left or right for 3 s (`--saturation`): it's not following anything sensible | 3 s |
| **Run time limit** | 60 s of driving (`--max-run`); the ESP session itself also ends 2 s later | 60 s |
| **ESP session limit** | firmware maximum 5 minutes | 5 min |
| **Remote stop** | `ros2 topic pub --once /row_drive/stop std_msgs/msg/Empty` from any terminal | at once |
| `g` refused | there's no valid row estimate right now | (won't start) |

Two important rules:
- **Run `row_drive.py` directly in the SSH terminal**, not inside `tmux`, `screen` or `nohup`.
  That's what makes a dropped connection stop the car; inside tmux it would keep going until a
  failsafe above stops it.
- **Have a person walking next to the robot** who can pick it up or switch it off. Find out
  beforehand what your ESC does when its signal stops altogether (if the Pi browns out, the ESP
  loses USB power too): most go neutral, but check yours.

---

## Tonight, before the field

### 1. Get the code onto the Pi

```bash
cd ~/uav-ugv-crop-monitoring && git pull
```

### 2. Upload firmware UGV_SERIAL_V5 to the car's ESP8266

**Disconnect the motor/ESC battery first.** The ESP stays connected to the Pi by USB.
Close anything else using the ESP (row_drive.py, espnow_monitor.py, Arduino Serial Monitor).

```bash
cd ~/uav-ugv-crop-monitoring/ugv_pose_estimation/ugv/pose_receiver
arduino-cli compile --fqbn esp8266:esp8266:nodemcuv2 ugv_test/firmware/straight_test
arduino-cli upload --fqbn esp8266:esp8266:nodemcuv2 --port /dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0 ugv_test/firmware/straight_test
```

Check it (reads only, moves nothing): it should print `ESP ready: forward throttle up to 1560 us, sessions up to 300 s`:

```bash
cd ~/uav-ugv-crop-monitoring/ugv_corridor_following
python3 scripts/row_drive.py --drive      # then press q
```

(Other tools that check for the old V4 limits, e.g. a `heading_hold.py` from another project,
will refuse a V5 board. Re-upload V4 for those.)

### 3. Check the steering direction (wheels off the ground)

Put the robot on a box so the wheels are free, motor battery connected:

```bash
python3 scripts/row_drive.py --drive --check-steering
```

The firmware locks the throttle at 1500 in this mode. It turns the front wheels **LEFT**, then
**RIGHT**, telling you which it should be. If they were the other way round, add
`--steer-direction -1` to every `row_drive.py` command from now on.

### 4. Wheels-off-the-ground drive test

Still on the box. Terminal 1:

```bash
cd ~/uav-ugv-crop-monitoring/ugv_corridor_following
ros2 launch launch/row_follow.launch.py camera_z:=0.45 camera_pitch_deg:=25
```

Terminal 2:

```bash
cd ~/uav-ugv-crop-monitoring/ugv_corridor_following
python3 scripts/row_drive.py --drive
```

Point the camera at something with two raised sides (two boxes, two lines of bricks on the
floor). When the status line says `row IN VIEW`, press `g`: the wheels spin at 1560 and steer.
Then try each stop: any key; `g` then cover the camera (row lost, 1 s); `g` then Ctrl+C in
terminal 1 (follower silent, 1 s); `g` then `q`. **Note how fast the wheels spin at 1560.** If it
looks too fast for a first run, use `--throttle 1555`.

### 5. Floor test (if there's room)

Two lines of bricks or planks ~10 cm high, ~0.8–1 m apart, a few metres long, with a gentle
bend. Same two commands, robot on the floor between them, someone walking alongside.

### 6. Pack

Charged power bank and car battery, short thick USB-C cable for the Pi, laptop charged, a box
to put the robot on, tape measure.

---

## In the field, step by step

1. **Power** the Pi from the power bank and the car from its battery. Plug the RealSense into
   the Pi's **blue USB 3** port (`rs-enumerate-devices | grep "Usb Type"` must say 3.2). Don't open
   the desktop or other apps on the Pi: on the power bank they can brown it out.
2. **Connect** the laptop to the same Wi-Fi as the Pi (the phone hotspot) and open two SSH
   terminals (VS Code Remote-SSH works).
3. **Measure the camera**: height of the lens above the furrow floor (m) and how far it tilts
   down (degrees). Roughly is fine (±5 cm, ±5°); the follower finds the floor itself.
4. **Terminal 1**, start the camera and row follower:
   ```bash
   cd ~/uav-ugv-crop-monitoring/ugv_corridor_following
   ros2 launch launch/row_follow.launch.py camera_z:=0.45 camera_pitch_deg:=25
   ```
   Look for `Device USB type: 3.2` and, once per second, lines like
   `corridor_follower: offset +0.05 m, heading -2.1 deg, steer ... (54 ms)`.
5. **Foxglove** on the laptop: `ws://<pi-ip>:8765`. Open `/corridor/debug_image`: you should
   see the two side lines along the ridges.
6. **Place the robot** in the furrow, roughly centred and pointing along the row.
7. **Terminal 2**, start the driver:
   ```bash
   cd ~/uav-ugv-crop-monitoring/ugv_corridor_following
   python3 scripts/row_drive.py --drive
   ```
   (add `--steer-direction -1` if the steering check said so). Wait for `row IN VIEW`.
8. **Press `g`.** It drives and steers; the status line shows time, steering and the row offset.
9. **To stop: press any key** (space is easiest). It also stops by itself when the row ends
   (row lost), after 60 s, or on any failsafe above.
10. To go again, put it back and press `g`. To finish: `q` in terminal 2, Ctrl+C in terminal 1.

To record a run for tuning later, in a third terminal: `bash ~/uav-ugv-crop-monitoring/ugv_stereo/scripts/record.sh`
(Ctrl+C to stop).

---

## Adjusting it in the field

Row follower settings can be changed **while it runs**, from any terminal:

```bash
ros2 param set /corridor_follower wall_min_height 0.08
```

| You see | Change |
|---|---|
| `row not in view` / `no walls found` although it's in a furrow | ridges lower than 6 cm: `wall_min_height 0.04`; sides further apart than 1.5 m: `wall_max_lateral 2.0`; only short stretches visible: `wall_min_extent 0.3` |
| it treats bumps in the furrow floor as sides | `wall_min_height 0.08` (or higher) |
| it weaves left-right | lower the gains: `k_offset 0.6`, `k_heading 1.0`; or more smoothing: `smoothing 0.3` |
| it reacts too slowly, drifts to one side | raise the gains: `k_offset 1.5`, `k_heading 2.0` |
| it cuts bends | shorter look-ahead: `wall_max_forward 1.5` |
| it's too fast / too slow | `row_drive.py --throttle 1555` / `1560` (1550–1560 only) |
| steering too strong / too weak overall | `row_drive.py --steer-range 150` / `200` (max 200) |
| it stops after 60 s | `row_drive.py --max-run 120` (firmware max 300) |
| it stops when briefly losing the row (gaps in the crop) | `row_drive.py --lost 2` |

To keep a change for next time, edit `config/row_params.yaml`.

---

## Troubleshooting

| Problem | Cause and fix |
|---|---|
| `row_drive.py`: `The ESP allows forward throttle up to 1550 us` | the ESP still has V4: upload V5 (tonight, step 2) |
| `Wrong USB firmware/limits or wrong serial device` | wrong port, or another program has the ESP open: close it; check `ls -l /dev/serial/by-id/` |
| `ESP already active; STOP required` | a previous session is still open: wait a second (the ESP's 250 ms watchdog ends it) and try again; if it persists, unplug and replug the ESP's USB |
| `ESP link error: ...` while driving | USB cable/port problem or the ESP reset: it stopped; check the cable, press `g` again |
| `not starting: no row in view` | the follower has no valid estimate: see the first rows of the table above; look at `/corridor/debug_image` |
| `no data from the row follower` | terminal 1 isn't running, or the camera dropped: check terminal 1 |
| terminal 1: no `Device USB type: 3.2` | the RealSense is on USB 2 or not found: blue port, USB 3 cable, replug |
| The Pi crashes / restarts | power: close the desktop and other apps; keep `low_power` on (default); short thick cable |
| Wheels steer the wrong way | `--steer-direction -1` |
| Wheels don't spin at 1560 | ESC not armed/calibrated, motor battery off, or 1560 is inside the ESC's dead band on this car |

---

## Command reference

```bash
# terminal 1: camera + row follower (never drives)
cd ~/uav-ugv-crop-monitoring/ugv_corridor_following
ros2 launch launch/row_follow.launch.py camera_z:=0.45 camera_pitch_deg:=25
#   options: low_power:=false (15 Hz depth, more power), foxglove:=false, row_params:=<file>

# terminal 2: the driver (g = go, any key = STOP, q = quit)
python3 scripts/row_drive.py                    # dry run: shows what it would send
python3 scripts/row_drive.py --drive            # drive
python3 scripts/row_drive.py --drive --check-steering
#   options: --throttle 1550..1560  --steer-range 200  --steer-direction 1|-1
#            --max-run 60  --lost 1  --stale 1  --saturation 3

# from anywhere
ros2 topic pub --once /row_drive/stop std_msgs/msg/Empty     # remote stop
ros2 param set /corridor_follower <name> <value>             # tune while running
ros2 topic echo /row_drive/status                            # what the driver is doing
```
