# Crop-row following: checklist

Every command in order, and exactly what you should see. If what you see doesn't match,
stop and look at **"If it doesn't match"** under that step. Background and explanations are in
[FIELD_GUIDE.md](FIELD_GUIDE.md).

Conventions: lines in `code` boxes are typed on the laptop, in an SSH terminal on the Pi.
Text after "You see" is what the Pi prints (times and numbers will differ).

---

## Part A: once, tonight (robot on a box, wheels off the ground)

### A1. Connect to the Pi

Laptop and Pi on the same Wi-Fi (or the phone hotspot). On the laptop, open a terminal:

```bash
ssh orangepi@orangepi-desktop.local
```

**You see:** a password prompt, then `orangepi@orangepi-desktop:~$`.

**If it doesn't match:** `Could not resolve hostname` → use the Pi's address instead (on a
monitor, run `hostname -I`, or look in the hotspot's connected devices): `ssh orangepi@<address>`.

### A2. Get the latest code

```bash
cd ~/uav-ugv-crop-monitoring && git pull
```

**You see:** `Already up to date.` (or a list of updated files).

### A3. Check the car's ESP has firmware V5 (nothing moves)

```bash
cd ~/uav-ugv-crop-monitoring/ugv_corridor_following
python3 scripts/row_drive.py --drive
```

**You see:**
```
Opening the ESP on /dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0 ...
ESP ready: forward throttle up to 1560 us, sessions up to 300 s
DRIVE. Throttle 1560 us, steering 1700 +- 200 us (direction +1).
Keys: g = go, any other key = STOP, q = quit.
IDLE: press g to drive | row not in view
```
Press **q**. **You see:** `Stopped and disconnected.`

**If it doesn't match:**
- `The ESP allows forward throttle up to 1550 us` → the ESP has the old firmware: upload V5 (FIELD_GUIDE.md, "Tonight" step 2, with the motor battery disconnected).
- `Wrong USB firmware/limits or wrong serial device` or `could not open port` → another program has the ESP open (close it), or the ESP's USB cable is loose.

### A4. Steering direction check

Motor battery **connected**, robot on the box, wheels free. The firmware keeps the throttle at
1500 (no drive) in this mode.

```bash
python3 scripts/row_drive.py --drive --check-steering
```

**You see** (one line at a time, each held for 1.5–2.5 s), **and the front wheels do this:**
```
  1700 us: the front wheels should now point centre     -> straight
  1900 us: the front wheels should now point LEFT       -> turned LEFT
  1700 us: the front wheels should now point centre     -> straight
  1500 us: the front wheels should now point RIGHT      -> turned RIGHT
  1700 us: the front wheels should now point centre     -> straight
If LEFT and RIGHT were swapped, run with --steer-direction -1 (and use it every time).
```
Left and right are as seen **from behind the robot, looking forward**.

**If it doesn't match:**
- Wheels turned RIGHT when it said LEFT → write down **`--steer-direction -1`** and add it to every `row_drive.py` command below.
- Wheels didn't move → steering servo power/plug; motor battery on?

### A5. Wheels-off-the-ground drive test

Still on the box. You need **two SSH terminals** (repeat A1 for the second).

**Terminal 1:**
```bash
cd ~/uav-ugv-crop-monitoring/ugv_corridor_following
ros2 launch launch/row_follow.launch.py camera_z:=0.45 camera_pitch_deg:=25
```

**You see** within ~10 s (among many other lines):
```
[foxglove_bridge]: Server listening on port 8765
[corridor_follower]: corridor follower listening on /points2; drive=False, speed=0.0 m/s
[camera.camera]: Device USB type: 3.2
[camera.camera]: Open profile: stream_type: Depth(0), Format: Z16, Width: 848, Height: 480, FPS: 6
[camera.camera]: RealSense Node Is Up!
```
then, every second or two, either
```
[corridor_follower]: no corridor estimate: no walls found
```
(nothing that looks like a row in view, normal on a desk) or
```
[corridor_follower]: offset +0.13 m, heading +1.3 deg, steer +0.04 rad/s (53 ms)
```
Leave terminal 1 running.

**If it doesn't match:**
- `Device USB type: 2.1` → the camera is on USB 2: move it to a **blue** USB 3 port, use a USB 3 cable, Ctrl+C and start again.
- `No RealSense devices were found` → camera unplugged: plug in, Ctrl+C, start again.
- `Package 'realsense2_camera' not found` → run `source ~/realsense_ws/install/local_setup.bash` and try again.

Put two raised things (boxes, bricks, books) in front of the camera, ~0.8 m apart and ~1 m
ahead, so it sees a "furrow" between them.

**Terminal 2** (add `--steer-direction -1` if A4 said so):
```bash
cd ~/uav-ugv-crop-monitoring/ugv_corridor_following
python3 scripts/row_drive.py --drive
```

**You see:** the same first four lines as in A3, then a status line that updates twice a second:
```
IDLE: press g to drive | row IN VIEW
```
(`row not in view` → move the boxes until it says `IN VIEW`.)

Press **g**. **You see:**
```
>>> GO: driving
DRIVING   0.3 s | throttle 1560 | steer +0.07 -> 1714 us | row offset +0.15 m, heading -5.4 deg
```
**and the wheels spin and steer.** Now test every stop. After each one, press **g** to go again.

| Do this | You see | Wheels |
|---|---|---|
| press **space** (any key except g) | `### STOPPED: stopped by key press` | stop at once, straighten |
| press **g**, then cover the camera with your hand | `### STOPPED: row lost: no valid estimate for 1 s` | stop within ~1 s |
| press **g**, then press **Ctrl+C in terminal 1** | `### STOPPED: no data from the row follower for 1 s (camera or follower stopped)` | stop within ~1 s |
| (restart terminal 1 with the same command; wait for `RealSense Node Is Up!`) | | |
| press **g**, then **q** | `Stopped and disconnected.` | stop at once |

Note **how fast the wheels spin at 1560**. Too fast for a first run → use `--throttle 1555` in the
field.

**If it doesn't match:**
- `>>> not starting: no row in view: the follower has no valid estimate` → the follower doesn't see two sides; move the boxes, check terminal 1 shows `offset ...` lines.
- Wheels don't spin at 1560 → motor battery, ESC switched on/armed; 1560 may be inside the ESC's dead band on this car.
- Wheels steer the wrong way for the side they should correct → `--steer-direction` is wrong (A4).

Finish: **q** in terminal 2, **Ctrl+C** in terminal 1.

---

## Part B: in the field

### B1. Power up

1. Car battery in, ESC on.
2. Pi powered from the power bank with a short, thick USB-C cable.
3. RealSense in a **blue USB 3** port on the Pi.
4. Don't use the Pi's desktop or open apps on it (it can brown out on the power bank).

### B2. Connect

Laptop on the phone hotspot (the Pi joins it automatically if it has before). Open **two**
terminals and in each:

```bash
ssh orangepi@orangepi-desktop.local
```

**You see:** `orangepi@orangepi-desktop:~$`. (If not: see A1.)

### B3. Measure the camera

Measure the camera lens's **height above the furrow floor** (metres) and how many **degrees it
tilts down**. Roughly is fine. Put your numbers in place of `0.45` and `25` below.

### B4. Terminal 1: camera and row follower

```bash
cd ~/uav-ugv-crop-monitoring/ugv_corridor_following
ros2 launch launch/row_follow.launch.py camera_z:=0.45 camera_pitch_deg:=25
```

**You see:** as in A5: `Device USB type: 3.2`, `RealSense Node Is Up!`, then with the robot in a
furrow, lines like
```
[corridor_follower]: offset -0.04 m, heading +2.0 deg, steer +0.01 rad/s (55 ms)
```
**Offset** should be small (within ±0.1 m) when the robot is in the middle of the furrow, and
**heading** small when it points along the row.

**If it doesn't match:**
- Keeps saying `no walls found` in a furrow → ridges lower than 6 cm: in any terminal, `ros2 param set /corridor_follower wall_min_height 0.04`; sides more than 1.5 m apart: `ros2 param set /corridor_follower wall_max_lateral 2.0`.
- `one wall and no width yet` → it sees only one side: centre the robot so it sees both.

### B5. Foxglove (optional, recommended)

On the laptop, Foxglove → Open connection → `ws://orangepi-desktop.local:8765`.
Add an Image panel with **`/corridor/debug_image`**. **You see** a top-down view with two lines
along the ridges and the robot's position between them.

### B6. Place the robot

In the furrow, roughly centred, pointing along the row. Someone stands next to it, ready to pick
it up or switch it off.

### B7. Terminal 2: drive

(add `--steer-direction -1` if A4 said so; `--throttle 1555` if 1560 was too fast)
```bash
cd ~/uav-ugv-crop-monitoring/ugv_corridor_following
python3 scripts/row_drive.py --drive
```

**You see:**
```
ESP ready: forward throttle up to 1560 us, sessions up to 300 s
...
IDLE: press g to drive | row IN VIEW
```

### B8. Go

Press **g**. **You see** `>>> GO: driving` and the status line counting up:
```
DRIVING   4.2 s | throttle 1560 | steer -0.12 -> 1676 us | row offset -0.06 m, heading +1.8 deg
```
The robot drives forward and steers to stay between the ridges.

### B9. Stop

**Press space** (any key except g). **You see** `### STOPPED: stopped by key press`. The car coasts
to a halt (neutral is not a brake).

It also stops **by itself**, and prints why:

| You see | Why |
|---|---|
| `### STOPPED: row lost: no valid estimate for 1 s` | end of the row, a gap, or it lost the ridges |
| `### STOPPED: no data from the row follower for 1 s (camera or follower stopped)` | terminal 1 stopped or the camera dropped out |
| `### STOPPED: steering at full lock for 3 s` | it was turning hard for 3 s: not following anything sensible |
| `### STOPPED: run time limit (60 s)` | 60 s of driving (`--max-run 120` for longer) |
| `### STOPPED: ESP link error: ...` | USB to the ESP failed: check the cable |
| `### STOPPED: stop requested on /row_drive/stop` | someone sent the remote stop |
| (nothing: terminal froze, SSH dropped) | the car stops by itself within 0.25 s (ESP watchdog) or at once (SSH drop) |

### B10. Again

Put it back in a furrow, check `row IN VIEW`, press **g**.

### B11. Finish

Terminal 2: **q** → `Stopped and disconnected.`
Terminal 1: **Ctrl+C**.
Then switch off the car, then the Pi (`sudo poweroff`, or unplug once the terminals are closed).

---

## Emergency stops, from fastest to slowest

1. **Pick it up / switch the car off.**
2. **Press any key** in terminal 2 (space).
3. **Close terminal 2**, or turn off the laptop's Wi-Fi: the SSH connection drops and it stops.
4. From any other terminal: `ros2 topic pub --once /row_drive/stop std_msgs/msg/Empty`
5. If the Pi crashes or the program freezes, the ESP stops the car by itself within 0.25 s.

**Never** run `row_drive.py` inside `tmux`, `screen` or with `nohup`: then losing the connection
wouldn't stop it.

---

## Tuning while it runs (any terminal)

| Problem | Command |
|---|---|
| weaves left and right | `ros2 param set /corridor_follower k_offset 0.6` and `ros2 param set /corridor_follower k_heading 1.0` |
| reacts too slowly, drifts | `ros2 param set /corridor_follower k_offset 1.5` and `ros2 param set /corridor_follower k_heading 2.0` |
| cuts bends | `ros2 param set /corridor_follower wall_max_forward 1.5` |
| doesn't see low ridges | `ros2 param set /corridor_follower wall_min_height 0.04` |
| mistakes bumps for ridges | `ros2 param set /corridor_follower wall_min_height 0.08` |
| stops at gaps in the crop | restart terminal 2 with `--lost 2` |
| too fast / steering too strong | restart terminal 2 with `--throttle 1555` / `--steer-range 150` |
