# Crop-row following: checklist

**A straw furrow between green beds needs the other follower: see [FIELD_STRAW.md](FIELD_STRAW.md).**

Do the parts in order and **don't skip to driving**. If something doesn't match "You see", stop there.
Why things are the way they are: [FIELD_GUIDE.md](FIELD_GUIDE.md).

On 29 Nov 2026 the first drives steered the wrong way into a wall. The causes are fixed and checked
against that recording and in simulation, but **the fixed version has not driven the car yet**.

## 1. Start (two SSH terminals on the Pi)

```bash
ssh orangepi@orangepi-desktop.local
cd ~/uav-ugv-crop-monitoring && git pull && cd ugv_corridor_following
```

Terminal 1, with YOUR camera height (m) and tilt (degrees down):

```bash
# indoor corridor with walls
ros2 launch launch/row_follow.launch.py camera_z:=0.185 camera_pitch_deg:=11.5 row_params:=config/corridor_params.yaml
# crop row (raised sides 6-60 cm)
ros2 launch launch/row_follow.launch.py camera_z:=0.185 camera_pitch_deg:=11.5
```
**You see** `Device USB type: 3.2`, `RealSense Node Is Up!`, then `offset ... heading ...` lines.
USB type 2.1: move the camera to a blue port. Battery weak: add `depth:=low`. Want colour: `depth:=colour`.

The driver prints a NOTE if the car's ESP still has V5 (right steering limited to 1900): upload V6
(`ugv_pose_estimation/ugv/pose_receiver/README.md`, motor battery disconnected).

## 2. Steering direction (on a box, wheels free, motor battery on)

```bash
python3 scripts/row_drive.py --drive --check-steering
```
**You see, and the front wheels do:** `1750 STRAIGHT`, `1500 LEFT`, `1750 STRAIGHT`, `2000 RIGHT`, `1750 STRAIGHT`
(left and right seen from behind). The motors don't run.
- LEFT and RIGHT swapped: **do not drive.** Repeat with `--steer-direction 1`, and use that on every command.
- STRAIGHT not straight: repeat with e.g. `--centre 1730`; a larger pulse turns right. Use it on every command.

## 3. Gyro (robot held still, then turned by hand)

```bash
python3 scripts/row_drive.py
```
(a dry run: nothing is sent to the car). **You see** `IDLE ... row IN VIEW | gyro +0`. Turn the robot by
hand to the **left**: the gyro number goes **positive**; to the right, **negative**. If not, stop: don't drive.
`NO GYRO`: hold it still for 2 s. Press **q**.

## 4. Stops (on the box)

```bash
python3 scripts/row_drive.py --drive --max-run 5
```
Press **g**, then check each stop: **space**; covering the camera (within about 1 s); closing the terminal.
The wheels should stop each time. On the box it may also stop with "turning AGAINST the steering" or at a
time limit: that's fine here.

## 5. First ground run: 3 seconds

Robot on the floor, **centred**, pointing along the row, 5 m or more clear ahead, someone walking next to it
with a hand ready to lift it.

```bash
python3 scripts/row_drive.py --drive --throttle 1550 --max-run 3
```
Press **g**. Watch which way it corrects: if it starts 10 cm left of centre it should steer **right**.
Then 5 s, then 10 s (`--max-run 10` is the default). Only raise the throttle if it doesn't move, 10 us at a time.
The firmware (V8) allows up to 1650, but on hard ground 1560 is already fast.

## 6. Every run

`g` = go, **any other key = STOP** (it coasts: there is no brake). It refuses to start unless both sides are in
view, it is within 15 degrees of the row and 0.6 m of the centre, and the gyro is running.

| It prints | Why |
|---|---|
| `turning AGAINST the steering` | reversed steering, wheels jammed, or it hit something. **Go back to step 2.** |
| `row lost` | no believable estimate for 0.6 s (end of the row, gap, or jumps that were rejected) |
| `only one side seen` | one side missing for 1.5 s |
| `turned ... deg from the row` / `m from the row centre` | beyond 25 degrees / 1 m |
| `steering at full lock` | 1.5 s at full lock |
| `run time limit` | 10 s (`--max-run 30` once it behaves) |
| `no data` / `gyro data stopped` / `ESP link error` | terminal 1, the camera or the ESP cable |

Record every run (third terminal): `bash ~/uav-ugv-crop-monitoring/ugv_stereo/scripts/record.sh`. The driver also logs to `~/row_logs/`.

## 7. Tuning (while it runs, any terminal)

| Problem | Command |
|---|---|
| weaves | restart with `--steer-range 175`, or `ros2 param set /row_drive k_heading 1.2` and `ros2 param set /row_drive k_offset 0.5` |
| too slow to correct | `ros2 param set /row_drive k_offset 0.9` |
| low ridges not seen | `ros2 param set /corridor_follower wall_min_height 0.04` |
| bumps taken for ridges | `ros2 param set /corridor_follower wall_min_height 0.08` |
| row wider than 3 m | `ros2 param set /corridor_follower wall_max_lateral 2.5` |

Emergency: pick it up, any key, close the terminal, or `ros2 topic pub --once /row_drive/stop std_msgs/msg/Empty`.
**Never** run `row_drive.py` inside tmux, screen or nohup.
