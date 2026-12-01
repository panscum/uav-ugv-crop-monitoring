# Crop-row following: how it works

The steps to run it are in [FIELD_CHECKLIST.md](FIELD_CHECKLIST.md).

```
RealSense D435i ─▶ /points2 ─▶ corridor_follower.py ─▶ /corridor/state ─┐
 (15 Hz depth)                  (floor + two sides)     offset, heading  ├▶ row_drive.py ─USB▶ ESP8266 ─▶ ESC, servo
 (gyro, 200 Hz) ─────────────────────────────────────────────────────────┘  (20 commands/s)
```

## How it controls the car

- **Throttle** is one fixed pulse (default 1560 µs, allowed 1550-1650; 1500 = neutral). There is no speed sensor: 1560 gave
  very roughly 1.2 m/s indoors, and in straw 1560-1570 did not move the car.
- **Steering** = `k_offset x offset + k_heading x heading - trim` (0.7 and 1.5), as a fraction of full steering;
  pulse = `1750 - 250 x steering` (a **larger pulse turns this car right**), within the firmware's
  1400-2000 µs: 250 µs each way.
  - The camera estimate is about 0.15 s old when it arrives, so the gyro brings it up to date first.
  - `trim` is learned from the gyro while driving: what it takes to go straight.
- The ESP's firmware (UGV_SERIAL_V8) allows 1550-1650 µs, steering 1400-2000 µs, sessions up to 5 minutes,
  and goes neutral by itself 250 ms after commands stop.

Measured in the 29 Nov 2026 recording: steering response -0.19 deg/s per µs at that speed, 0.45 s after the
command, straight at about 1728 µs. With the original gains (1.0, 1.5) and that delay, even correct steering
would have swung out of control; the current gains came from a simulation over 0.5-1.5 m/s, 0.35-0.55 s delay
and +-30 µs of trim error (`tests/test_row_drive.py`).
The centre (1750) was chosen by hand: that recording suggests about 1728, and the learned trim covers the
difference. `--steer-range` 250 gave the best accuracy in simulation; above 300 it overshoots at 1.2 m/s and more.

## The first drives (29 Nov 2026), and what changed

| Found | Changed |
|---|---|
| steering reversed (gyro vs pulse: correlation -0.91) | `--steer-direction -1` is the default; stop if the gyro shows a turn against the steering |
| left wall read as right wall once turned (54 of 351 frames), flipping the command | sides are told apart by where the wall passes the robot: 0 of 351 frames |
| wrong estimates counted as valid | estimates that jump or disagree with the gyro are rejected; stops for angle, offset and one side |
| started 0.83 m off-centre | refuses to start unless centred, lined up and seeing both sides |
| gains unstable with the 0.45 s delay | new gains, gyro prediction and trim |
| a key could sit unread; kill signals overridden | all input read at once, STOP wins; tested with closed terminals, SIGHUP, SIGTERM, bursts |
| 6 Hz depth | 15 Hz (big cores about 37% busy, `depth:=low` for 6 Hz) |

Replaying that recording through the new code: run 1 is refused; run 2 steers the right way and, given the
recorded reversed motion, stops 3.0 s after go about 10 cm off centre (it hit the wall at about 5 s).

## Not proven yet

- Indoors between walls, the fixed version has not been shown to work. Speed below 1560 µs is unknown, and it
  coasts after a stop. The straw field runs are in [FIELD_STRAW.md](FIELD_STRAW.md).
- Real crop rows: the ridge settings (6-60 cm, `config/row_params.yaml`) are estimates.
- Bends: only gentle ones; sharp ones will trip the angle or one-side stop. It can't turn into the next row.

## Safety

Run `row_drive.py` directly in the SSH terminal (a dropped connection then stops it), with someone next to the
robot. Neutral is not a brake. If the Pi browns out the ESP loses USB power too: know what your ESC does then.
