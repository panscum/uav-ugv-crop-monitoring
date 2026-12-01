# Straw furrow between green beds: depth + colour

`row_fusion.py` finds the furrow from depth and colour together: "brown and low" between "green or high" on
**both** sides. It publishes the same `/corridor/state` as the corridor follower, so `row_drive.py` and all its
stops work unchanged. **First driven on the real row on 29 Nov 2026: see
[Field test](#field-test-29-nov-2026) below.**

## 1. Record first (about 10 minutes, motors off)

Terminal 1, with the real height and tilt; leave it running:
```bash
cd ~/uav-ugv-crop-monitoring/ugv_corridor_following && git pull
ros2 launch launch/row_follow.launch.py follower:=field camera_z:=0.17 camera_pitch_deg:=10.9
```
Wait for `RealSense Node Is Up!`. Terminal 2, once per run (Ctrl+C stops it):
```bash
bash ~/uav-ugv-crop-monitoring/ugv_stereo/scripts/record.sh
```
Push the robot by hand, slowly, legs behind the camera: 30 s centred; 30 s the opposite way; 30 s weaving
off-centre and turned; 30 s with the camera held at about 45 cm. **The terminal also prints live whether it
finds the furrow** (`both: offset ...` or `no furrow: ...`). Also measure the robot, the furrow and the straw.

## 2. Check it on the recording (the same code that drives)

```bash
OPENBLAS_NUM_THREADS=1 python3 scripts/replay_fusion.py $(ls -td ~/bags/stereo_* | head -1) --video ~/bags/furrow.mp4
```
Prints how often it finds the furrow, why not, and how much it jumps. Good: over 85%, median jump under 3 cm.
Try settings with `--set`, e.g. `--set green_split=0.07 --set width_expected=0.40`; keep them in `config/field_params.yaml`.

## 3. Drive (only after step 2 looks good)

Box checks (steering, gyro, stops) as in FIELD_CHECKLIST.md first. Then, centred, someone beside it:
```bash
python3 scripts/row_drive.py --profile field              # dry run: turn it by hand, watch the steering
python3 scripts/row_drive.py --profile field --drive      # 3 s
```
`--profile field`: throttle 1650, straight 1770, gains 1.0 / 2.5, stops at 25 cm off-centre, 18 degrees, 1 s with one side, 3 s runs.
It stops for a person or anything taller than about 27 cm within 1.4 m, when colour and depth disagree,
when the furrow is unclear, and for everything in FIELD_CHECKLIST.md.

## Known limits
- A 17 cm camera guides about 0.3-2 m ahead; tall crop or straw can hide the sides. A 40-45 cm mast is much better.
- It needs **green beside brown**. All green, all straw, or a low sun in the lens will stop it.
- The furrow is about as wide as the robot, so there is little margin; in straw 1560-1570 us does not move the car, and 1610-1640
  stalled in thick straw. Firmware V8 allows up to 1650.
- Simulated: found in 88-100% of frames, offset typically 2-4 cm (worst 11), heading 1-2 degrees (worst 5.5);
  all green, all straw, plain floor and a person at 0.6-1.2 m refused every time.

## Field test, 29 Nov 2026

11 runs with `--profile field`, firmware V7. Times are the Pi's clock. Speeds are rough estimates from the camera.

| Run | Throttle | Length | What happened |
|---|---|---|---|
| 16:04, 16:05:40 | 1560, 1570 | 3 s | did not move |
| 16:05:54 | 1590 | 3 s | crept forward |
| 16:06, 16:08 | 1600 | 10 s, 20 s | drove to the time limit (median about 0.6 and 0.25 m/s) |
| 16:09 | 1600 | 20 s | climbed the left bed (roll over 16 deg); stopped by the gyro check. The steering was slow, not reversed |
| 16:16 | 1600 | 10 s | drove to the time limit (about 0.8 m/s), swinging about 25 deg left and 15 deg right |
| 16:17, 16:17, 16:17, 16:18 | 1610, 1620, 1640, 1640 | 4-13 s | stalled in thick straw; stopped by hand. Cause not known |

- **Seeing the row works:** replayed, it was found in 475 of 485 frames (98%) over the 16:06 and 16:08 runs, with
  frame-to-frame jumps of at most 1.6 cm (95%). There was no ground truth, so this is not a measure of accuracy.
  The furrow is about 0.57 m wide; the estimate falls to 0.35-0.45 m when the car tilts.
- **Steering gets stronger with speed:** 0.27, 0.24 and 0.09 deg/s per us at 0.8, 0.6 and 0.25 m/s, about 0.4 s after
  the command (0.6 s in the slow run). One fixed gain can't suit the 0.15-1.1 m/s that the same throttle gives in straw:
  fast runs swing (2.2-2.3 s period), slow ones correct too late. Lowering the gains alone did not help in simulation.
- **More throttle did not help:** every run above 1600 us stalled.
- A run stopped with a key or `q` may write no STOPPED row, so its log doesn't say why it ended.

Next, not built yet: stop when stalled, stop on tilt (about 12 deg), steering scaled by the measured response, holding
about 0.5 m/s, `width_expected` near 0.57, a logged reason for every stop, and turning at the end of the row.
