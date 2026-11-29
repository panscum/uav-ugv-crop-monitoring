# Straw furrow between green beds: depth + colour

`row_fusion.py` finds the furrow from depth and colour together: "brown and low" between "green or high" on
**both** sides. It publishes the same `/corridor/state` as the corridor follower, so `row_drive.py` and all its
stops work unchanged. **It has only been tested on simulated fields and live plumbing: not on the real row yet.**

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
`--profile field`: straight 1770, gains 1.0 / 2.5, stops at 25 cm off-centre, 18 degrees, 1 s with one side, 3 s runs.
It stops for a person or anything taller than about 27 cm within 1.4 m, when colour and depth disagree,
when the furrow is unclear, and for everything in FIELD_CHECKLIST.md.

## Known limits
- A 17 cm camera guides about 0.3-2 m ahead; tall crop or straw can hide the sides. A 40-45 cm mast is much better.
- It needs **green beside brown**. All green, all straw, or a low sun in the lens will stop it.
- The furrow is about as wide as the robot, so there is little margin; 1550 us does not move the car and 1560 is the
  firmware's limit, so it may stall in straw.
- Simulated: found in 88-100% of frames, offset typically 2-4 cm (worst 11), heading 1-2 degrees (worst 5.5);
  all green, all straw, plain floor and a person at 0.6-1.2 m refused every time.
