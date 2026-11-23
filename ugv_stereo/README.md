# UGV stereo vision

Stereo depth for an autonomous UGV (RC-truck base) using two Logitech C920
webcams on an Orange Pi 5 Plus with ROS 2 Humble. The goal is to navigate
between raised crop rows (furrow following) using the depth of the ground ahead.

```
2x C920 (USB) -> stereo_capture.py -> stereo_image_proc (rectify + SGBM) -> /disparity, /points2
                      |                                                         |
                 cam_setup.sh                                       RViz / Foxglove / furrow detector
```

## Hardware

| | |
|---|---|
| Cameras | Logitech C920 x2, two hardware revisions: left `046d:082d` (old, H.264), right `046d:0892` (new "logi") |
| Baseline | ~100-104 mm lens to lens (calibration measured 99.3 mm) |
| Computer | Orange Pi 5 Plus (RK3588), Ubuntu 22.04, ROS 2 Humble |
| IMU (planned) | WHEELTEC N100 |

Left/right are from the **robot's** point of view, looking forward.

## Setup

All commands below are run from this folder (`uav-ugv-crop-monitoring/ugv_stereo`).

```bash
sudo apt install ros-humble-image-pipeline ros-humble-camera-calibration \
                 ros-humble-image-view ros-humble-cv-bridge v4l-utils
sudo cp udev/99-stereo.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
ls -l /dev/cam_*          # cam_left and cam_right should exist
chmod +x scripts/cam_setup.sh
```

## Running

```bash
# 1. capture (both cameras, shared timestamps)
python3 scripts/stereo_capture.py --ros-args -p publish_every:=1
# 2. lock camera settings - every time after step 1
./scripts/cam_setup.sh
# 3. rectification + disparity + point cloud
ros2 launch stereo_image_proc stereo_image_proc.launch.py \
  left_namespace:=/stereo_sync/left right_namespace:=/stereo_sync/right approximate_sync:=True
# 4. tuned matcher settings
ros2 param load /disparity_node config/disparity_params.yaml
# 5. view
ros2 run image_view disparity_view --ros-args -r image:=/disparity
rviz2    # Fixed Frame: stereo_left_optical, add PointCloud2 on /points2
```

Expect ~15 Hz on both `/stereo_sync/*/image_raw`.

## Calibration

The ROS `cameracalibrator` repeatedly produced bad results with these cameras: it only
accepts poses seen by both cameras, so the edges of each image were never covered and
the lens parameters (and therefore the stereo geometry) came out wrong. Use the two-stage
tool instead:

1. **Capture**: `python3 scripts/calib_capture.py`. Saves automatically when the board is
   held still at a new pose. Fill each camera's image with corners (board in one camera is
   fine), then ~20 tilted poses seen by both. Images go to `~/stereo/calib_imgs/`.
2. **Compute**: `python3 scripts/calib_compute.py --cols 6 --rows 9 --square 0.021 --alpha 1`.
   Stage 1 calibrates each lens on its own; stage 2 calibrates the pair with lenses locked.
   Prints PASS/FAIL checks and writes `~/.ros/camera_info/new/{left,right}.yaml`.
3. If all checks pass: `cp ~/.ros/camera_info/new/*.yaml ~/.ros/camera_info/` and restart capture.

`--square` sets the scale of all depth: measure across 6 squares and divide.
`--alpha 1` keeps the full field of view after rectification (0 crops to valid pixels).
Recalibrate whenever the cameras move relative to each other or the resolution changes.

Last good result (640x480): T = (-0.0993, -0.0005, -0.0008) m, rotation 2.98 deg,
epipolar error 0.17 px.

## Lessons learned

- **Timing**: two `usb_cam` nodes stamped frames ~300 ms apart, so nothing paired and the
  first calibrations were corrupted. `stereo_capture.py` grabs both with a 1-frame buffer
  and one shared timestamp. Real exposures can still be up to ~33 ms apart (no hardware sync).
- **Camera settings**: autofocus off (it changes focal length), manual exposure/gain/white
  balance matched between cameras, `exposure_auto_priority=0` (otherwise frame rate drops).
- **Calibration**: hold the board still, cover the whole image of each camera, include strong
  tilts and close-ups. Check `T` has near-zero vertical/forward components.
- **Gaps in depth**: plain surfaces, dark areas and glare give no matches; the leftmost
  `disparity_range` pixels can never match. Textured ground (soil, straw) fills in well.
- **Depth error grows with distance squared**: useful range ~0.5-3 m with this baseline.

## Tests

```bash
python3 tests/test_calibration_synthetic.py
```
Renders a checkerboard into two virtual cameras with known geometry and checks that
`calib_compute.py` recovers the 104 mm baseline and 1.31 deg rotation. No ROS needed.

## Tools

- `scripts/sync_check.py`: prints the timestamp difference between left and right frames.

## Next steps

- Rigid aluminium camera bar, raised ~45 cm and tilted ~20 deg down; recalibrate.
- Single launch file (capture, settings, stereo, TF, Foxglove bridge).
- Corridor-centring / furrow-following node from `/points2`.
- WHEELTEC N100 IMU, then visual-inertial odometry (RTAB-Map or VINS-Fusion).
