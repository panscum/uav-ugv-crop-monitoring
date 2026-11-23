# UGV stereo vision

Stereo depth for the UGV from two Logitech C920 webcams on an Orange Pi 5 Plus
(ROS 2 Humble). It produces a disparity image and a 3D point cloud of the ground
ahead, for following furrows between raised crop rows.

```
2x C920 (USB) ─▶ stereo_capture.py ─▶ stereo_image_proc ─▶ /disparity, /points2
                  (sync, normalize)    (rectify + SGBM)          │
                        ▲                                        ▼
                  cam_setup.sh                       RViz / Foxglove / furrow detector
```

- [Setup](#setup)
- [Calibration](#calibration)
- [Running stereo vision](#running-stereo-vision)
- [Parameters](#parameters)
- [Tools and tests](#tools-and-tests)
- [Troubleshooting](#troubleshooting)
- [Findings](#findings)
- [Next steps](#next-steps)

---

## Setup

### Hardware

| | |
|---|---|
| Cameras | Logitech C920 ×2, two hardware revisions: **left** `046d:082d` (older, "Logitech" logo), **right** `046d:0892` (newer, "logi" logo) |
| Baseline | ~100–104 mm, lens to lens |
| Computer | Orange Pi 5 Plus (RK3588), Ubuntu 22.04, ROS 2 Humble |
| Mount | Both cameras fixed rigidly to one bar; they must not move relative to each other after calibration |

Left and right are from the **robot's** point of view, looking forward through the lenses.

### Install

All commands in this README are run from this folder (`uav-ugv-crop-monitoring/ugv_stereo`).

```bash
sudo apt update
sudo apt install ros-humble-image-pipeline ros-humble-image-view ros-humble-cv-bridge \
                 ros-humble-rqt-image-view ros-humble-rqt-reconfigure v4l-utils

# stable device names: /dev/cam_left and /dev/cam_right
sudo cp udev/99-stereo.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger && sudo udevadm settle
ls -l /dev/cam_*                     # both links should exist

chmod +x scripts/*.sh scripts/*.py
```

Add `source /opt/ros/humble/setup.bash` to `~/.bashrc`, or run it in every new terminal.

---

## Calibration

Calibration measures each lens and the exact position of one camera relative to the
other. Depth is only as good as the calibration. **Recalibrate whenever the cameras
move relative to each other, or when you change the resolution.**

You need a flat printed checkerboard. The defaults assume **6×9 inner corners** with
**21 mm squares**; measure yours across several squares and divide, because the square
size sets the scale of every distance.

### 1. Start the cameras

```bash
python3 scripts/stereo_capture.py          # terminal 1
./scripts/cam_setup.sh                     # terminal 2, after "stereo capture running"
```

### 2. Capture images

```bash
python3 scripts/calib_capture.py
```

A window shows both cameras. A pair is **saved automatically** when the board has
been held still for about half a second at a new position. Blue dots mark where corners
have already been captured.

1. **Fill each camera's whole image with dots**, including all edges and corners. The
   board only needs to be visible to one camera for these.
2. **Then about 20 poses seen by both cameras**, at 0.3–1 m, tilted 30–45° in every direction.
3. Aim for about 50 saves in total, then press `q`.

Images are saved to `~/stereo/calib_imgs/`. Keys: `SPACE` save now, `a` auto-save on/off, `q` quit.

### 3. Compute

```bash
python3 scripts/calib_compute.py --cols 6 --rows 9 --square 0.021 --alpha 1
```

It calibrates each lens on its own first, then the pair with the lenses locked. It
prints a coverage map per camera, the stereo geometry and a PASS/FAIL list:

| Check | Target |
|---|---|
| Per-camera reprojection error | < 0.5 px |
| Left/right focal length | within 6% |
| `T` (camera-to-camera offset) | about (−baseline, 0, 0); vertical and forward < 1 cm |
| Rotation between cameras | < 5° |
| Rectification diagonal | ≥ 0.99 |
| Epipolar error | < 0.5 px |

The results are written to `~/.ros/camera_info/new/`, leaving your current calibration untouched.

### 4. Install

If every check passes:

```bash
cp ~/.ros/camera_info/new/*.yaml ~/.ros/camera_info/
```

Restart `stereo_capture.py` to load it. If a check fails, the saved images can be
re-processed with different options without capturing again.

---

## Running stereo vision

Run each step in its own terminal, in this order:

```bash
# 1. synchronized capture (add -p normalize:=true to normalize, see below)
python3 scripts/stereo_capture.py

# 2. lock camera settings: every time after step 1 starts
./scripts/cam_setup.sh

# 3. rectification, disparity and point cloud
ros2 launch stereo_image_proc stereo_image_proc.launch.py \
  left_namespace:=/stereo_sync/left right_namespace:=/stereo_sync/right approximate_sync:=True

# 4. load the tuned matcher settings
ros2 param load /disparity_node config/disparity_params.yaml
```

Check that both cameras are running at about 15 Hz:

```bash
ros2 topic hz /stereo_sync/left/image_raw
```

### Viewing the output

| What | Command |
|---|---|
| Disparity (colour = distance) | `ros2 run image_view disparity_view --ros-args -r image:=/disparity` |
| Camera images, rectified images | `ros2 run rqt_image_view rqt_image_view`, then pick a topic |
| Both cameras side by side | start step 1 with `-p preview_window:=true` |
| 3D point cloud | `rviz2`: set Fixed Frame to `stereo_left_optical`, add PointCloud2 on `/points2` (Size 0.01, Color Transformer RGB8) |
| Distance to a point | in RViz use Publish Point and run `ros2 topic echo /clicked_point`; `z` is the forward distance in metres |

In the disparity view, warm colours are near and cool colours are far. Grey means no
reliable match was found (see [Findings](#findings)).

### Normalization

The two cameras are different hardware revisions, so their images differ in brightness
and contrast even with matched settings. Normalization makes them consistent before
matching:

1. **Histogram matching** remaps the right image's brightness onto the left's.
2. **CLAHE** applies the same local contrast boost to both, bringing out texture in dim and plain areas.

It works on lightness only, so the point cloud keeps its colour, and it changes
brightness only, not geometry, so calibration is unaffected.

```bash
python3 scripts/stereo_capture.py --ros-args -p normalize:=true -p preview_window:=true
```

Normalization happens inside `stereo_capture.py` before publishing, so **everything
downstream uses the normalized images automatically**: `stereo_image_proc`, RViz,
Foxglove and `calib_capture.py`. Nothing else needs changing.

To compare, toggle it while watching the disparity view: press `n` in the preview window, or

```bash
ros2 param set /stereo_capture normalize false
```

Keep it on if grey gaps fill in without new speckles. The matcher settings in
`config/disparity_params.yaml` were tuned without normalization, so small adjustments
may help once it's on.

### Remote viewing (Foxglove)

```bash
sudo apt install ros-humble-foxglove-bridge
ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765
```

Connect the Foxglove app to `ws://<pi-ip>:8765`. Start step 1 with `-p preview:=true`
to get the side-by-side view on `/stereo_sync/preview`. Raw images and full point
clouds are heavy over Wi-Fi; prefer the preview and the disparity image.

---

## Parameters

### `stereo_capture.py`

Set at startup with `--ros-args -p name:=value`. Those marked *live* can also be changed
while running with `ros2 param set /stereo_capture name value`.

| Parameter | Default | Description |
|---|---|---|
| `left_device` / `right_device` | `/dev/cam_left` / `/dev/cam_right` | camera devices |
| `width` / `height` | `640` / `480` | resolution (recalibrate if changed) |
| `fps` | `30` | camera frame rate requested |
| `publish_every` | `1` | publish every Nth captured pair (*live*) |
| `camera_info_dir` | `~/.ros/camera_info` | where `left.yaml` and `right.yaml` are read from |
| `normalize` | `false` | histogram matching + CLAHE before publishing (*live*) |
| `clahe_clip` | `2.0` | CLAHE strength; `0` disables, higher = more contrast and noise (*live*) |
| `clahe_tiles` | `8` | CLAHE grid size (*live*) |
| `hist_match` | `true` | histogram-match right to left when normalizing (*live*) |
| `preview` | `false` | publish the side-by-side view on `/stereo_sync/preview` (*live*) |
| `preview_window` | `false` | show the side-by-side view in a window (`n` normalize, `l` lines) |
| `preview_lines` | `true` | horizontal guide lines on the preview (*live*) |
| `preview_scale` | `0.5` | preview size relative to the full pair |

Published topics: `/stereo_sync/{left,right}/image_raw`, `/stereo_sync/{left,right}/camera_info`,
and `/stereo_sync/preview` when enabled.

### `cam_setup.sh`

Locks focus (fixed), exposure, gain, white balance (5000 K) and mains-flicker filtering
(50 Hz). Per-camera exposure and gain are set in the last two lines:

```bash
set_cam /dev/cam_left  300 100   # exposure (units of 100 µs), gain
set_cam /dev/cam_right 312 100
```

Match the two images' brightness with **gain** rather than exposure. Keep exposure
under ~330 (33 ms) to hold 30 fps. The newer C920 (right) only accepts certain exposure
values (…, 78, 156, 312, 625) and rounds others down. For 60 Hz mains, change
`power_line_frequency=1` to `2`.

### Matcher (`config/disparity_params.yaml`)

Tune live with `ros2 run rqt_reconfigure rqt_reconfigure` → `disparity_node`, then save
with `ros2 param dump /disparity_node > config/disparity_params.yaml`.

| Parameter | Value | Description |
|---|---|---|
| `stereo_algorithm` | `1` | 1 = SGBM (denser), 0 = block matching (faster) |
| `correlation_window_size` | `11` | matching patch size; larger fills plain areas but blurs edges |
| `P1` / `P2` | `968.0` / `3872.0` | smoothness penalties; keep at 8·window² and 32·window² |
| `disparity_range` | `128` | search range in pixels; sets the minimum distance and the width of the blind strip on the left |
| `min_disparity` | `0` | |
| `uniqueness_ratio` | `5.0` | rejects ambiguous matches; lower fills more, higher is stricter |
| `speckle_size` / `speckle_range` | `50` / `4` | removes small isolated blobs |
| `disp12_max_diff` | `2` | left-right consistency check |
| `full_dp` | `true` | full 8-direction SGBM; better quality, more CPU |

Decimal parameters must be given as decimals (`5.0`, not `5`) when using `ros2 param set`.

The minimum measurable distance is about f × B / `disparity_range`. With f ≈ 600–670 px
and B ≈ 0.1 m: `128` → ~0.5 m, `96` → ~0.65 m, `64` → ~1.0 m.

### `calib_compute.py`

| Option | Default | Description |
|---|---|---|
| `--dir` | `~/stereo/calib_imgs` | captured images |
| `--cols` / `--rows` | `6` / `9` | inner corners of the board |
| `--square` | `0.021` | square size in metres (sets the scale of all depth) |
| `--alpha` | `0.0` | `1` keeps the full field of view after rectification (small black corners); `0` crops to valid pixels |
| `--k3` | off | fit a third radial distortion term (only for wide-angle lenses) |
| `--out` | `~/.ros/camera_info/new` | where the results are written |

`calib_capture.py` assumes a 6×9 board; change `COLS, ROWS` at the top of the file for another one.

---

## Tools and tests

| File | Purpose |
|---|---|
| `scripts/stereo_capture.py` | synchronized capture, normalization, preview |
| `scripts/stereo_image_ops.py` | normalization and preview functions; must sit next to `stereo_capture.py` |
| `scripts/cam_setup.sh` | camera settings |
| `scripts/calib_capture.py`, `scripts/calib_compute.py` | two-stage calibration |
| `scripts/sync_check.py` | prints the timestamp difference between left and right frames |
| `config/disparity_params.yaml` | tuned matcher settings |
| `udev/99-stereo.rules` | `/dev/cam_left` and `/dev/cam_right` |

```bash
python3 tests/test_calibration_synthetic.py   # calibration recovers a known 104 mm, 1.31° geometry
python3 tests/test_normalize.py               # normalization corrects a simulated darker right camera
```

Neither test needs ROS or the cameras.

---

## Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| `cannot open /dev/cam_left` | udev links missing (`ls -l /dev/cam_*`), or another program has the camera (`pkill -f usb_cam`) |
| Frame rate well below 15 Hz | `cam_setup.sh` not run after starting capture (`exposure_auto_priority` back at 1), or exposure too long |
| One image much darker | different camera revisions: adjust `gain` in `cam_setup.sh`, or turn on `normalize` |
| `v4l2-ctl ... Invalid or incomplete multibyte` | that control is inactive because its auto mode is on; set the auto control first |
| Calibrator window stays blank | left and right timestamps don't pair: use `stereo_capture.py`, check with `scripts/sync_check.py` |
| Calibration fails checks | not enough coverage at the image edges or too few tilted boards: capture more and recompute |
| Flat surface looks tilted or curved | calibration is off, or the cameras moved since calibrating: recalibrate |
| Distances consistently a few % off | wrong `--square`: measure the board and recompute |
| Large grey areas | plain or dark surfaces, glare: add light, try `normalize`, lower `uniqueness_ratio`, raise `correlation_window_size` |
| Points below the floor | reflections on shiny floors; filter points below the ground plane |
| `ros2 param set` type error | give decimal parameters as decimals (`5.0`) |

---

## Findings

Notes from getting this working, for anyone repeating it.

**Timing was the root cause of the early failures.** Two separate `usb_cam` nodes
stamped their frames up to ~300 ms apart, so the stereo nodes rarely paired frames and
calibrations made from hand-held boards were corrupted. `stereo_capture.py` grabs both
cameras back-to-back with a one-frame buffer and gives both frames the same timestamp.
The actual exposures can still be up to ~33 ms apart, because webcams have no hardware
sync. That's fine for slow driving, and the main reason to consider a synchronized
stereo camera later.

**The ROS `cameracalibrator` didn't work with these cameras.** It only accepts poses
seen by both cameras, which pushes the board into the area both share, so the edges of
each image were never covered. The lens values came out different on every run (left
focal length 555, 625 and 666 px) and the stereo geometry was wrong by 3–8 cm. The
two-stage approach (each lens on its own, then the pair) fixed it: epipolar error 0.17 px,
rotation between cameras 2.98°, and depth within a few centimetres of a tape measure at ~1 m.

**Camera settings matter as much as calibration.**
- Autofocus must be off: focusing changes the focal length and invalidates the calibration.
- Exposure, gain and white balance must be manual and matched, or patches look different
  to the matcher.
- `exposure_auto_priority` must be 0, or the cameras drop their frame rate in dim light.
- `usb_cam` and OpenCV reset these controls when they open the camera, so `cam_setup.sh`
  has to run after the capture node starts.

**Gaps in the depth image are expected.**
- Plain, dark and glossy surfaces give nothing to match.
- The leftmost `disparity_range` pixels can never be matched, because the right camera
  doesn't see that strip.
- Thin slivers next to object edges are visible to only one camera.
- Textured ground (soil, straw) fills in far better than a lab.

**Depth error grows with distance squared.** With this baseline, a 0.5 px matching error
is about 1 cm at 1 m, 3 cm at 2 m and 7 cm at 3 m. The useful range is roughly
0.5–3 m, which suits steering along a furrow at walking pace.

**Field of view.** At 640×480 the cameras see about 56° across. The 16:9 modes
(e.g. 864×480) may use more of the sensor width, at the cost of recalibrating.

---

## Next steps

- Rigid aluminium camera bar, raised ~45 cm and tilted ~20° down; recalibrate on it.
- One launch file for capture, settings, stereo processing, TF and the Foxglove bridge.
- Furrow-following node: ground plane, height map, furrow contour, steering, from `/points2`.
- WHEELTEC N100 IMU on the camera bar, then visual-inertial odometry (RTAB-Map or VINS-Fusion).
