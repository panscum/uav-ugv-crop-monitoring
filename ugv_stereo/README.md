# UGV stereo vision

Stereo depth for the UGV on an Orange Pi 5 Plus (ROS 2 Humble): a 3D point cloud of the
ground ahead, for following furrows between raised crop rows. The camera is now an
**Intel RealSense D435i**, which computes depth itself; the original pair of Logitech C920
webcams, with synchronized capture, calibration and stereo matching on the Pi, is still
supported (`camera:=webcams`) and documented below.

```
RealSense D435i (USB 3) ─▶ realsense2_camera ────────────────┐
  (depth on the camera)      (config/realsense.yaml)         ├─▶ /points2 ─▶ RViz / Foxglove /
2x C920 (USB) ─▶ stereo_capture.py ─▶ stereo_depth.py ───────┘              corridor follower
                  (sync, normalize)    (rectify + SGBM)
```

- [RealSense D435i](#realsense-d435i)
- [Setup](#setup) (webcams, from here on unless noted)
- [Calibration](#calibration)
- [Running stereo vision](#running-stereo-vision)
- [Running outdoors](#running-outdoors)
- [Power](#power)
- [Parameters](#parameters)
- [Tools and tests](#tools-and-tests)
- [Troubleshooting](#troubleshooting)
- [Findings](#findings)
- [Next steps](#next-steps)

---

## RealSense D435i

The D435i has two hardware-synchronized infrared cameras and an infrared dot projector,
and computes depth on the camera. Compared with the webcams, that means no timing gap
between the two images (so the floor survives while driving), no stereo matching on the
Pi, and no calibration: it's calibrated at the factory. It also has a built-in IMU.

### Setup

1. **Plug it into a USB 3 port** (blue), directly, with a USB 3 cable (the one supplied;
   many USB-C phone cables are USB 2 only). Check:
   ```bash
   rs-enumerate-devices | grep "Usb Type"      # must say 3.2, not 2.1
   ```
   Over USB 2 it's limited to low resolutions and frame rates and drops streams.
2. **The driver** (librealsense 2.55 in `/usr/local`, and `realsense-ros` built in
   `~/realsense_ws`) must be sourced in every terminal; add it to `~/.bashrc` after the ROS line:
   ```bash
   source ~/realsense_ws/install/setup.bash
   ```
3. Optional: the camera has firmware 5.13.0.55; Intel recommends 5.16.0.1 for this
   librealsense (`rs-fw-update`). It works as it is.

### Running

```bash
ros2 launch launch/stereo.launch.py                       # depth 15 Hz, coloured cloud
ros2 launch launch/stereo.launch.py low_power:=true       # depth 6 Hz, no colour (battery)
ros2 launch launch/stereo.launch.py camera_z:=0.45 camera_pitch_deg:=20
```

The driver's point cloud is published as **`/points2`**, so remote view, Foxglove and the
corridor follower work unchanged. The camera position (`camera_x`, `camera_y`, `camera_z`,
`camera_pitch_deg`) is measured to the camera's left infrared imager, seen from behind the
camera (depth is measured from it), and the driver publishes the rest of the TF tree
(`camera_link` -> `camera_depth_optical_frame` ...). Settings: `config/realsense.yaml` and
`config/realsense_low_power.yaml`, or `realsense_params:=<file>`.

Measured on the Orange Pi 5 Plus over USB 3:

| | `/points2` | Points per cloud | Driver CPU | Big cores busy |
|---|---|---|---|---|
| normal (848×480 depth, decimated to 424×240, coloured) | 15 Hz | ~75k | ~75% of one core | 18% |
| `low_power:=true` (6 fps, no colour) | 6 Hz | ~95k | ~45% of one core | 2% |
| for comparison: webcams with `stereo_depth.py` | 13.6 Hz | ~200k | ~260% | 64% |

Notes:
- The cloud is decimated to 424×240 because a full-size cloud is 4.4 MB, too much for the
  Python nodes (remote view, corridor follower) to keep up with.
- Points outside the narrower colour camera's view are kept uncoloured
  (`allow_no_texture_points`), so the edges of the depth view (walls, rows) aren't lost.
- The minimum distance is ~0.3 m at this resolution; the projector helps on plain
  surfaces indoors but is washed out by sunlight, where natural texture takes over.
- The IMU is published on `/camera/camera/imu` (gyro and accelerometer combined, 200 Hz).
- Calibration, `rect_check.py`, `align_check.py`, the webcam camera settings and the
  matcher settings (`stereo_depth.yaml`) don't apply to the RealSense.

### Recording

`scripts/record.sh` detects the RealSense and records the depth image (lossless PNG),
the colour image (JPEG, when colour is on), camera info, the IMU and TF: about 2 MB/s.
`replay:=true` replays **webcam** recordings only so far.

The Python package `pyrealsense2` in `~/.local` is a separate pip install that doesn't see
the camera (it doesn't match the source-built librealsense). The ROS driver doesn't use it.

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
                 ros-humble-rqt-image-view ros-humble-rqt-reconfigure v4l-utils tmux
sudo apt install ros-humble-foxglove-bridge      # for viewing from a laptop (optional)

# stable device names: /dev/cam_left and /dev/cam_right
sudo cp udev/99-stereo.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger && sudo udevadm settle
ls -l /dev/cam_*                     # both links should exist

chmod +x scripts/*.sh scripts/*.py
```

Add `source /opt/ros/humble/setup.bash` to `~/.bashrc`, or run it in every new terminal.

---

## Calibration

The RealSense is calibrated at the factory; this section is for the webcams.

Calibration measures each lens and the exact position of one camera relative to the
other. Depth is only as good as the calibration. **Recalibrate whenever the cameras
move relative to each other, or when you change the resolution.**

You need a flat printed checkerboard. The defaults assume **6×9 inner corners** with
**21 mm squares**; measure yours across several squares and divide, because the square
size sets the scale of every distance.

### 1. Start the cameras

```bash
python3 scripts/stereo_capture.py
```

Wait for `camera settings applied` in its output before capturing.

**After mounting or adjusting the cameras, line them up first.** They should point
**parallel**, not toed in towards a central point: at 0.5–3 m parallel cameras already
overlap almost completely, and every degree they're turned relative to each other has to
be undone by rectification, which crops the depth image (a larger rectified focal length
and a larger minimum distance). In a second terminal:

```bash
python3 scripts/align_check.py --square 0.0211
```

It prints how far the **right** camera is turned relative to the left, and which way to
adjust it, twice a second:

```
[board, 15 readings] pitch -4.27  yaw +2.17  roll -0.80 deg  (jitter 0.21)  baseline 101 mm, forward offset +2 mm
         right camera: tilt it down 4.3 deg, turn it left 2.2 deg, roll it clockwise 0.8 deg
```

Hold the checkerboard 0.5–1.5 m in front, seen by both cameras, and move it to a few
positions (one board position can read up to ~0.8° off; the median of several is within
~0.3°). Without a board it matches features in the scene instead (`[scene]`), which needs
a detailed, still view. Adjust the right camera, wait for the readings to refill (15), and
repeat until it says `aligned` (all three within 0.3°); within ±0.5° is plenty. It uses
only each lens's own values from the installed calibration, which don't change when a
camera is turned, so it works even though the cameras have moved since calibrating.

### 2. Capture images

New images are added to `~/stereo/calib_imgs/` next to any already there, and
`calib_compute.py` uses all of them. **Move old images away before recalibrating**, or
images from the old camera positions get mixed in:

```bash
[ -d ~/stereo/calib_imgs ] && mv ~/stereo/calib_imgs ~/stereo/calib_imgs_$(date +%Y%m%d_%H%M)
python3 scripts/calib_capture.py
```

A window shows both cameras. A pair is **saved automatically** when the board has
been held still for about half a second at a new position. Blue dots mark where corners
have already been captured.

1. **Fill each camera's whole image with dots**, including all edges and corners. The
   board only needs to be visible to one camera for these.
2. **Then about 20 poses seen by both cameras**, at 0.3–1 m, tilted 30–45° in every direction.
   A board held flat-on to the cameras adds little; the tilted ones pin down the focal length.
3. Aim for about 50 saves in total, then press `q`.

Images are saved to `~/stereo/calib_imgs/`. Keys: `SPACE` save now, `a` auto-save on/off, `q` quit.

### 3. Compute

```bash
python3 scripts/calib_compute.py --cols 6 --rows 9 --square 0.021
```

This uses the default `--alpha 0`, which crops the rectified images to valid pixels
(rectified focal length about 670 px, as assumed in [Parameters](#parameters)). `--alpha 1`
keeps the full view with black corners, but lowers the rectified focal length to about 550 px.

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

### 5. Check it fits the cameras

The checks above only show the calibration fits the images it was made from. With
`stereo_capture.py` running and the cameras looking at a textured scene:

```bash
python3 scripts/rect_check.py
```

It matches features between the two cameras, rectifies them with the installed
calibration and measures how far apart the rows are. A matched point must land on the
same row in both rectified images, or the stereo matcher can't find it.

| Result | Row offset | Meaning |
|---|---|---|
| PASS | < 1 px | the calibration fits |
| WARN | 1–3 px | depth is degraded; check the mount, consider recalibrating |
| FAIL | > 3 px | the cameras have moved since calibrating: recalibrate |

**Run it whenever the cameras may have been knocked or remounted**, and before any
session where depth matters. It also works on saved pairs:
`python3 scripts/rect_check.py --images left.png right.png`.

---

## Running stereo vision

### One command

```bash
ros2 launch launch/stereo.launch.py                  # indoors
ros2 launch launch/stereo.launch.py outdoor:=true    # outdoors: automatic exposure
```

This starts the capture, the stereo processing (`stereo_depth.py` with your tuned matcher
settings in `config/stereo_depth.yaml`), the camera's position on the robot (for RViz and
Foxglove), small topics for remote viewing, and the Foxglove bridge. Look for
`calibration loaded` and, every 10 s, the depth rate (about 14 Hz) in the output. Launch options:

| Option | Default | Description |
|---|---|---|
| `camera` | `realsense` | `realsense` (Intel D435i) or `webcams` (the two C920s); see [RealSense D435i](#realsense-d435i) |
| `realsense_params` | (empty) | RealSense settings file; empty = `config/realsense.yaml`, or `config/realsense_low_power.yaml` with `low_power:=true` |
| `outdoor` | `false` | `true` uses `config/capture_outdoor.yaml` (automatic exposure) instead of `config/capture_indoor.yaml` |
| `camera_x` / `camera_y` / `camera_z` | `0.20` / `0.05` / `0.30` | m: left lens ahead of the robot centre, to the left of the centre line, above the ground |
| `camera_pitch_deg` | `0.0` | degrees the cameras tilt down |
| `matcher` | `stereo_depth` | `stereo_depth` (multithreaded, ~14 Hz) or `stereo_image_proc` (~4 Hz); see [below](#stereo_depthpy-or-stereo_image_proc) |
| `depth_params` | `config/stereo_depth.yaml` | matcher settings for `stereo_depth.py` |
| `disparity_params` | `config/disparity_params.yaml` | matcher settings for `stereo_image_proc` |
| `remote_view` | `true` | publish the small `/remote/...` topics |
| `foxglove` | `true` | start the Foxglove bridge on port 8765 (if installed) |
| `replay` | `false` | process a recording instead of the live cameras (see [Replaying a recording](#4-replaying-a-recording-at-your-desk)) |
| `low_power` | `false` | `true` cuts current draw for battery power: RealSense depth at 6 Hz without colour; webcams depth at ~4–5 Hz on the low-power cores only (see [Power](#power)) |

In RViz or Foxglove, set the fixed/display frame to `base_link`: the cloud is then
upright, with the floor flat and the robot looking along x.

Once it's running, check the calibration still fits the cameras (expect PASS):

```bash
python3 scripts/rect_check.py
```

### Step by step

The same pipeline, one terminal per step, is useful when debugging a single part:

```bash
# 1. synchronized capture; applies the camera settings itself
python3 scripts/stereo_capture.py

# 2. rectification, disparity and point cloud
python3 scripts/stereo_depth.py --ros-args --params-file config/stereo_depth.yaml
```

`stereo_depth.py` logs its rate and coverage every 10 s; with `disparity_range` 128 that
was about 13–14 Hz and ~80% of usable pixels with depth (`13.9 Hz, 65 ms per frame, 79% of
usable pixels have depth`); 192 is somewhat slower (about 3.3 Hz in low-power mode instead of 4).
Check that the cameras are running at about 15 Hz:

```bash
ros2 topic hz /stereo_sync/left/camera_info
```

and that the calibration still fits (expect PASS):

```bash
python3 scripts/rect_check.py
```

### `stereo_depth.py` or `stereo_image_proc`

`stereo_depth.py` does what `stereo_image_proc` does (rectify, SGBM disparity, point
cloud) and publishes the same topics (`/disparity`, `/points2`,
`/stereo_sync/left/image_rect_color`), so everything downstream works with either. The
difference is the matcher mode: `stereo_image_proc` can only run OpenCV SGBM on one CPU
core, while `stereo_depth.py` uses its multithreaded 3-way mode on all eight. Measured on
the Orange Pi 5 Plus with the same settings and the same coverage:

| | Matcher alone | Whole pipeline |
|---|---|---|
| `stereo_image_proc`, `full_dp: true` | 287 ms | ~3 Hz |
| `stereo_image_proc`, `full_dp: false` | 175 ms | ~4 Hz |
| `stereo_depth.py` (3-way) | 40 ms | ~14 Hz |

It also drops pixels pinned at the top of the disparity range, which are objects closer
than the minimum distance and otherwise show up as wrong points. To use
`stereo_image_proc` instead (for example, to compare), launch with
`matcher:=stereo_image_proc`, or step by step:

```bash
ros2 launch stereo_image_proc stereo_image_proc.launch.py \
  left_namespace:=/stereo_sync/left right_namespace:=/stereo_sync/right approximate_sync:=True
ros2 param load /disparity_node config/disparity_params.yaml
```

Don't run both at once: they publish the same topics.

### Camera settings

The cameras reset their settings to automatic exposure whenever a program opens them,
so `stereo_capture.py` handles the settings itself:

1. **Once the cameras are streaming**, it fixes focus and sets manual exposure, gain,
   white balance and the 50 Hz flicker filter, then reads back what each camera actually
   accepted. You'll see `camera settings applied` in its output.
2. **Every 2 seconds** it checks them again, and re-applies them if a camera has changed
   anything, logging `... changed exposure_auto; re-applying`.
3. **Gain matching** (`match_gain`, on by default) adjusts the right camera's gain once a
   second so its brightness matches the left camera's. The left camera stays on fixed
   settings, unless automatic exposure is on (see [Running outdoors](#running-outdoors)).
   This keeps the pair matched as lighting changes, indoors or out.

Exposure and gain can be changed while it runs:

```bash
ros2 param set /stereo_capture left_exposure 200
ros2 param set /stereo_capture right_gain 160     # turn match_gain off first, or it will adjust this
```

`scripts/cam_setup.sh` is no longer needed; it's kept for setting the cameras by hand
when `stereo_capture.py` isn't running.

### Viewing the output

| What | Command |
|---|---|
| Disparity (colour = distance) | `ros2 run image_view disparity_view --ros-args -r image:=/disparity` |
| Camera images, rectified images | `ros2 run rqt_image_view rqt_image_view`, then pick a topic |
| Both cameras side by side | start step 1 with `-p preview_window:=true` |
| What the cameras are set to | `v4l2-ctl -d /dev/cam_right -C exposure_auto,exposure_absolute,gain` |
| 3D point cloud | `rviz2`: set Fixed Frame to `stereo_left_optical`, add PointCloud2 on `/points2` (Size 0.01, Color Transformer RGB8) |
| Distance to a point | in RViz use Publish Point and run `ros2 topic echo /clicked_point`; `z` is the forward distance in metres |

In the disparity view, warm colours are near and cool colours are far. Grey means no
reliable match was found (see [Findings](#findings)).

### Normalization

The two cameras are different hardware revisions, so their images differ in brightness
and contrast even with matched settings. Normalization makes them consistent before
matching:

1. **Histogram matching** remaps the right image's brightness onto the left's.
2. **CLAHE** (off by default) applies the same local contrast boost to both, bringing out
   texture in dim and plain areas.

It works on lightness only, so the point cloud keeps its colour, and it changes
brightness only, not geometry, so calibration is unaffected.

Normalization corrects small remaining differences. It can't rescue a badly exposed
camera: stretching a nearly black image mostly amplifies noise. So the stretch is limited
by `max_stretch`, and if it hits the limit you'll see a warning to fix the exposure or gain
instead. Gain matching usually keeps the raw images close enough that this never happens.

CLAHE adjusts each tile of the image separately. With small tiles, the same object can
land in different tiles in the left and right images and be adjusted differently, which
hurts matching. If you use it, keep the tiles large (`clahe_tiles` 2) and the clip gentle
(`clahe_clip` 1.5).

```bash
python3 scripts/stereo_capture.py --ros-args -p normalize:=true -p preview_window:=true
```

Normalization happens inside `stereo_capture.py` before publishing, so **everything
downstream uses the normalized images automatically**: `stereo_depth.py`, RViz,
Foxglove and `calib_capture.py`. Nothing else needs changing.

To compare, toggle it while watching the disparity view: press `n` in the preview window, or

```bash
ros2 param set /stereo_capture normalize false
```

Keep it on if grey gaps fill in without new speckles. The matcher settings in
`config/disparity_params.yaml` were tuned without normalization, so small adjustments
may help once it's on.

---

## Running outdoors

Outdoors there's no monitor and RViz over remote desktop is too slow. Instead the Pi runs
everything **headless**, records the camera images, and sends small views to your laptop:

```
Orange Pi (on the robot)                               Laptop (same Wi-Fi)
  stereo.launch.py outdoor:=true                         VS Code Remote-SSH ── terminals
    ├─ /remote/disparity/compressed  (~7 kB/frame) ──┐
    ├─ /remote/left/compressed       (~7 kB/frame) ──┼──▶ Foxglove ── live view
    ├─ /remote/points (thinned cloud, ~0.5 MB, 2 Hz)─┘
  record.sh ── ~/bags/stereo_<date>/ ───────────── copy back ──▶ replay at your desk
```

### 1. Network

The laptop and the Pi must be on the same network. In a field with no Wi-Fi, either use a
phone hotspot for both, or make the Pi a hotspot (before going out, with a monitor or SSH):

```bash
sudo nmcli device wifi hotspot ifname wlan0 ssid ugv-pi password <at-least-8-characters>
```

The laptop then joins `ugv-pi`, and the Pi is at `10.42.0.1`. A phone hotspot or a small
travel router usually gives better range than the Pi's built-in Wi-Fi, and 5 GHz helps.

### 2. Connect from the laptop

Use **VS Code → Remote-SSH → Connect to Host → `orangepi@<pi-ip>`**. Open terminals there
(Terminal → New Terminal). Start long-running programs inside **tmux**, so they keep running
if the Wi-Fi drops:

```bash
tmux new -s stereo           # start a session; tmux attach -t stereo to get back to it
```

In tmux, `Ctrl+B` then `"` splits the window, `Ctrl+B` then an arrow key moves between
panes, and `Ctrl+B` then `D` detaches (the programs keep running).

### 3. Start, view and record

```bash
cd ~/uav-ugv-crop-monitoring/ugv_stereo
ros2 launch launch/stereo.launch.py outdoor:=true camera_z:=0.30 camera_pitch_deg:=0
```

Set `camera_z` and `camera_pitch_deg` to match your mount.

**Before driving, check the calibration still fits**, with the cameras looking at
textured ground. Carrying the robot to the field is exactly the kind of handling that
shifts the cameras:

```bash
python3 scripts/rect_check.py
```

Only continue on PASS. On WARN or FAIL, depth will be degraded or wrong: recalibrate
before relying on it. `calib_capture.py` opens a window, so calibrate with a monitor
attached to the Pi (for example before leaving), not over SSH.

In **Foxglove** on the laptop, open a connection to `ws://<pi-ip>:8765` and add:

| Panel | Topic | Shows |
|---|---|---|
| Image | `/remote/disparity/compressed` | coloured depth, with a distance scale and the % of pixels matched |
| Image | `/remote/left/compressed` | what the left camera sees |
| 3D | `/remote/points`, display frame `base_link` | thinned point cloud, upright |
| Raw Messages / Plot | `/corridor/state` | if the corridor follower is running |

Avoid the full-size topics (`/stereo_sync/.../image_raw`, `/points2`, `/disparity`) over
Wi-Fi; they're what makes remote viewing stutter. Save the layout in Foxglove (Layout →
Save) so it's ready next time.

To record a run, in a second tmux pane:

```bash
./scripts/record.sh
```

It records the JPEG camera images, camera info, TF and the IMU if present, into
`~/bags/stereo_<date>/`, at roughly 150 MB a minute; it prints the free disk space when
it starts. Stop with `Ctrl+C`. Add topics as arguments, e.g.
`./scripts/record.sh /corridor/state /corridor/debug_image`.

Outdoors, automatic exposure keeps both cameras matched as the light changes; the output
shows `auto exposure: exposure ..., left gain ...` when it adjusts. Exposure is limited
to 7.8 ms (`max_auto_exposure: 78`) so the images stay sharp while driving.

### 4. Replaying a recording at your desk

Copy the recording off the Pi (from the laptop):

```bash
scp -r orangepi@<pi-ip>:~/bags/stereo_20261124_141500 .
```

**Quick look, no ROS needed:** open the `.db3` file inside the recording folder in the
Foxglove app (File → Open local file) to watch the camera images.

**Full processing**, on the Pi back at your desk or any computer with ROS 2 Humble and
this repo:

```bash
ros2 launch launch/stereo.launch.py replay:=true         # terminal 1
ros2 bag play ~/bags/stereo_20261124_141500 --loop        # terminal 2
```

The recorded images go through the same rectification, matcher and remote-view steps as
live, so you can tune the matcher (`ros2 param set /stereo_depth ...`, then save to
`config/stereo_depth.yaml`) or the corridor follower on a field
recording, repeatedly, without going back outside.

---

## Power

The whole pipeline drew about **3.1 A at 5 V**, measured at the input: 1.0 A idle, 1.6 A
with only `stereo_capture.py`, 3.1 A with the full launch file. That's more than the Xiaomi
power bank could supply, and the Pi crashed. The board itself is rated for 5 V 4 A.
`outdoor:=true` is not the cause, since it only changes the camera exposure; the extra current is the
compute of `stereo_depth.py` (plus remote view and Wi-Fi streaming), mostly on the
power-hungry big cores.

With the RealSense, depth is computed on the camera and the Pi does far less: in normal
mode the big cores are 18% busy (against 64% with the webcams), 2% with `low_power:=true`
(see [RealSense D435i](#realsense-d435i)). The measurements below are for the webcams.

### Low-power mode

```bash
ros2 launch launch/stereo.launch.py outdoor:=true low_power:=true
```

It publishes every third camera pair (about 5 Hz instead of 15 Hz), and runs the matcher on
the four A55 cores (cpu0–3) only, so the four A76 cores (cpu4–7) can stay idle. Everything
downstream (remote view, point cloud, corridor follower) then also does a third of the work.
Measured with the full launch file (remote view on, Foxglove off):

| | Depth rate | Little cores busy | Big cores busy | `remote_view.py` CPU |
|---|---|---|---|---|
| normal | 13.6 Hz | 38% | 64% | 46% |
| `low_power:=true` | 4.1 Hz | 76% | 8% | 12% |

About 4 Hz is enough to steer at walking pace (about 30 cm of travel per depth frame).
Measure the current with a USB meter to confirm it on your power bank.

### CPU governor

The Ubuntu image for this board sets every core to the `performance` governor at boot
(`cpu-governor.service`), which keeps all eight cores at full clock even when idle. The
`schedutil` governor lowers idle cores to 408 MHz and raises them only under load, which
saves power all the time without slowing the pipeline down. To switch now (until reboot):

```bash
echo schedutil | sudo tee /sys/devices/system/cpu/cpufreq/policy*/scaling_governor
```

To make it permanent, override the service (the override survives package updates):

```bash
sudo mkdir -p /etc/systemd/system/cpu-governor.service.d
printf '[Service]\nExecStart=\nExecStart=/usr/bin/bash -c "echo schedutil | tee /sys/bus/cpu/devices/cpu*/cpufreq/scaling_governor > /dev/null || true"\n' | sudo tee /etc/systemd/system/cpu-governor.service.d/schedutil.conf
sudo systemctl daemon-reload && sudo systemctl restart cpu-governor.service
cat /sys/devices/system/cpu/cpufreq/policy*/scaling_governor     # schedutil, three times
```

To undo it: `sudo rm -r /etc/systemd/system/cpu-governor.service.d`, then the
`daemon-reload` and `restart` line again.

### More savings

- `remote_view:=false foxglove:=false` when nobody is watching: no Wi-Fi streaming.
- A short, thick USB-C power cable: at ~3 A a thin cable drops enough voltage to crash the
  board even within the power bank's limit.
- The two C920s draw up to ~0.5 A each through the Pi. A powered USB hub fed from a second
  power-bank port takes that load off the Pi's input.
- If the power bank offers USB-PD at 9 V or 12 V, check the Orange Pi 5 Plus manual for
  whether its USB-C input accepts it; a higher voltage carries the same power with less current.

---

## Parameters

### `stereo_capture.py`

Set at startup with `--ros-args -p name:=value` or a settings file
(`--params-file config/capture_indoor.yaml` / `capture_outdoor.yaml`, which the launch file
uses). Those marked *live* can also be changed while running with
`ros2 param set /stereo_capture name value`.

| Parameter | Default | Description |
|---|---|---|
| `left_device` / `right_device` | `/dev/cam_left` / `/dev/cam_right` | camera devices |
| `width` / `height` | `640` / `480` | resolution (recalibrate if changed) |
| `fps` | `30` | camera frame rate requested |
| `publish_every` | `1` | publish every Nth captured pair (*live*) |
| `camera_info_dir` | `~/.ros/camera_info` | where `left.yaml` and `right.yaml` are read from |
| `apply_settings` | `true` | apply and keep checking the camera settings below |
| `left_exposure` / `right_exposure` | `300` / `312` | exposure in units of 100 µs; keep under ~330 for 30 fps (*live*) |
| `left_gain` / `right_gain` | `100` / `100` | gain, 0–255; the right one is adjusted automatically while `match_gain` is on (*live*) |
| `match_gain` | `true` | adjust the right camera's gain to match the left camera's brightness (*live*) |
| `white_balance` | `5000` | white balance in kelvin, both cameras (*live*) |
| `focus` | `0` | fixed focus position, both cameras; 0 = far (*live*) |
| `brightness` | `128` | camera brightness control, both cameras (*live*) |
| `power_line_frequency` | `1` | flicker filter: 1 = 50 Hz mains, 2 = 60 Hz (*live*) |
| `settings_check_sec` | `2.0` | how often to check the settings; 0 disables checking |
| `auto_exposure` | `false` | adjust both cameras' exposure (in shared steps) and the left gain from the left camera's brightness (*live*) |
| `target_brightness` | `110.0` | average brightness (0–255) automatic exposure aims for (*live*) |
| `max_auto_exposure` | `312` | longest exposure automatic exposure may use; lower it to reduce motion blur (*live*) |
| `max_auto_gain` | `192` | highest left gain automatic exposure may use (*live*) |
| `jpeg_quality` | `90` | quality of the `.../image_raw/compressed` topics used for recording (*live*) |
| `normalize` | `false` | histogram matching (+ CLAHE if enabled) before publishing (*live*) |
| `hist_match` | `true` | histogram-match right to left when normalizing (*live*) |
| `max_stretch` | `2.0` | most contrast stretch histogram matching may apply (*live*) |
| `clahe_clip` | `0.0` | CLAHE strength; `0` disables, try `1.5` (*live*) |
| `clahe_tiles` | `2` | CLAHE grid size; keep it small so tiles stay large (*live*) |
| `preview` | `false` | publish the side-by-side view on `/stereo_sync/preview` (*live*) |
| `preview_window` | `false` | show the side-by-side view in a window (`n` normalize, `l` lines) |
| `preview_lines` | `true` | horizontal guide lines on the preview (*live*) |
| `preview_scale` | `0.5` | preview size relative to the full pair |

Published topics: `/stereo_sync/{left,right}/image_raw`, `/stereo_sync/{left,right}/camera_info`,
`/stereo_sync/{left,right}/image_raw/compressed` (JPEG, only encoded while something such as a
recording subscribes), and `/stereo_sync/preview` when enabled.

Notes on exposure and gain:
- Exposure sets motion blur and frame rate, so pick it for the conditions: shorter
  outdoors and when driving fast, longer in dim rooms (up to ~330).
- Use **gain** to match the two cameras' brightness; that's what `match_gain` does.
- The newer C920 (right) only accepts certain exposure values (…, 78, 156, 312, 625)
  and rounds others down. The log tells you when that happens
  (`exposure_absolute: requested 300, camera uses 156`).

### `remote_view.py`

Small, rate-limited topics for viewing over Wi-Fi; each is only produced while something
subscribes. Set with `--ros-args -p name:=value`.

| Parameter | Default | Description |
|---|---|---|
| `rate` | `5.0` | Hz for `/remote/left/compressed` and `/remote/disparity/compressed` |
| `cloud_rate` | `2.0` | Hz for `/remote/points` |
| `max_points` | `15000` | points kept in `/remote/points` (about 0.5 MB each); lower it on weak Wi-Fi |
| `jpeg_quality` | `70` | JPEG quality of the image topics |
| `image_scale` | `0.5` | image size relative to full resolution |
| `image_topic` | `/stereo_sync/left/image_raw` | camera image to send (the launch file sets the RealSense colour image) |
| `depth_topic` | (empty) | empty: colour `/disparity`; a depth image topic (the launch file sets the RealSense's) is coloured instead |

### Matcher (`config/stereo_depth.yaml`)

`stereo_depth.py` reads `config/stereo_depth.yaml`. Every setting can be changed live,
e.g. `ros2 param set /stereo_depth uniqueness_ratio 10.0`, or with
`ros2 run rqt_reconfigure rqt_reconfigure` → `stereo_depth`. Save what you tuned with
`ros2 param dump /stereo_depth > config/stereo_depth.yaml`.
`config/disparity_params.yaml` holds the same matcher settings for `stereo_image_proc`
(`/disparity_node`); keep the two in step if you use both.

| Parameter | Value | Description |
|---|---|---|
| `sgbm_mode` | `3way` | `3way` multithreaded (fastest); `sgbm` 5 directions and `hh` 8 directions run on one core (`stereo_depth.py` only) |
| `drop_saturated` | `true` | drop pixels pinned at the top of the range: objects closer than the minimum distance (`stereo_depth.py` only) |
| `max_depth` | `10.0` | m; points further away are left out of `/points2`, 0 keeps all (`stereo_depth.py` only) |
| `threads` | `0` | OpenCV threads, 0 = all cores (`stereo_depth.py` only, set at startup) |
| `stereo_algorithm` | `1` | 1 = SGBM (denser), 0 = block matching (faster) (`stereo_image_proc` only) |
| `correlation_window_size` | `11` | matching patch size; larger fills plain areas but blurs edges |
| `P1` / `P2` | `968.0` / `3872.0` | smoothness penalties; keep at 8·window² and 32·window² |
| `disparity_range` | `192` | search range in pixels; sets the minimum distance and the width of the blind strip on the left (see below) |
| `min_disparity` | `0` | |
| `uniqueness_ratio` | `5.0` | rejects ambiguous matches; lower fills more, higher is stricter |
| `speckle_size` / `speckle_range` | `50` / `4` | removes small isolated blobs |
| `disp12_max_diff` | `2` | left-right consistency check |
| `full_dp` | `false` | `true` runs full 8-direction SGBM: more CPU for little gain (on the Orange Pi, ~3 Hz vs ~4 Hz disparity, coverage 65% either way) (`stereo_image_proc` only) |

Decimal parameters must be given as decimals (`5.0`, not `5`) when using `ros2 param set`.

The minimum measurable distance is about f × B / `disparity_range`. With f ≈ 600–670 px
and B ≈ 0.1 m: `256` → ~0.25 m, `192` → ~0.33 m, `128` → ~0.5 m, `96` → ~0.65 m, `64` → ~1.0 m.

Pick the range so it covers the **nearest floor the cameras can see**, at the bottom of the
image. That depends on how high the cameras are and how far they tilt down: nearest floor
≈ height / tan(tilt + 20°), the 20° being half the vertical field of view. Anything closer
than the minimum distance can't be measured, and the matcher fills it with random wrong
values. With the cameras 0.21 m up and tilted 12° down the nearest floor is ~0.34 m, so
`128` measured only 3% of the floor correctly and `192` measured 71%. A larger range costs
time (162 → 204 ms per frame on the little cores) and widens the blind strip on the left
(128 → 192 px). Raising or levelling the cameras lets you go back to `128`.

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
| `launch/stereo.launch.py` | starts the whole pipeline (live or replay) |
| `scripts/stereo_capture.py` | synchronized capture, camera settings, gain matching, automatic exposure, normalization, preview |
| `scripts/camera_controls.py` | camera settings, gain matching and automatic exposure through `v4l2-ctl`; must sit next to `stereo_capture.py` |
| `scripts/stereo_image_ops.py` | normalization and preview functions; must sit next to `stereo_capture.py` |
| `scripts/cam_setup.sh` | sets the cameras by hand, when `stereo_capture.py` isn't running |
| `scripts/calib_capture.py`, `scripts/calib_compute.py` | two-stage calibration |
| `scripts/remote_view.py`, `scripts/remote_view_ops.py` | small topics for viewing over Wi-Fi |
| `scripts/record.sh` | records a session for replaying later |
| `scripts/bag_decompress.py` | turns recorded JPEG images back into raw images for replay |
| `scripts/sync_check.py` | prints the timestamp difference between left and right frames |
| `scripts/rect_check.py` | checks the installed calibration still fits the cameras (rectified row offset) |
| `scripts/align_check.py` | live angle between the cameras, for lining them up parallel on the mount |
| `scripts/stereo_depth.py` | rectification, disparity and point cloud (multithreaded SGBM); replaces `stereo_image_proc` |
| `scripts/stereo_depth_ops.py` | rectification, matcher and point cloud functions; must sit next to `stereo_depth.py` |
| `config/stereo_depth.yaml` | tuned matcher settings for `stereo_depth.py` |
| `config/disparity_params.yaml` | the same matcher settings for `stereo_image_proc` |
| `config/capture_indoor.yaml`, `config/capture_outdoor.yaml` | camera settings for indoors (fixed exposure) and outdoors (automatic exposure) |
| `udev/99-stereo.rules` | `/dev/cam_left` and `/dev/cam_right` |

```bash
python3 tests/test_calibration_synthetic.py   # calibration recovers a known 104 mm, 1.31° geometry
python3 tests/test_normalize.py               # normalization corrects a darker right camera; stretch is limited
python3 tests/test_camera_controls.py         # settings, resets, gain matching and auto exposure on simulated C920s
python3 tests/test_rect_check.py              # rect_check passes a calibrated pair and fails a camera tilted 2°
python3 tests/test_align_check.py             # align_check recovers a known pitch, yaw and roll, with the right signs
python3 tests/test_stereo_depth.py            # depth of a rendered wall and box; 3-way agrees with slower SGBM modes
python3 tests/test_remote_view.py             # remote-view images and cloud thinning
```

None of the tests need ROS or the cameras.

---

## Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| `cannot open /dev/cam_left` | udev links missing (`ls -l /dev/cam_*`), or another program has the camera (`pkill -f usb_cam`) |
| No `camera settings applied` in the log | `v4l2-ctl` missing (`sudo apt install v4l-utils`), or `apply_settings` is false |
| Frame rate well below 15 Hz | exposure too long for 30 fps: lower `left_exposure` / `right_exposure` below ~330 |
| One image much darker | check `match_gain` is on; if the log says the right camera is at maximum gain, raise `right_exposure` |
| Normalized image grainy, warning about contrast stretch | the raw images are too far apart: fix exposure or gain, don't rely on normalization |
| Settings keep being re-applied | another program is changing the camera (e.g. a leftover `usb_cam` or `cam_setup.sh`): stop it |
| `v4l2-ctl ... Invalid or incomplete multibyte` | that control is inactive because its auto mode is on; set the auto control first |
| Calibrator window stays blank | left and right timestamps don't pair: use `stereo_capture.py`, check with `scripts/sync_check.py` |
| Calibration fails checks | not enough coverage at the image edges or too few tilted boards: capture more and recompute |
| Flat surface looks tilted or curved | calibration is off, or the cameras moved since calibrating: recalibrate |
| Sparse, speckled disparity although the scene is textured | the cameras moved since calibrating: run `scripts/rect_check.py`; if it fails, recalibrate |
| `no calibration in ...` or `... is for WxH but the camera delivers ...` in the capture log | install a calibration, or recalibrate at the resolution you're capturing |
| Distances consistently a few % off | wrong `--square`: measure the board and recompute |
| Large grey areas | plain or dark surfaces, glare: add light, try `normalize`, lower `uniqueness_ratio`, raise `correlation_window_size` |
| Points below the floor | reflections on shiny floors; filter points below the ground plane |
| Floor at the bottom of the depth image is random confetti, with a solid "near" band above it | the floor there is closer than the minimum distance: raise `disparity_range`, or raise or level the cameras (see [Matcher](#matcher-configstereo_depthyaml)) |
| Floor depth falls apart while driving but is fine standing still | the two webcams' frames are tens of ms apart; see Findings, "Moving breaks the floor" |
| `ros2 param set` type error | give decimal parameters as decimals (`5.0`) |
| Outdoors the image is white or the log says auto exposure is at its limits | check `outdoor:=true` was given; in very bright sun lower `target_brightness` |
| `/points2` works in Foxglove/RViz but a node subscribing to it gets nothing | the node asks for best-effort delivery, which silently drops multi-MB messages; subscribe with reliable delivery (as `remote_view.py` and the corridor follower do). Check with `ros2 topic echo /points2 --qos-reliability best_effort --field header.stamp` |
| A newly started node sees no topics from a running one (`ros2 topic hz` says not published) | the Wi-Fi network or IP address changed after the first one started: restart it |
| Pi crashes or reboots on a power bank | not enough current: run with `low_power:=true`, switch the governor to `schedutil` (see [Power](#power)) |
| Remote view stutters | close panels showing full-size topics; lower `max_points` or `rate` in `remote_view.py`; use 5 GHz Wi-Fi |
| `could not load disparity settings` at launch | only with `matcher:=stereo_image_proc`: it didn't start; check its output for errors |
| `stereo_left_optical` appears twice / TF errors | another `static_transform_publisher` started by hand is still running: stop it, the launch file publishes the camera position |

---

## Findings

Notes from getting this working, for anyone repeating it.

**Timing was the root cause of the early failures.** Two separate `usb_cam` nodes
stamped their frames up to ~300 ms apart, so the stereo nodes rarely paired frames and
calibrations made from hand-held boards were corrupted. `stereo_capture.py` grabs both
cameras back-to-back with a one-frame buffer and gives both frames the same timestamp.
The actual frames are still apart in time, because webcams have no hardware sync:
measured with the driver's frame timestamps, **22 ms median and up to ~94 ms**. That's
fine standing still, and the main limit while moving (see below).

**The ROS `cameracalibrator` didn't work with these cameras.** It only accepts poses
seen by both cameras, which pushes the board into the area both share, so the edges of
each image were never covered. The lens values came out different on every run (left
focal length 555, 625 and 666 px) and the stereo geometry was wrong by 3–8 cm. The
two-stage approach (each lens on its own, then the pair) fixed it: epipolar error 0.17 px,
rotation between cameras 2.98°, and depth within a few centimetres of a tape measure at ~1 m.

**A calibration can pass every check and still be wrong for the cameras.** After the
cameras were handled, the installed calibration still rectified its own images to 0.03 px,
but live frames came out 46 px apart vertically (about 4° of relative pitch). Only ~28% of
pixels got a depth and the point cloud was mostly noise. Nothing in the pipeline noticed,
hence `scripts/rect_check.py`. A few degrees of movement is enough, so the cameras need a
rigid mount and a quick check before each session.

**Camera settings matter as much as calibration.**
- Autofocus must be off: focusing changes the focal length and invalidates the calibration.
- Exposure, gain and white balance must be manual and matched, or patches look different
  to the matcher.
- `exposure_auto_priority` must be 0, or the cameras drop their frame rate in dim light.
- The cameras reset these controls when a program opens them. A separate settings script
  was fragile (run it too early and it's silently undone), so `stereo_capture.py` now applies
  the settings once streaming starts and checks them every 2 seconds.
- The two camera revisions need different gain for the same brightness, and the right
  amount changes with the lighting (day versus evening). Fixed values left the right image
  much darker at night; automatic gain matching keeps them aligned.

**Normalization only fixes small differences.** With one camera badly underexposed,
histogram matching stretched a nearly black image to match the other, which mostly
amplified sensor noise and JPEG artefacts, and CLAHE amplified it further. The stretch is
now limited and the raw brightness is matched with gain at the camera instead. CLAHE with
small tiles can also hurt matching, because the same object falls in different tiles in
the two images; it's off by default.

**Gaps in the depth image are expected.**
- Plain, dark and glossy surfaces give nothing to match.
- The leftmost `disparity_range` pixels can never be matched, because the right camera
  doesn't see that strip.
- Thin slivers next to object edges are visible to only one camera.
- Textured ground (soil, straw) fills in far better than a lab.

**Large messages need reliable delivery.** A full point cloud is about 4.9 MB. Nodes
that subscribed to it with best-effort delivery (the usual sensor-data setting) received
nothing at all, while Foxglove and RViz, which subscribe reliably, showed it fine: with
best effort, one lost network fragment discards the whole message. Subscribers to
`/points2` and other large topics use reliable delivery, keeping only the newest message.

**Moving breaks the floor, not the walls.** In a recording pushed along a corridor, the
share of floor pixels that agreed with the floor plane fell from 53% standing still to 14%
moving (1% on the bumpiest frames), while walls and objects stayed solid. Driving forward
makes the floor stream down the image, fastest at the bottom, and with the two frames
~22 ms (up to ~94 ms) apart the right camera sees it several pixels further on. That
misalignment varies across the image, so filtering doesn't undo it. Tested on the same frames:

| Change | Floor correct: still | moving | bumpiest |
|---|---|---|---|
| none (`disparity_range` 192, window 11) | 53% | 14% | 1% |
| Gaussian blur σ = 1 on both images | 51% | 15% | 2% |
| vertical-only blur σ = 1.5 | 37% | 12% | 1% |
| window 15 | 38% | 12% | 2% |
| shift the right image by the measured row offset | 54% | 16% | 5% |

What would help is less time between the two frames: pairing frames by their driver
timestamps (a few ms at best with free-running webcams), or a stereo camera with
hardware-synchronized sensors. Until then, drive slowly and expect the floor to come and
go in moving frames; a stiffer mount reduces the bumps.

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
- Visual-inertial odometry (RTAB-Map or VINS-Fusion) from the D435i's depth and its built-in IMU.
- Replay for RealSense recordings (decompress depth, then `depth_image_proc` to rebuild the cloud).
