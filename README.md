# UAV–UGV Crop Monitoring

A cooperative aerial–ground system for crop fields: a drone (UAV) flying above the field and a
ground robot (UGV) working between the rows.

## Project sections

| Section | Status | What it covers |
|---|---|---|
| [`ugv_pose_estimation/`](ugv_pose_estimation/) | **In progress (part 1)** | The drone tracks the UGV from ~10 m with a downward camera and streams its position over ESP-NOW, so the UGV (no wheel encoders) can localise itself and follow crop rows from a global field map and a planned path. Split into `uav/` (drone code) and `ugv/` (car code) |
| [`ugv_stereo/`](ugv_stereo/) | **In progress (part 2)** | Depth on the UGV from an Intel RealSense D435i (or, originally, two C920 webcams with synchronized capture, two-stage calibration and stereo matching on the Pi), Orange Pi 5 Plus, ROS 2 Humble: a point cloud of the ground ahead, for following furrows between raised crop rows |
| [`ugv_corridor_following/`](ugv_corridor_following/) | **In progress (part 3)** | Keeps the UGV centred between two walls using the stereo point cloud (floor and wall fitting, offset and heading, steering output). A rehearsal for following furrows between crop rows |
| *(future sections)* | Planned | Further parts of the crop-monitoring project will be added here as their own folders |

Each section is self-contained: its own README, run guide, code and docs.

## Repository layout

```
uav-ugv-crop-monitoring/
├── README.md              ← this file (project overview)
├── ugv_pose_estimation/   ← part 1: UAV camera → UGV pose → ESP-NOW → UGV
│   ├── README.md          ← setup, calibration, running, parameters, findings
│   ├── MESSAGE_FORMATS.md ← every message and log format
│   ├── uav/               ← drone: XU4 code + setup, ESP32 transmitter, tools
│   ├── ugv/               ← car: pose_receiver (ESP8266 firmware + Orange Pi monitor), tools
│   ├── tests/             ← synthetic pose-estimate test
│   └── docs/              ← workflow PDF, calibration checkerboard
├── ugv_stereo/            ← part 2: UGV stereo vision (ROS 2)
│   ├── README.md          ← setup, running, calibration, lessons learned
│   ├── launch/            ← one-command start (live, outdoor or replay)
│   ├── scripts/           ← capture, camera settings, calibration, remote view, recording
│   ├── config/            ← matcher settings, indoor/outdoor camera settings
│   ├── udev/              ← stable /dev/cam_left and /dev/cam_right
│   └── tests/             ← synthetic calibration test
└── ugv_corridor_following/ ← part 3: centring between walls from stereo depth (ROS 2)
    ├── README.md          ← running, testing on the robot, parameters, how it works
    ├── scripts/           ← corridor_follower node, geometry, debug view
    ├── config/            ← corridor_params.yaml
    └── tests/             ← simulated corridor test
```

## Getting the code onto each computer

```bash
git clone <repo-url>
cd uav-ugv-crop-monitoring/ugv_pose_estimation   # or ugv_stereo / ugv_corridor_following on the UGV's Orange Pi
# later, to update:
git pull
```

Recordings, videos and logs are kept out of git (see `.gitignore`).
