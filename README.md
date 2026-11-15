# UAV–UGV Crop Monitoring

A cooperative aerial–ground system for crop fields: a drone (UAV) flying above the field and a
ground robot (UGV) working between the rows.

## Project sections

| Section | Status | What it covers |
|---|---|---|
| [`ugv_navigation/`](ugv_navigation/) | **In progress (part 1)** | The drone tracks the UGV from ~10 m with a downward camera and streams its position over ESP-NOW, so the UGV (no wheel encoders) can localise itself and follow crop rows from a global field map and a planned path |
| *(future sections)* | Planned | Further parts of the crop-monitoring project will be added here as their own folders |

Each section is self-contained: its own README, run guide, code and docs.

## Repository layout

```
uav-ugv-crop-monitoring/
├── README.md              ← this file (project overview)
└── ugv_navigation/        ← part 1: UAV-assisted UGV localisation and navigation
    ├── README.md          ← section overview and contents
    ├── RUNNING.md         ← exact setup steps and commands
    ├── MESSAGE_FORMATS.md
    ├── PROGRESS.md
    ├── EQUIPMENT.md
    ├── drone_xu4/         ← runs on the drone's Odroid XU4
    ├── esp32/             ← ESP-NOW sketches (drone ESP32-S3, UGV ESP8266/ESP32)
    ├── setup/             ← XU4 camera setup (udev/systemd)
    └── docs/              ← workflow PDF, calibration checkerboard
```

## Getting the code onto each computer

```bash
git clone <repo-url>
cd uav-ugv-crop-monitoring/ugv_navigation
# later, to update:
git pull
```

Recordings, videos and logs are kept out of git (see `.gitignore`).
