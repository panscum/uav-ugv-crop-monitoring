# UGV navigation (part 1 of UAV–UGV Crop Monitoring)

A drone tracks a ground robot (UGV) from above and streams its position to the UGV over ESP-NOW,
so the UGV (which has no wheel encoders) can correct its own drift while following crop rows.

## Contents

| Path | What it is |
|---|---|
| `RUNNING.md` | **Start here.** Exact setup steps and commands to run detection and send the pose to the UGV |
| `MESSAGE_FORMATS.md` | Dashboard, JSON, 24-byte binary packet, and `POSE` line formats |
| `PROGRESS.md` | What's done, what's next, known limitations |
| `EQUIPMENT.md` | All hardware in use, plus recommended additions |
| `drone_xu4/ugv_localizer.py` | Main program: detection + flight-controller pose → UGV position in the takeoff frame; dashboard, JSON/UDP, serial to the S3, video stream; `--no-fc` indoor mode |
| `drone_xu4/car_detector.py` | White-plate UGV detector (imported by `ugv_localizer.py`) |
| `drone_xu4/calibrate_camera.py` | Checkerboard camera calibration → `camera_calib.json` |
| `drone_xu4/fc_attitude.py` | Test: print the drone's attitude from the FC over MAVLink |
| `esp32/drone_espnow_tx/` | ESP32-S3 sketch on the drone: serial packets → ESP-NOW broadcast |
| `esp32/ugv_espnow_rx_8266/` | ESP8266 sketch on the UGV: ESP-NOW → `POSE` lines over USB serial |
| `esp32/ugv_espnow_rx_esp32/` | Same receiver for an ESP32 (adds RSSI) |
| `setup/` | XU4 camera-settings script, systemd service and udev rules |
| `docs/Drone-UGV_Crop_Navigation_Workflow.pdf` | Full system workflow document |
| `docs/checkerboard_9x6_25mm_A4.pdf` | Printable calibration checkerboard |

## Quick start (indoor, no flight controller)

```bash
cd ugv_navigation/drone_xu4
python3 ugv_localizer.py --plate-length 0.438 --plate-width 0.204 --plate-height 0.184 \
    --no-fc --fixed-height 1.50 --serial /dev/ttyACM0 --stream 8080
```

Note: the workflow PDF was written earlier in the project. Where it and the code differ (e.g. the
UGV-side ESP is now an ESP8266, and the FC link is USB), `RUNNING.md` and the code are current.
