# UAV (drone) side

| Path | Runs on | What it is |
|---|---|---|
| `xu4/ugv_localizer.py` | Odroid XU4 | Main program: detects the UGV, combines it with the flight controller's attitude/position (or `--no-fc` for indoor tests), computes the UGV pose in the takeoff frame, sends it to the ESP32, shows a live dashboard, streams video, and records video + logs for every run |
| `xu4/car_detector.py` | Odroid XU4 | White-plate UGV detector (imported by `ugv_localizer.py` and `calibrate_camera.py`) |
| `xu4/calibrate_camera.py` | Odroid XU4 | Checkerboard camera calibration → `camera_calib.json` (keep it in `xu4/`) |
| `xu4/fc_attitude.py` | Odroid XU4 | Test: print the drone's attitude from the flight controller over MAVLink |
| `xu4_setup/` | Odroid XU4 | Fixed focus/exposure/white balance for the webcam, applied automatically (udev + systemd) |
| `esp32_transmitter/drone_espnow_tx/` | ESP32-S3 or ESP32-C3 | Reads 24-byte pose packets from the XU4 over USB and broadcasts them over ESP-NOW (channel 1) |
| `esp32_tools/c3_selftest/` | ESP32-C3 | Health check after soldering: chip, flash, Wi-Fi, ESP-NOW, shorted/bridged pins |

Drone ESP32 boards: **S3** (MAC `7C:4F:AD:2A:9F:04`, good antenna, use this one) and **C3**
(MAC `90:DA:72:8A:5A:A8`; its antenna only transmits reliably at some angles, so it needs
`WiFi.setTxPower(WIFI_POWER_8_5dBm)` before use).

Arduino IDE settings for the transmitter: **ESP32S3 Dev Module** / **ESP32C3 Dev Module**,
**USB CDC On Boot: Enabled**.

See `../RUNNING.md` for the commands and `../MESSAGE_FORMATS.md` for what is sent and logged.
