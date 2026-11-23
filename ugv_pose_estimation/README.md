# UGV pose estimation (part 1 of UAV–UGV Crop Monitoring)

The drone (UAV) films the ground robot (UGV) from above, works out its position in metres, and
streams it over ESP-NOW. The UGV (which has no wheel encoders) uses these fixes to correct its own
drift.

```
UAV (uav/)                                                     UGV (ugv/)
Webcam ──► XU4: ugv_localizer.py ──USB──► ESP32-S3/C3          ESP8266 ──USB──► Orange Pi
                 ▲                        drone_espnow_tx  ═══► straight_test (V4)  espnow_monitor.py
Flight controller (MAVLink,                  ESP-NOW, ch 1      or ugv_espnow_rx_8266
optional indoors)
```

UGV top plate (what the drone detects): **0.438 m × 0.204 m, top 0.184 m above the ground.**

## Folders

| Path | Runs on | What it is |
|---|---|---|
| [`uav/`](uav/) | drone | Everything on the drone: XU4 detection + pose code, the ESP-NOW transmitter, XU4 setup |
| [`ugv/`](ugv/) | ground robot | Everything on the UGV: ESP-NOW receivers and the Orange Pi ↔ ESP link |
| `docs/` | — | Workflow PDF, printable calibration checkerboard |
| `RUNNING.md` | — | **Start here.** Exact setup steps and commands, in order |
| `MESSAGE_FORMATS.md` | — | Dashboard, JSON, the 24-byte radio packet, `POSE` lines, logs |
| `PROGRESS.md` | — | What's done, what's next, known limitations |
| `EQUIPMENT.md` | — | All hardware in use |

## Quick start (indoor, no flight controller)

```bash
cd ugv_pose_estimation/uav/xu4
python3 ugv_localizer.py --plate-length 0.438 --plate-width 0.204 --plate-height 0.184 \
    --no-fc --fixed-height 1.50 \
    --serial /dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_7C:4F:AD:2A:9F:04-if00 \
    --stream 8080
```

On the UGV's Orange Pi, while parked: `cd ugv_pose_estimation/ugv/orangepi_esp_link && python3 espnow_monitor.py --receive-only`

Note: the workflow PDF was written early in the project; where it differs from `RUNNING.md` and the
code, those are current.
