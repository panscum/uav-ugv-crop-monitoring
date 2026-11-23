# Progress summary (as of 16 Nov 2026)

Goal: a UGV with no wheel encoders navigates crop rows from a global field map and a planned path.
A drone at ~10 m tracks it with a downward camera and sends absolute position fixes, which the UGV
fuses with its IMU, optical flow and a row-following camera.

## Architecture decided

- **Drone (Odroid XU4):** detect the UGV's white plate → project the detection to the ground using
  camera calibration + flight-controller attitude/position at the frame's capture time → publish the
  UGV pose in the **takeoff frame** with a timestamp (age) and uncertainty.
- **Link:** ESP-NOW (ESP32-S3 on the drone, ESP8266 on the UGV) for the low-latency pose stream;
  Wi-Fi only for video/debugging. No clock sync needed: packets carry their age.
- **UGV:** two EKFs: a local one (IMU + optical flow + zero-velocity updates) for smooth control,
  and a global one (adds drone fixes and row-camera measurements, with delayed-measurement handling).
  Steering closed on gyro yaw rate to absorb the servo's hysteresis.
- **Navigation:** a global layer (map + global EKF) decides which row and when to turn; a local layer
  (CV row follower) keeps the UGV centred inside the row.

## Done

| Area | Status |
|---|---|
| UGV detection (`car_detector.py`) | Working (white plate + dark-wheel check, tracking, recording, MJPEG stream) |
| Flight controller | Identified as **Matek H743-MINI**, confirmed **ArduPilot**, connected to the XU4 over USB; MAVLink attitude read works (`fc_attitude.py`) |
| XU4 software setup | pymavlink installed (lxml via apt); serial permissions |
| Camera control | Manual focus at infinity, fixed exposure (2 ms) and white balance; applied automatically by udev + systemd, and re-applied when the scripts open the camera |
| Camera calibration | `calibrate_camera.py` (auto-capture, browser preview) and a printable checkerboard written; **calibration run still to be done** |
| Localizer (`ugv_localizer.py`) | Ray-casting projection with full attitude, lens distortion, camera mount rotation/offset, plate-height correction; height from rangefinder / FC position / plate size / fixed; takeoff origin at arming; time-matched FC pose; uncertainty model; JSON, UDP, binary serial and MJPEG outputs; live terminal dashboard; `--no-fc` indoor mode. Verified in simulation: ~1–2 cm position error, ~1° heading error across tilted/rotated/distorted cases |
| Logging & recording | `ugv_localizer.py` records annotated + raw video, a per-frame JSON log, every sent packet (`sent_packets.csv`) and events per run; serial link to the ESP32 reconnects automatically |
| UGV ESP-NOW + motor firmware | Group firmware UGV_SERIAL_V4 (`ugv/orangepi_esp_link/`) receives poses alongside USB motor control; optimised receive header added; link verified end to end (poses matching the XU4 dashboard received) |
| ESP32-C3 transmitter | Soldered, self-tested (all checks passed), flashed with the transmitter; antenna only reliable at some angles, needs reduced TX power (pending) |
| ESP-NOW sender | `drone_espnow_tx.ino` flashed to the **ESP32-S3** and verified running (status line OK) |
| ESP-NOW receiver | `ugv_espnow_rx_8266.ino` on the **ESP8266**, receiving at 921600 baud; ESP32 version also written |
| Documentation | Workflow document + PDF, run guide, message formats, this summary, equipment list |

## Next steps

1. **Calibrate the camera** and confirm RMS < 0.5 px.
2. **Indoor end-to-end test** with `--no-fc`: check POSE lines on the ESP8266 and measure accuracy
   by moving the car known distances.
3. **Connect a GPS + compass** to the flight controller (SERIAL3/USART2), calibrate the compass and
   accelerometer, set `GPS_POS1_*`; then test with the FC: tilt test, then a hover test outside.
4. **USB ports on the XU4:** use Ethernet for ground tests; get a **powered USB hub** for flight
   (Wi-Fi + camera + FC + S3), or move the FC to TELEM2 via the S3 UART.
5. **Orange Pi side:** parse `POSE` lines and feed them to the global EKF (`robot_localization`),
   resolving the 180° yaw ambiguity against the IMU heading.
6. **UGV odometry:** fit the ADNS-3080 (with LED, fixed height or VL53L1X) and/or tap the BLDC Hall
   sensors; gyro yaw-rate steering loop.
7. **Row follower:** output lateral offset as well as heading; Excess-Green segmentation; confidence
   output; end-of-row detection; feed row heading/offset into the global EKF.
8. Optional upgrades: downward rangefinder on the drone (e.g. TFmini), RTK GPS, unique MAC in
   `PEER_MAC` instead of broadcast, plate marker for unambiguous heading.

## Known limitations

- Without RTK, drone fixes are good to roughly 0.5–2 m (drone GPS/yaw error dominate), so the UGV
  needs its own camera to stay inside rows.
- Heading from the plate is 180° ambiguous.
- Without GPS the fixes are only relative to the point below the drone (flagged in every packet).
- The start of `ugv_localizer.py` must happen before arming for the takeoff origin to be correct.
