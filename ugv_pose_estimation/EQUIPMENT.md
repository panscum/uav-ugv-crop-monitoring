# Equipment (as of 16 Nov 2026)

## Drone (UAV)

| Item | Details | Role / notes |
|---|---|---|
| Flight controller | **Matek H743-MINI** (STM32H743VIT6), running **ArduPilot** (target `MATEKH743`) | Attitude + position from takeoff over MAVLink. TELEM2 = USART1 (TX1/RX1), GPS1 = USART2, RC on RX6/TX6 (SERIAL7) |
| RC receiver | Connected to the FC | Manual control and failsafes; separate from the companion link |
| Companion computer | **Odroid XU4** (32-bit ARM, Ubuntu 20.04-era, 3 USB ports + Ethernet) | Runs `car_detector.py` / `ugv_localizer.py`. GPIO UART is **1.8 V**, so use USB to talk to 3.3 V devices |
| FC ↔ XU4 link | FC micro-USB → XU4 USB (`/dev/ttyACM*`) | Alternative for flight: TELEM2 through the S3's UART |
| Camera | **Logitech webcam** (USB ID 046d; C920/C922-type: manual focus, pan/tilt/zoom controls) | Downward-facing; 640×480 MJPG; focus at infinity, exposure 2 ms, fixed white balance |
| ESP-NOW transmitter (alt.) | **ESP32-C3 Mini**, MAC `90:DA:72:8A:5A:A8` | Smaller and lighter; antenna weak at some angles, needs reduced TX power |
| ESP-NOW transmitter | **ESP32-S3 DevKit**, MAC `7C:4F:AD:2A:9F:04` (two USB-C ports: native "USB" = 303A:1001, and "UART" via a USB-serial bridge chip) | Runs `drone_espnow_tx.ino`; receives packets from the XU4 over USB and broadcasts them on Wi-Fi channel 1 |
| Wi-Fi adapter | USB, on the XU4 | Network for SSH / video stream (phone hotspot, 172.20.10.x) |
| GPS + compass | **Not yet connected** | Needed for takeoff-frame positions outdoors |

## Ground robot (UGV)

| Item | Details | Role / notes |
|---|---|---|
| Chassis | 4-wheel drive, **single BLDC** motor | No wheel encoders yet (Hall-sensor tap or motor-shaft magnetic encoder possible) |
| Steering | **Servo** | Strong, unpredictable hysteresis, so steering is closed on gyro yaw rate |
| Controller | **ESP32** | Low-level control and sensor reading |
| Main computer | **Orange Pi 5 Plus** | EKFs, planning, row-following camera; no built-in Wi-Fi (M.2 card if needed) |
| IMU | **Wheeltec N100** | Gyro for heading/yaw rate (magnetometer unreliable near the BLDC) |
| Optical flow | **ADNS-3080** (planned), downward with LED | Encoder substitute; needs a fixed mount height or a VL53L1X rangefinder |
| Row camera | Forward-facing camera | CV row follower (sliding-window prototype) |
| ESP-NOW receiver | **ESP8266** (NodeMCU-type, CH340 USB), MAC `60:01:94:70:53:ED` | Runs `ugv_espnow_rx_8266.ino`; prints `POSE` lines at 921600 baud to the Orange Pi |
| Top plate | White plate, **0.438 m × 0.204 m**, top **0.184 m** above the ground | What the drone detects |

## Development tools

| Item | Details |
|---|---|
| Laptop | Windows; Arduino IDE 2.2.1 with **esp32 3.3.12** (Espressif) and ESP8266 board packages; USB-serial driver for the S3's UART port installed |
| Ground station | Mission Planner (ArduPilot configuration, calibration, firmware) |
| Calibration target | Printed checkerboard, 10×7 squares of 25 mm (`docs/checkerboard_9x6_25mm_A4.pdf`) |

## Recommended additions

| Item | Why |
|---|---|
| **Powered USB hub** | XU4 has 3 USB ports; flight needs Wi-Fi + camera + FC + S3 |
| **GPS + compass module** (for ArduPilot) | Absolute takeoff-frame positions; compass for true north |
| Downward rangefinder (e.g. TFmini / lidar) | Accurate height above the crop/ground (baro drifts ~1 m) |
| VL53L1X (or PMW3901 + VL53L1X board) | Height for the UGV's optical-flow sensor |
| RTK GPS (optional) | Biggest single accuracy upgrade for drone fixes |
| Asymmetric marker on the plate (optional) | Removes the 180° heading ambiguity |
