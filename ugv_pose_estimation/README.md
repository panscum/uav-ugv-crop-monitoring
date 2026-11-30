# UGV pose estimation

The drone (UAV) films the ground robot (UGV) from above, works out the UGV's position in
metres and streams it to the UGV over ESP-NOW. The UGV has no wheel encoders, so these
absolute fixes are what correct its IMU and odometry drift.

```
                UAV (uav/)                                        UGV (ugv/)
webcam ─▶ ugv_localizer.py ─USB─▶ drone ESP32 ═ESP-NOW ch 1═▶ ESP8266 ─USB─▶ Orange Pi
             (XU4)  ▲    │        drone_espnow_tx             straight_test   espnow_monitor.py
                    │    ▼                                    (UGV_SERIAL_V4)  + session logs
      flight controller  dashboard, video stream, recordings + logs
      (--no-fc indoors)
```

- [Setup](#setup)
- [Calibration](#calibration)
- [Running pose estimation](#running-pose-estimation)
- [Parameters](#parameters)
- [Tools and tests](#tools-and-tests)
- [Troubleshooting](#troubleshooting)
- [Findings](#findings)
- [Next steps](#next-steps)

Field-by-field formats of every message and log: [`MESSAGE_FORMATS.md`](MESSAGE_FORMATS.md).
The car's receiver has its own detailed reference: [`ugv/pose_receiver/README.md`](ugv/pose_receiver/README.md).

---

## Setup

### Hardware

| | |
|---|---|
| Flight controller | Matek H743-MINI, ArduPilot (`MATEKH743`), USB to the XU4 |
| Companion computer | Odroid XU4 (32-bit ARM). Its GPIO UART is 1.8 V, so everything connects by USB |
| Drone camera | Logitech C920-type webcam (`046d`), pointing straight down, 640×480 |
| Drone ESP32 | **ESP32-S3** DevKit, MAC `7C:4F:AD:2A:9F:04` (use this one); ESP32-C3 Mini, MAC `90:DA:72:8A:5A:A8` (weak antenna, see [Findings](#findings)) |
| Car ESP | ESP8266 NodeMCU (CH340 USB), MAC `60:01:94:70:53:ED`; ESC on D1/GPIO5, steering on D2/GPIO4 |
| Car computer | Orange Pi 5 Plus |
| UGV top plate | white, **0.438 × 0.204 m**, top **0.184 m** above the ground (what the drone detects) |

The two ESPs talk directly on Wi-Fi **channel 1**; no Wi-Fi network is needed. Both USB
serial links run at **921600 baud**.

### Install

Commands are run from this folder (`uav-ugv-crop-monitoring/ugv_pose_estimation`) unless a
step says otherwise.

**XU4 (drone):**

```bash
sudo apt update
sudo apt install python3-lxml python3-serial python3-opencv v4l-utils tmux
pip3 install pymavlink                     # if it fails: pip3 install --no-deps pymavlink
sudo usermod -aG dialout $USER             # serial access; log out and back in

# webcam focus/exposure/white balance, applied automatically whenever it is plugged in
sudo cp uav/xu4_setup/cam-setup.sh /usr/local/bin/ && sudo chmod +x /usr/local/bin/cam-setup.sh
sudo cp uav/xu4_setup/cam-setup@.service /etc/systemd/system/
sudo cp uav/xu4_setup/99-webcam.rules /etc/udev/rules.d/
sudo systemctl daemon-reload && sudo udevadm control --reload-rules
v4l2-ctl -d /dev/video0 -C focus_auto,exposure_auto      # after re-plugging: 0 and 1
```

**Orange Pi (car):**

```bash
cd ugv/pose_receiver
python3 -m venv .venv && .venv/bin/python -m pip install -r requirements.txt
```

**ESP firmware** (Arduino IDE or `arduino-cli`):

| Board | Sketch | Board settings |
|---|---|---|
| Drone ESP32 | `uav/esp32_transmitter/drone_espnow_tx/` | ESP32S3 / ESP32C3 Dev Module, **USB CDC On Boot: Enabled** |
| Car ESP8266 | `ugv/pose_receiver/ugv_test/firmware/straight_test/` (keep all three headers beside the `.ino`) | NodeMCU 1.0 (ESP-12E Module); motor power **off** while uploading |

```bash
# car firmware, from ugv/pose_receiver/ on the Orange Pi
arduino-cli compile --fqbn esp8266:esp8266:nodemcuv2 ugv_test/firmware/straight_test
arduino-cli upload  --fqbn esp8266:esp8266:nodemcuv2 \
  --port /dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0 ugv_test/firmware/straight_test
```

Find serial ports with `ls -l /dev/serial/by-id/` and always pass the **full** path:

| Device | `by-id` name |
|---|---|
| Drone ESP32 (S3) | `usb-Espressif_USB_JTAG_serial_debug_unit_7C:4F:AD:2A:9F:04-if00` |
| Flight controller | contains `ArduPilot` |
| Car ESP8266 | `usb-1a86_USB2.0-Serial-if00-port0` |

---

## Calibration

The drone camera's focal length and lens distortion must be known, or every position comes
out scaled wrong. Recalibrate if the resolution, zoom or lens changes.

### 1. Print the board

Print `docs/checkerboard_9x6_25mm_A4.pdf` at **100 %** (the ruler on it must measure 100 mm),
tape it flat to card, and measure one square.

### 2. Capture and compute

On the XU4, in `uav/xu4/`:

```bash
python3 calibrate_camera.py --square 0.025 --stream 8080
```

Watch `http://<xu4-ip>:8080` and move the board over the whole image: centre, corners and
edges, tilted, 1–2 m away. A frame is captured automatically each time the board is somewhere
new; after 25 it computes the result.

### 3. Check

It writes `camera_calib.json` next to the script. An RMS reprojection error below 0.5 px is
good. Then, with the UGV directly below the camera, the dashboard's `plate` height should agree
with the measured (or GPS) height; a large gap (e.g. 1.92 m against 1.50 m) means the
calibration is missing or wrong.

---

## Running pose estimation

```bash
# 1. car, parked: receive and display poses (owns the ESP8266's USB port)
cd ugv/pose_receiver && .venv/bin/python espnow_monitor.py --receive-only

# 2a. drone, indoor test: camera on a stand pointing down, no flight controller (in uav/xu4/)
python3 ugv_localizer.py --plate-length 0.438 --plate-width 0.204 --plate-height 0.184 \
  --no-fc --fixed-height 1.50 \
  --serial /dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_7C:4F:AD:2A:9F:04-if00 \
  --stream 8080

# 2b. drone, flight: inside tmux, started on the ground BEFORE arming
tmux new -s ugv
python3 ugv_localizer.py --plate-length 0.438 --plate-width 0.204 --plate-height 0.184 \
  --fc /dev/serial/by-id/<ArduPilot entry> \
  --serial /dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_7C:4F:AD:2A:9F:04-if00 \
  --stream 8080
```

`--fixed-height` is the lens-to-floor distance in metres. Add `--hfov 70` until the camera is
calibrated. In tmux, Ctrl+B then D leaves it running if the Wi-Fi drops; `tmux attach -t ugv`
brings it back. Stop with Ctrl+C on both machines so videos and logs are closed properly.

**For the two-phase mission** ([`../MISSION.md`](../MISSION.md)) add **`--origin ekf`** to
2b in both phases. In phase 1 the same command records the survey: keep the raw video (no
`--no-raw` / `--no-record`), because the field map is built afterwards from that recording
(raw video + the drone pose logged for every frame in `detections.jsonl`) by
[`uav_field_mapping/scripts/build_map.py`](../uav_field_mapping/). Don't reboot the flight
controller between the phases: the EKF origin is set once per boot.

**What to expect:** the XU4 dashboard shows **UGV FOUND**, **SERIAL connected** and a rising
packet count; the car monitor shows **FRESH**, a rising accepted count and the same x/y.

### Frames

- **Flight:** metres from the drone's takeoff point (set when it arms), x = north, y = east.
  Needs a GPS fix; without one, positions are relative to the point below the drone (flag bit 0
  clear).
- **`--no-fc`:** metres from the floor point directly below the camera, x = the direction the
  top of the image faces.
- **Heading** is ambiguous by 180° (the plate looks the same front and back).

### Viewing the output

- **XU4 terminal:** live dashboard (UGV position, distance and bearing, drone attitude, height
  sources, serial and logging status).
- **Browser:** `http://<xu4-ip>:8080`, the camera view with the detection drawn on it.
- **Car terminal:** `espnow_monitor.py` shows FRESH / STALE / NO POSE, x/y, heading, sigma, flags
  and packet counters. While the car is driving its controller owns the USB port: run
  `python3 espnow_monitor.py` (without `--receive-only`) from the same installation to watch.

### Logs

| Where | What |
|---|---|
| XU4: `~/recordings/<YYYYmmdd_HHMMSS>/` | annotated and raw video (60 s segments), `sent_packets.csv` (every packet sent, with hex), `detections.jsonl` (every frame), `events.log`, `run_info.json` |
| Car: `ugv/pose_receiver/results/espnow-logs/` | `espnow-<Asia/Karachi start time>_PKT.jsonl`: every displayed sample (~5 Hz), start and end records |

Match a drone `sent_packets.csv` row to the car log by `seq` to check delivery and delay. Both
videos take roughly 5–8 GB per hour; recording stops by itself below 500 MB free.

---

## Parameters

### `ugv_localizer.py`

| Option | Default | Description |
|---|---|---|
| `--plate-length` / `--plate-width` / `--plate-height` | — / — / `0` | UGV plate size and height above ground, metres (0.438 / 0.204 / 0.184) |
| `--serial` | off | drone ESP32 port; packets are sent only when this is set |
| `--fc` | auto-detect | flight controller port |
| `--no-fc` + `--fixed-height` | off | indoor mode: fixed camera pointing down at this height |
| `--fixed-yaw` | `0` | with `--no-fc`: direction the top of the image faces, degrees |
| `--height-source` | `auto` | `auto` = rangefinder, then FC/GPS height, then plate size; or force `rangefinder` / `local` / `plate` / `fixed` |
| `--origin` | `arm` | takeoff origin: pose at arming, first pose seen (`start`), or the EKF origin (`ekf`). **Use `ekf` for the two-phase mission** (both the survey recording and phase 2), so the field map and the UGV fixes share one frame |
| `--calib` / `--hfov` | `camera_calib.json` / — | camera calibration; `--hfov` is a rough fallback (degrees) |
| `--cam-rot` | `0` | camera rotation about its axis: 0 = image top toward the nose, then 90 / 180 / 270 |
| `--cam-offset` | `0,0,0` | camera position from the flight controller, metres forward, right, down |
| `--cam-latency` | `0.06` | seconds from exposure to frame arrival |
| `--stream` | off | port for the browser video stream |
| `--enu` | off | ROS axes (x east, y north) instead of NED |
| `--json` / `--udp host:port` / `--quiet` | dashboard | machine-readable output, or none |
| `--no-raw` / `--no-record` / `--no-log` | record everything | annotated video only / logs only / nothing saved |
| `--record-dir` | `~/recordings` | parent folder for run folders |

### `espnow_monitor.py` (car)

| Option | Default | Description |
|---|---|---|
| `--receive-only` | off | open the ESP's USB port and poll it (parked only); without it, read the snapshot written by the driving controller |
| `--serial-port` | `/dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0` | car ESP port |
| `--baud` | `921600` | `115200` only to diagnose an old firmware |
| `--json` | off | raw JSON lines instead of the readable display |
| `--log-dir` | `results/espnow-logs/` | where session logs go |

### Firmware settings

| File | Setting | Value |
|---|---|---|
| `drone_espnow_tx.ino` | `WIFI_CHANNEL` | `1`; must match the car |
| | `UART_BAUD` | `921600` (ignored on native USB) |
| | `PEER_MAC` | `FF:FF:FF:FF:FF:FF` = broadcast; set the car's MAC to send to it only |
| car `EspNowPose.h` | `WIFI_CHANNEL` | `1`; must match the drone |
| car `PacedSerial.h` | burst size / pause | 32 bytes / 1 ms |

### `cam-setup.sh`

Sets focus to infinity (manual), `exposure_auto_priority=0`, manual exposure `20` (2 ms, in
units of 100 µs) and white balance 5500 K. 2 ms avoids motion blur outdoors; raise
`exposure_absolute` (e.g. 80) for indoor tests if detection drops.

### `calibrate_camera.py`

| Option | Default | Description |
|---|---|---|
| `--square` | required | square size in metres (sets the scale of every position) |
| `--board` | `9x6` | inner corners, columns × rows |
| `--frames` | `25` | captures to collect |
| `--stream` / `--show` | off | browser preview / local window |
| `--from-dir` | — | recompute from saved images in `calib_images/` |
| `--out` | `camera_calib.json` | result |

---

## Tools and tests

| File | Purpose |
|---|---|
| `uav/xu4/ugv_localizer.py` | detection → pose → ESP32, dashboard, stream, recording |
| `uav/xu4/car_detector.py` | white-plate detector; must sit next to `ugv_localizer.py` |
| `uav/xu4/calibrate_camera.py` | camera calibration |
| `uav/xu4/fc_attitude.py` | prints the drone's roll/pitch/yaw from the flight controller |
| `uav/xu4_setup/` | webcam settings script, systemd service, udev rules |
| `uav/esp32_transmitter/drone_espnow_tx/` | drone ESP32 firmware |
| `uav/tools/c3_selftest/` | ESP32-C3 health check after soldering: chip, flash, Wi-Fi, ESP-NOW, shorted or bridged pins |
| `ugv/pose_receiver/` | car firmware (UGV_SERIAL_V4: motor control + pose reception), serial driver, monitor, logs |
| `ugv/tools/espnow_rx_test/` | ESP8266 radio-link test that prints `POSE,...` lines; no motor control, re-flash the car firmware afterwards |

```bash
python3 tests/test_localizer_synthetic.py
cd ugv/pose_receiver && .venv/bin/python -m unittest \
  ugv_test.test_serial_link ugv_test.test_espnow_telemetry ugv_test.test_espnow_monitor
```

The first renders the plate into a virtual camera with lens distortion from known drone poses
(tilted, yawed, camera rotated, 3–8 m) and checks that the real detector and projection recover
the UGV within 5 cm and 3°. The second tests the car's serial driver, snapshot and monitor.
Neither needs hardware.

---

## Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| Dashboard: **NOT FOUND** | plate not in view, or too dark: check the stream, raise exposure indoors |
| Dashboard: **SERIAL DISCONNECTED** | wrong `--serial` path, or the ESP32 reset; it reconnects by itself once the port is back |
| `could not open port usb-Espressif...` | the `/dev/serial/by-id/` part of the path is missing |
| `No heartbeat` | flight controller not on ArduPilot, wrong port, or Mission Planner has the port; use `--no-fc` indoors |
| Car: `rx: 0, bad: 0` | nothing received: drone not sending (car not found, no `--serial`), channel mismatch, or a weak transmitter (C3) |
| Car: packets only at some angles | C3 antenna: use the S3 or lower its transmit power |
| Car: pose stuck, `age_ms` 65535 | no new packet for over 65 s; check the drone side |
| Car: unreadable serial line | old firmware without paced output: re-upload `straight_test` |
| `Permission denied` on a port | `sudo usermod -aG dialout $USER`, then log in again |
| Camera settings revert | normal on opening; the scripts re-apply `cam-setup.sh` (it must be in `/usr/local/bin`) |
| Positions scaled wrong | camera not calibrated (`plate` height disagrees with the real height) |
| Position moves when the drone tilts | wrong `--cam-rot` |

---

## Findings

Notes from getting this working, for anyone repeating it.

**The ESP32-C3 Mini's antenna was the cause of most dropped packets.** It received
perfectly (its self-test Wi-Fi scan passed) but only got packets through to the car at
certain angles. This is a known problem with these small C3 boards; lowering the transmit
power (`WiFi.setTxPower(WIFI_POWER_8_5dBm)`) is the usual fix. The S3 DevKit's antenna
works in every direction.

**Serial replies lost chunks at 921600 baud.** The car's STATUS replies arrived with pieces
of the JSON missing. `PacedSerial.h` keeps the baud rate but sends 32-byte bursts with a
1 ms pause, which fixed it.

**2.4 GHz neighbours matter.** A Wi-Fi adapter, or a USB 3.0 hub or cable, right next to the
drone ESP can drown out ESP-NOW, and an unpowered hub can make the ESP brown out and reset.
Keep the ESP 20–30 cm away, or use Ethernet for ground tests.

**Use `/dev/serial/by-id/` paths.** `/dev/ttyACM0/1/2` are handed out in plug-in order and
change between boots. `ttyACM99` on the XU4 is a placeholder, not a device.

**Webcam settings reset whenever a program opens the camera.** Like the stereo cameras, the
drone webcam drops back to autofocus on opening, so both drone scripts re-apply
`cam-setup.sh` after the stream starts. USB power saving also reset it; the udev rule turns
that off.

**Arduino IDE pitfalls.** The IDE auto-saved its old in-memory copy over a sketch that had
been fixed on disk, and its automatic function prototypes break C++ templates. Open sketches
from the repo folder so any change shows up in git.

**ESP32-S3/C3 native USB disconnects on every reset.** A crashing program therefore looks
like an endless connect/disconnect sound. Holding BOOT, tapping RST and releasing BOOT stops
it so a new program can be uploaded.

**Accuracy.** In simulation the projection is within about 1 cm. In the field, without RTK GPS,
expect roughly 0.5–2 m, mostly from the drone's own GPS and heading error, so the UGV still
needs its own row-following camera to stay between rows.

---

## Next steps

- Calibrate the drone camera, then check accuracy indoors by moving the UGV known distances.
- Fix the C3 (lower transmit power) or keep the S3 on the drone; confirm the paced car firmware is on the board.
- GPS and compass on the flight controller, then a hover test outdoors.
- Feed the poses into the UGV's EKF on the Orange Pi (planned in [`../ugv_navigation`](../ugv_navigation/)), resolving the 180° heading with the IMU;
  STATUS polling gives about 5 Hz, so consider streaming every pose.
- Optical flow (e.g. MTF-01) on the UGV as an encoder substitute.
