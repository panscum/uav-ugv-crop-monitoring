# How to run: UGV detection → pose → ESP-NOW → UGV

The chain:

```
Webcam ──► XU4: ugv_localizer.py ──USB serial──► ESP32-S3 (drone_espnow_tx)
                 ▲                                      │ ESP-NOW broadcast, Wi-Fi ch 1
Flight controller (MAVLink, optional indoors)           ▼
                                   ESP8266 (ugv_espnow_rx_8266) ──USB serial──► Orange Pi
```

UGV plate (the robot's white top plate): **0.438 m × 0.204 m, top of the plate 0.184 m above the ground.**

---

## 1. One-time setup on the Odroid XU4

Run these from the `ugv_navigation/` folder of the repo (scripts are in `drone_xu4/`).

```bash
# Python packages (XU4 is 32-bit ARM: take lxml from apt so pip doesn't compile it)
sudo apt update
sudo apt install -y python3-lxml python3-serial python3-wheel python3-dev python3-opencv v4l-utils
pip3 install pymavlink        # if it fails: pip3 install --no-deps pymavlink

# Serial port permission (then log out and back in)
sudo usermod -aG dialout $USER

# Camera settings applied automatically whenever the camera appears (files in setup/)
sudo cp setup/cam-setup.sh /usr/local/bin/ && sudo chmod +x /usr/local/bin/cam-setup.sh
sudo cp setup/cam-setup@.service /etc/systemd/system/
sudo cp setup/99-webcam.rules /etc/udev/rules.d/
sudo systemctl daemon-reload && sudo udevadm control --reload-rules
# unplug/replug the camera, then check: focus_auto 0, exposure_auto 1
v4l2-ctl -d /dev/video0 -C focus_auto,exposure_auto,exposure_absolute
```

Keep these files together in one folder on the XU4:
`ugv_localizer.py`, `car_detector.py`, `calibrate_camera.py`, `camera_calib.json` (after calibrating).

Find the XU4's IP (for the browser video stream): `hostname -I`

## 2. Calibrate the camera (once, and again if the lens/resolution/zoom changes)

1. Print `docs/checkerboard_9x6_25mm_A4.pdf` at **100 % / actual size**, check the ruler reads 100 mm,
   tape it flat to cardboard, and measure one square.
2. Run, then move the board over the whole image (centre, corners, tilted, near/far; 1–2 m away):

```bash
python3 calibrate_camera.py --square 0.025 --stream 8080
# watch at http://<xu4-ip>:8080 ; writes camera_calib.json ; RMS < 0.5 px is good
```

## 3. Flash the ESPs (once; from the laptop, Arduino IDE)

| Board | Sketch | IDE settings |
|---|---|---|
| ESP32-S3 (drone) | `esp32/drone_espnow_tx/drone_espnow_tx.ino` | Board **ESP32S3 Dev Module**, **USB CDC On Boot: Enabled**, upload via the UART port |
| ESP8266 (UGV) | `esp32/ugv_espnow_rx_8266/ugv_espnow_rx_8266.ino` | Board **NodeMCU 1.0 (ESP-12E Module)** |
| ESP32 (UGV, alternative) | `esp32/ugv_espnow_rx_esp32/ugv_espnow_rx.ino` | your ESP32 board type |

Both ends use **Wi-Fi channel 1** and **921600 baud**. Status: the S3 is flashed and verified; the ESP8266 is receiving.

## 4. Find the S3's port on the XU4

```bash
ls /dev/ttyACM* /dev/ttyUSB*      # usually /dev/ttyACM0 (unplug/replug to confirm)
```

## 5. Run

### Indoor test — no flight controller (camera on a stand, pointing straight down)

Measure the camera lens → floor height (example 1.50 m):

```bash
python3 ugv_localizer.py --plate-length 0.438 --plate-width 0.204 --plate-height 0.184 \
    --no-fc --fixed-height 1.50 --serial /dev/ttyACM0 --stream 8080
```

Origin = the spot on the floor directly below the camera; x = direction the top of the image faces,
y = to its right (`--fixed-yaw <deg>` to rotate). Not calibrated yet? add `--hfov 70` (rough).

### Flight — flight controller connected over USB

Start the script on the ground **before arming** (the takeoff origin is set at arming):

```bash
python3 ugv_localizer.py --plate-length 0.438 --plate-width 0.204 --plate-height 0.184 \
    --serial /dev/ttyACM1 --stream 8080
```

(The FC is auto-detected, usually `/dev/ttyACM0`; pass `--fc /dev/ttyACMx` if needed, and make sure
`--serial` points at the S3, not the FC.)

### Bench test with the FC but no GPS (props off)

```bash
python3 ugv_localizer.py --plate-length 0.438 --plate-width 0.204 --plate-height 0.184 \
    --height-source fixed --fixed-height 1.0 --stream 8080
```

Tilt/rotate the drone over the car: the UGV position should barely change. If it moves the wrong
way, fix `--cam-rot` (0 = image top toward the nose; 90 / 180 / 270 otherwise).

## Logs and video (on by default)

Every run creates `~/recordings/YYYYmmdd_HHMMSS/` containing:

| File | Contents |
|---|---|
| `annotated_000.avi` … | what the drone saw, with detection, position, time, frame and `SENT <seq>` drawn (60 s segments) |
| `raw_000.avi` … | clean camera video, for re-running detection offline |
| `sent_packets.csv` | every packet written to the ESP32: time, seq, age, x, y, yaw, sigma, flags, written, hex |
| `detections.jsonl` | one JSON line per frame (same as `--json`) |
| `events.log` | start/stop, serial disconnects/reconnects, warnings |
| `run_info.json` | the exact command and settings |

Options: `--no-raw` (annotated video only, ~half the disk), `--no-record` (logs only),
`--no-log` (nothing saved), `--record-dir PATH`. Expect roughly 5–8 GB/hour with both videos;
recording stops by itself below 500 MB free. Stop with **Ctrl+C** so the last video closes cleanly.

If the ESP32's serial port drops (reset, loose cable), the script keeps running, retries once a
second and resumes sending automatically; the dashboard shows a SERIAL line.

## 6. Check every stage

| Where | Expect |
|---|---|
| XU4 terminal | Dashboard: **UGV FOUND**, world-frame x/y, distance, heading |
| Browser `http://<xu4-ip>:8080` | red box around the plate |
| ESP32-S3 | RGB LED flashes **green** per packet (blue = idle, red = send error) |
| ESP8266 Serial Monitor @ **921600** | `POSE,...` lines; `# rx` count rising |

Accuracy check: car under the camera → x, y ≈ 0; move it 0.5 m toward the image top → x +0.5.

## 7. Troubleshooting

| Symptom | Likely cause / fix |
|---|---|
| Dashboard NOT FOUND | lighting/detection; look at the stream; tune `car_detector.py` DEFAULTS |
| Found, S3 LED doesn't flash | wrong `--serial` port, or user not in `dialout` |
| S3 flashes, no `POSE` on ESP8266 | channel mismatch / power-cycle the ESP8266 |
| "No heartbeat" | FC not on ArduPilot, wrong port, or Mission Planner/MAVProxy holding the port; use `--no-fc` indoors |
| Camera settings revert | settings reapply on start (needs `/usr/local/bin/cam-setup.sh`) |
| Browser stream won't load | script not running with `--stream`; same network; `curl localhost:8080` on the XU4 |

## Useful options (ugv_localizer.py)

| Option | Meaning |
|---|---|
| `--json` | one JSON line per frame instead of the dashboard (`--quiet`: nothing) |
| `--udp host:port` | also send the JSON to a computer on the network |
| `--enu` | ROS convention (x east, y north, yaw from east CCW) instead of NED |
| `--cam-offset f,r,d` | camera position from the FC in metres |
| `--height-source` | `auto` (rangefinder → FC/GPS height → plate size), or force one |
| `--origin` | `arm` (default), `start`, or `ekf` |
| `--plate-pad-px` | plate-size bias correction (default 1.0 px) |
| `--display-rate` | dashboard refreshes per second (default 5) |
