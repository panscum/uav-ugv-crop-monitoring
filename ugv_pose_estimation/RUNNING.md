# How to run: UGV detection → pose → ESP-NOW → UGV

The chain:

```
UAV (uav/)                                                     UGV (ugv/)
Webcam ──► XU4: ugv_localizer.py ──USB──► ESP32-S3/C3          ESP8266 ──USB──► Orange Pi
                 ▲                        drone_espnow_tx  ═══► straight_test (V4)  espnow_monitor.py
Flight controller (MAVLink,                  ESP-NOW, ch 1      or ugv_espnow_rx_8266
optional indoors)
```

UGV plate (the robot's white top plate): **0.438 m × 0.204 m, top of the plate 0.184 m above the ground.**

---

## 1. One-time setup on the Odroid XU4

Run these from the `ugv_pose_estimation/` folder of the repo. The Python scripts are in
`uav/xu4/`; run them from there (`cd uav/xu4`).

```bash
# Python packages (XU4 is 32-bit ARM: take lxml from apt so pip doesn't compile it)
sudo apt update
sudo apt install -y python3-lxml python3-serial python3-wheel python3-dev python3-opencv v4l-utils
pip3 install pymavlink        # if it fails: pip3 install --no-deps pymavlink

# Serial port permission (then log out and back in)
sudo usermod -aG dialout $USER

# Camera settings applied automatically whenever the camera appears (files in uav/xu4_setup/)
sudo cp uav/xu4_setup/cam-setup.sh /usr/local/bin/ && sudo chmod +x /usr/local/bin/cam-setup.sh
sudo cp uav/xu4_setup/cam-setup@.service /etc/systemd/system/
sudo cp uav/xu4_setup/99-webcam.rules /etc/udev/rules.d/
sudo systemctl daemon-reload && sudo udevadm control --reload-rules
# unplug/replug the camera, then check: focus_auto 0, exposure_auto 1
v4l2-ctl -d /dev/video0 -C focus_auto,exposure_auto,exposure_absolute
```

The XU4 scripts live together in `uav/xu4/`; put `camera_calib.json` there after calibrating.
Get or update the code with `git clone` / `git pull` (see the repo README).

Find the XU4's IP (for the browser video stream): `hostname -I`

## 2. Calibrate the camera (once, and again if the lens/resolution/zoom changes)

1. Print `docs/checkerboard_9x6_25mm_A4.pdf` at **100 % / actual size**, check the ruler reads 100 mm,
   tape it flat to cardboard, and measure one square.
2. Run, then move the board over the whole image (centre, corners, tilted, near/far; 1–2 m away):

```bash
cd ugv_pose_estimation/uav/xu4
python3 calibrate_camera.py --square 0.025 --stream 8080
# watch at http://<xu4-ip>:8080 ; writes camera_calib.json ; RMS < 0.5 px is good
```

## 3. Flash the ESPs (once; from the laptop, Arduino IDE)

| Board | Sketch | IDE settings |
|---|---|---|
| ESP32-S3 or C3 (drone) | `uav/esp32_transmitter/drone_espnow_tx/drone_espnow_tx.ino` | Board **ESP32S3 Dev Module** or **ESP32C3 Dev Module**, **USB CDC On Boot: Enabled** |
| ESP8266 (UGV), with motor control | `ugv/orangepi_esp_link/ugv_test/firmware/straight_test/` (group firmware UGV_SERIAL_V4) | Board **NodeMCU 1.0 (ESP-12E Module)**; see `ugv/orangepi_esp_link/ESPNOW_CONTROL.md` |
| ESP8266 (UGV), receive-only | `ugv/esp8266_receiver/ugv_espnow_rx_8266/ugv_espnow_rx_8266.ino` | Board **NodeMCU 1.0 (ESP-12E Module)**; prints `POSE` lines |
| ESP32 (UGV, alternative) | `ugv/esp32_receiver/ugv_espnow_rx/ugv_espnow_rx.ino` | your ESP32 board type |

Both ends use **Wi-Fi channel 1** and **921600 baud**. Status: the S3 is flashed and verified; the ESP8266 is receiving.

## 4. Find the ports on the XU4

```bash
ls -l /dev/serial/by-id/
```

- Drone ESP32: `usb-Espressif_USB_JTAG_serial_debug_unit_<MAC>-if00`
  (S3 = `7C:4F:AD:2A:9F:04`, C3 = `90:DA:72:8A:5A:A8`)
- Flight controller: the entry containing `ArduPilot`

Always pass the **full path** (`/dev/serial/by-id/...`); the names don't change between reboots,
unlike `/dev/ttyACM0/1/2`.

## 5. Run (from `ugv_pose_estimation/uav/xu4`)

For flights, run inside `tmux` so the script survives a Wi-Fi/remote-desktop drop:
`tmux new -s ugv`, run the command, detach with Ctrl+B then D, reattach with `tmux attach -t ugv`.

### Indoor test — no flight controller (camera on a stand, pointing straight down)

Measure the camera lens → floor height (example 1.50 m):

```bash
python3 ugv_localizer.py --plate-length 0.438 --plate-width 0.204 --plate-height 0.184 \
    --no-fc --fixed-height 1.50 \
    --serial /dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_7C:4F:AD:2A:9F:04-if00 \
    --stream 8080
```

Origin = the spot on the floor directly below the camera; x = direction the top of the image faces,
y = to its right (`--fixed-yaw <deg>` to rotate). Not calibrated yet? add `--hfov 70` (rough).

### Flight — flight controller connected over USB

Start the script on the ground **before arming** (the takeoff origin is set at arming):

```bash
python3 ugv_localizer.py --plate-length 0.438 --plate-width 0.204 --plate-height 0.184 \
    --fc /dev/serial/by-id/<ArduPilot entry> \
    --serial /dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_7C:4F:AD:2A:9F:04-if00 \
    --stream 8080
```

Before each flight: GPS 3D fix, compass/accelerometer calibrated, dashboard shows
"WORLD FRAME (origin = drone takeoff point)" and SERIAL connected. `--no-raw` halves disk use.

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
