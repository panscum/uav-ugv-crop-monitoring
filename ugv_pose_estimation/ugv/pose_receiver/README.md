# UGV ESP-NOW pose receiver and Python monitor

Packaged 23 November 2026. This bundle contains the current source files used to receive drone pose packets on the car's ESP8266, forward them over USB, display them on the Orange Pi, and save dated logs. It does not need the VLA model, camera, ROS or IMU for parked reception.

## Data flow

```text
Drone ESP-NOW transmitter (not included)
  -> ESP8266, Wi-Fi channel 1, 24-byte pose packet
  -> validated packet queue and latest-pose cache
  -> STATUS request/reply over USB serial at 921600 baud
  -> Python serial driver
  -> results/espnow-latest.json
  -> readable monitor display and dated session log
```

ESP-NOW radio packets do not have a serial baud setting. The 921600 setting in this package applies to the ESP8266-to-Pi USB serial connection. The transmitter must match the radio channel and packet format below.

## Important files

| File | Purpose |
|---|---|
| `ugv_test/firmware/straight_test/straight_test.ino` | Main **UGV_SERIAL_V8** ESP8266 sketch. Initializes radio and servos; handles USB STATUS, ARM, CMD, STOP and STEER_ARM commands. Boots neutral/disarmed. |
| `ugv_test/firmware/straight_test/EspNowPose.h` | Receives and validates pose packets, queues them, decodes the latest pose and adds telemetry to STATUS replies. Channel is configured here. |
| `ugv_test/firmware/straight_test/PacedSerial.h` | Sends serial output in 32-byte bursts with 1 ms pauses, retaining 921600 baud. Services motor deadlines during pauses. Added after missing chunks were observed in JSON replies. |
| `ugv_test/firmware/straight_test/Deadlines.h` | Shared motor duration/watchdog and throttle validation logic. |
| `espnow_monitor.py` | Readable display, optional JSON output, parked receive mode, and session logging. |
| `ugv_test/serial_link.py` | Exclusive USB owner, device/firmware validation, matching request IDs, actuator sessions, telemetry publication and connection diagnostics. |
| `ugv_test/espnow_telemetry.py` | Atomic latest-snapshot publication and USB device metadata lookup. |
| `ugv_test/__init__.py` | Python package marker. Keep this and the folder structure intact. |
| `steering_pwm.py` | Existing steering utility, included because the monitor imports its default ESP port. Importing it does not actuate steering. It is not required to run as a separate program. |
| `requirements.txt` | Python dependency for USB serial. |
| `ugv_test/test_*.py` | Focused host-side regression tests. No hardware actuation. |
| `MANIFEST.sha256` | Checksums of the packaged files, excluding the manifest itself. |

Do not upload an individual header. Keep the sketch and all three headers together in the `straight_test` folder. Drone transmitter code and the heading-driving application are outside this pose-reception bundle.

## 1. Python setup

Use Python 3.10 or later on the Orange Pi/Linux. All monitor features except USB access use the standard library. Timezone data must include `Asia/Karachi` (normally supplied by Ubuntu's tzdata package).

From the extracted bundle folder:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python espnow_monitor.py --help
```

The examples below use the virtual environment. With pyserial already installed in your system Python, `python3` can be used instead.

The default ESP port is:

```text
/dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0
```

Check available devices with `ls -l /dev/serial/by-id/`. Override the port when necessary. The serial user needs permission to access the device, typically through the Linux `dialout` group.

## 2. Compile and upload the ESP firmware

Requires Arduino CLI with the ESP8266 board core and NodeMCU ESP-12E board support. The source was compiled against ESP8266 core 3.1.2. Retain the existing ESC D1/GPIO5 and steering D2/GPIO4 wiring; this sketch initializes both outputs even in a pose-only setup.

Disconnect motor power, leave the ESP connected by USB, and close other ESP programs before uploading. Uploading replaces the installed sketch.

Run from the bundle root:

```bash
arduino-cli compile --fqbn esp8266:esp8266:nodemcuv2 ugv_test/firmware/straight_test
arduino-cli upload --fqbn esp8266:esp8266:nodemcuv2 --port /dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0 ugv_test/firmware/straight_test
```

Alternatively, open `straight_test.ino` in Arduino IDE, select NodeMCU 1.0 (ESP-12E Module), choose the ESP port, and upload. All headers must remain beside the sketch. A successful compile alone does not update the board.

The last recorded receiver station MAC is `60:01:94:70:53:ED`. Verify the live display on your actual board. The drone must broadcast or target the correct receiver MAC on channel **1**. The Pi can stay on its usual remote-desktop network; the ESP does not join an access point.

## 3. Receive and display while parked

```bash
.venv/bin/python espnow_monitor.py --receive-only
```

Or specify the port explicitly:

```bash
.venv/bin/python espnow_monitor.py --receive-only --serial-port /dev/ttyUSB0 --baud 921600
```

This mode opens USB exclusively, verifies V4 and the disarmed state, and polls STATUS approximately five times per second. It does not ARM or send forward commands. Opening USB can reset some ESP boards. Ctrl+C exits, requests STOP on close, and finalizes the session log.

The display refreshes in place in an interactive terminal. Redirected output consists of successive readable blocks. Use `--json` for machine-readable sample lines:

```bash
.venv/bin/python espnow_monitor.py --receive-only --json
```

Console startup/error/final-log messages are still plain text; the saved JSONL session file is the structured record.

## 4. View alongside the existing driving controller

While your updated `heading_hold.py --drive ...` runs from the original project, open a second remote-desktop terminal in that same project folder:

```bash
cd /home/orangepi/Desktop/vla
python3 espnow_monitor.py
```

Default viewer mode reads `results/espnow-latest.json` and never opens USB. The heading controller owns USB and polls telemetry during preflight and motion. Do not use `--receive-only` or Arduino Serial Monitor alongside it. Keep keyboard focus on the driving terminal for its stop controls.

The snapshot path is relative to the installed Python module, not the shell's current directory. A viewer running from a separate extracted copy reads that copy's results folder, not the original controller's snapshot. Run the viewer from the same installation as the producer. After the controller exits, its snapshot stops updating and becomes stale.

The bundle is independently runnable for parked reception. It does not include a complete heading-control application or authorize bypassing the existing floor commissioning checks.

## Display and freshness

- **FRESH**: a pose exists and both host snapshot age and effective pose age are at most one second. This does not independently verify localization accuracy or sender flags.
- **STALE**: either age exceeds one second.
- **NO POSE**: no decoded pose in the snapshot.
- **Radio ready/channel/MAC**: initialization status and receiver identity.
- **Accepted / bad / dropped**: packets queued successfully, packets rejected, and valid packets discarded because the queue was full. Counters restart when the ESP boots.
- **Sequence**: sender's unsigned 16-bit packet sequence; wraps at 65535. The receiver does not reject duplicates or reorder packets.
- **Position X/Y**: sender coordinates, passed through without unit conversion. Coordinate units and origin must be established in the drone/localizer code.
- **Heading**: yaw in degrees for readability and original radians alongside it.
- **Sigma**: sender uncertainty field; interpretation/units depend on the transmitter.
- **Flags**: bit 0 world/position frame valid, bit 1 yaw valid, bit 2 ENU frame. A clear ENU bit is displayed as unspecified; it does not establish an alternate frame.

Firmware reports sender-provided age plus time since radio reception, saturated at **65535 ms**. The viewer adds time since the Pi received that snapshot. A saturated value means at least approximately 65.5 seconds, not an exact age. Radio transit time is not independently measured. Display ages rely on the Pi wall clock; changing that clock can affect them.

## Session logs

Logs are written under the installation's `results/espnow-logs/`, or a selected folder:

```bash
.venv/bin/python espnow_monitor.py --receive-only --log-dir /home/orangepi/pose-logs
```

Example final filename:

```text
espnow-2026-11-23_14-30-00-123456_PKT.jsonl
```

Names use session start time in **Asia/Karachi**; all event timestamps include the timezone offset. The final end event records shutdown time.

Each log contains:

1. `start`: mode, timezone, and requested connection details for receive-only mode.
2. `sample`: every displayed sample, including repeated or stale snapshots, full pose/radio fields and device identity when available.
3. `end`: reason for exit, duration, number of displayed samples, and observed devices.

Device fields include requested and resolved serial path, baud, firmware, receiver MAC, and USB description, manufacturer, VID/PID and serial number when available. Missing USB serial numbers remain null. The receiver MAC identifies the car ESP; the sender MAC is not exported by this protocol. A failed connection records the requested device in `start` even when no devices were observed successfully in `end`.

Samples stream to `.jsonl.partial` during execution, so memory usage stays bounded. Ctrl+C, SIGTERM, terminal hangup and handled errors finalize the log and print its path. SIGKILL/power loss leaves the partial file without a completed summary. Log-write errors can prevent completion. Logs are snapshots at approximately 5 Hz, not a capture of every radio packet.

## Packet format

Exactly 24 bytes, little endian, float fields are 32-bit IEEE 754:

| Offset | Bytes | Field |
|---|---:|---|
| 0 | 2 | Header `AA 55` |
| 2 | 2 | Unsigned sequence |
| 4 | 2 | Unsigned age in milliseconds |
| 6 | 4 | Float X |
| 10 | 4 | Float Y |
| 14 | 4 | Float yaw in radians |
| 18 | 4 | Float sigma |
| 22 | 1 | Flags |
| 23 | 1 | XOR of bytes 2 through 22 inclusive |

Validation checks exact size, header, XOR, finite float values and nonnegative sigma. The callback uses an eight-slot ring buffer with seven usable queued entries; it never prints from the Wi-Fi callback. The main loop consumes at most one entry per pass. Latest pose is returned in STATUS JSON, not unsolicited POSE lines or binary serial packets. A standalone receiver sketch emitting `POSE,...` cannot substitute for the merged firmware because it does not answer STATUS.

## Troubleshooting

| Symptom | What to check |
|---|---|
| Host snapshot age keeps increasing | Viewer has no active producer or is running from a different installation. Use receive-only while parked, or run the viewer beside the controller in the same project. |
| `rx:0`, `bad:0` | No packets reached the receive callback. Check transmitter, channel 1, broadcast/peer MAC and radio connectivity. |
| `bad` rises | Compare the transmitter against the 24-byte format, checksum and float checks above. |
| `rx` rises but pose age stays saturated | Sender may be forwarding old pose data or calculating age incorrectly. Inspect transmitter timestamps. |
| Sequence and rx stop changing | Reception stopped; the displayed pose is the last accepted sample. |
| `radio.ready:false` | ESP-NOW initialization failed. Motor control does not depend on radio readiness. |
| Port busy | Stop other USB owners. Viewer mode alone does not compete for USB. |
| No STATUS reply | Check port, data cable, installed merged V4 firmware and matching serial baud. `--baud 115200` is only for explicit diagnosis of an older installation. No automatic baud fallback occurs. |
| Unreadable serial line | A malformed reply arrived. The paced-output firmware was added to mitigate observed missing chunks at 921600. Upload the version in this bundle; persistent corruption still requires hardware/serial investigation. |

## Motion limits retained in firmware

Firmware **UGV_SERIAL_V8** (current): driving steering is **1400–2000 us** (V5: 1900), centre **1700 us**. Neutral steering-only sessions permit **1300–2000 us** and enforce throttle **1500 us**. Forward throttle is **1550–1650 us** (V7: 1600; V6: 1560; V4: 1550 only). Driving has a maximum **five-minute** session (V4: ten seconds, too short for row following) and a 250 ms command watchdog. `serial_link.py` accepts V4 to V8 boards and uses the limits the board reports. A V7 board may report 1600 or 1650: one build was changed in the field on 29 Nov 2026 without a new name. STATUS does not refresh that watchdog. Session tokens, increasing command sequence numbers and STOP handling remain.

ESP-NOW data is telemetry only: it cannot arm, steer or refresh the watchdog, and is not used to change the PID heading reference. The receiver performs no authenticated sender filtering or localization trust assessment. Software STOP is not a physical power cutoff; neutral can coast.

## Validation and deployment status

Host tests and ESP8266 compilation passed during implementation. User-supplied output previously showed 40 accepted packets with zero bad/dropped and a stale pose. On 22 November, live probes confirmed V4 at 921600 but found missing chunks in STATUS JSON. Paced output was subsequently added and compiled. Those observations do not prove the current board has the latest paced firmware or establish reliable operation under motion/radio load. No upload or powered motor test is performed by creating this archive.

Run the included host tests without opening hardware:

```bash
.venv/bin/python -m unittest ugv_test.test_serial_link ugv_test.test_espnow_telemetry ugv_test.test_espnow_monitor
```
