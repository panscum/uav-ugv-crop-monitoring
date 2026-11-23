# Message formats

Four outputs exist along the chain. All positions are metres, all are in the **takeoff frame** unless
stated: origin = where the drone was armed (or, with `--no-fc`, the floor point below the camera).

| Output | Produced by | Goes to |
|---|---|---|
| A. Terminal dashboard | `ugv_localizer.py` (default) | the XU4 terminal |
| B. JSON line | `ugv_localizer.py --json` / `--udp` | terminal, file, or a computer over UDP |
| C. 24-byte binary packet | `ugv_localizer.py --serial` → ESP32-S3 → ESP-NOW | the UGV's ESP |
| D. `POSE` text line | `ugv_espnow_rx_8266.ino` / `ugv_espnow_rx.ino` | the Orange Pi (USB serial, 921600) |
| E. `STATUS` reply (`radio` + `pose`) | group firmware `straight_test` (UGV_SERIAL_V4) | the Orange Pi, on request |

## Frames and conventions

- **NED (default):** x = north, y = east, z = down. Yaw 0 = north, clockwise positive.
- **ENU (`--enu`):** x = east, y = north, z = up. Yaw 0 = east, counter-clockwise positive.
- **Body FRD (`rel_frd`):** origin = the flight controller; x = forward (nose), y = right, z = down.
- **UGV yaw is 180° ambiguous:** the plate looks the same front and back. Value in [-90°, 90°).
  The UGV should pick whichever of yaw / yaw+180° is closer to its own IMU heading.
- **Age:** milliseconds since the camera captured the frame. Receiver computes
  `capture_time = arrival_time - age`. Each hop (XU4 script, S3, ESP8266) adds its own delay to it.

---

## A. Terminal dashboard

Redrawn in place 5×/s (`--display-rate`). Sections:

```
UGV LOCALIZER   21:28:25   frame 512   19.6 fps   delay 62 ms
UGV          FOUND   (detection score 0.92)
  WORLD FRAME  (origin = drone takeoff point)
    Position  7.01 m north  1.50 m east  +/- 1.06 m
    Distance  7.17 m   bearing 12.1 deg
    Heading   29.9 deg  (could be +180)
  RELATIVE TO DRONE  (origin = flight controller)
    Body      1.27 m fwd  -1.39 m right  10.14 m down
    Ground    2.01 m north  -1.50 m east
DRONE        position from takeoff; roll / pitch / yaw
HEIGHT       height used + source; all height estimates
OUTPUT / FRAME / WARNINGS
```

When the UGV is not visible it shows the reason and where/when it was last seen.
Without GPS: "WORLD FRAME unavailable"; positions are then relative to the point below the drone.

## B. JSON line (one per camera frame)

```json
{
  "seq": 512, "t": 1794754906.978, "fps": 19.6,
  "frame": "takeoff_ned", "found": true, "world": true,
  "ugv": {"x": 7.012, "y": 1.498, "z": 0.0, "yaw": 29.9,
          "q": [0.9661, 0.0, 0.0, 0.2581], "sigma": 1.06},
  "rel_frd": {"x": 1.274, "y": -1.393, "z": 10.136},
  "h": 10.0, "h_src": "local", "h_all": {"local": 10.0, "plate": 10.02},
  "drone": {"n": 5.0, "e": 3.0, "d": -10.0, "roll": 6.0, "pitch": -4.0, "yaw": 40.0},
  "px": [249, 171], "score": 0.919, "age": 0.062
}
```

| Field | Meaning |
|---|---|
| `seq` | frame counter |
| `t` | wall-clock time (s) when the message was built |
| `frame` | `takeoff_ned` or `takeoff_enu` |
| `found` | UGV located this frame |
| `world` | `true` = takeoff-frame position valid (GPS / fixed stand); `false` = relative to point below drone |
| `ugv.x, ugv.y, ugv.z` | UGV position (m); z = ground level |
| `ugv.yaw` | plate long-axis heading (deg, 180° ambiguous) |
| `ugv.q` | yaw as quaternion [w, x, y, z] |
| `ugv.sigma` | 1-sigma horizontal uncertainty (m) |
| `rel_frd` | UGV relative to the drone, body FRD (m) |
| `h`, `h_src` | camera height above ground used, and its source (`rangefinder` / `local` / `plate` / `fixed`) |
| `h_all` | every available height estimate (for cross-checking) |
| `drone` | drone position from takeoff (NED, m) and attitude (deg) |
| `px` | plate centre in the image (pixels) |
| `score` | detection score (can exceed 1.0 when tracking) |
| `age` | seconds from frame capture to this message |
| `error` | present when not found: `no attitude from FC`, `no height source`, `ray misses the ground` |

## C. Binary packet (XU4 → ESP32-S3 → ESP-NOW → UGV ESP)

24 bytes, little-endian. Sent **only on frames where the UGV was found**.

| Offset | Size | Type | Field |
|---|---|---|---|
| 0 | 2 | bytes | magic `0xAA 0x55` |
| 2 | 2 | uint16 | seq |
| 4 | 2 | uint16 | age_ms (updated by each hop) |
| 6 | 4 | float32 | x (m) |
| 10 | 4 | float32 | y (m) |
| 14 | 4 | float32 | yaw (rad, 180° ambiguous) |
| 18 | 4 | float32 | sigma (m) |
| 22 | 1 | uint8 | flags: bit0 world frame valid, bit1 yaw valid, bit2 ENU |
| 23 | 1 | uint8 | checksum: XOR of bytes 2–22 |

Python: `struct.pack("<HHffffB", seq, age_ms, x, y, yaw, sigma, flags)`, prefixed by `b"\xAA\x55"`,
followed by the XOR byte. Serial: 921600 baud (ignored on native USB).
ESP-NOW: broadcast (`FF:FF:FF:FF:FF:FF`) on Wi-Fi channel 1, no encryption.

### Sent-packet log (`sent_packets.csv`, one row per packet written to the ESP32)

```
wall_time,mono_time,seq,age_ms,x,y,yaw_rad,sigma,flags,world_valid,enu,written,packet_hex
1795006300.945,84.597,1,138,0.3002,-0.2015,0.35189,0.2443,3,1,0,1,aa5501008a00...
```

`written` = 1 if the serial write succeeded. `seq` matches the `seq` the UGV receives, so a row can
be matched to the UGV's log to check delivery and end-to-end delay.

## D. `POSE` line (UGV ESP → Orange Pi)

USB serial, **921600 baud**, one line per received packet:

```
POSE,<seq>,<age_ms>,<x>,<y>,<yaw_rad>,<sigma>,<flags>            (ESP8266)
POSE,<seq>,<age_ms>,<x>,<y>,<yaw_rad>,<sigma>,<flags>,<rssi>     (ESP32 version)
```

Example: `POSE,152,87,7.012,1.498,0.5236,1.060,3`
→ seq 152, measured 87 ms ago, x 7.012 m, y 1.498 m, yaw 0.5236 rad (30°), ±1.06 m, flags 3
(world valid + yaw valid, NED).

Status lines start with `#` (ignore when parsing):

```
# ugv_espnow_rx_8266 ready  MAC xx:xx:xx:xx:xx:xx  channel 1
# rx 152  bad 0  dropped 0  last packet 12 ms ago
```

Set `OUTPUT_BINARY 1` in the receiver sketch to get format C on the serial line instead.

Minimal Orange Pi reader:

```python
import serial, time
s = serial.Serial("/dev/ttyUSB0", 921600, timeout=1)
while True:
    line = s.readline().decode(errors="ignore").strip()
    if not line.startswith("POSE,"):
        continue
    t_rx = time.monotonic()
    _, seq, age, x, y, yaw, sigma, flags = line.split(",")[:8]
    t_capture = t_rx - int(age) / 1000.0          # feed (x, y, yaw, sigma) to the EKF at t_capture
    world_ok = int(flags) & 1
```

## E. Group firmware `STATUS` reply (UGV_SERIAL_V4, `ugv/orangepi_esp_link/`)

The Orange Pi sends `STATUS <id>`; the ESP8266 replies with one JSON line that includes the radio
state and the newest pose (pose is `null` until a packet arrives):

```json
{"id":12,"ok":true,"firmware":"UGV_SERIAL_V4", "...motor fields...": "...",
 "radio":{"ready":true,"channel":1,"rx":152,"bad":0,"dropped":0,"duplicates":0,"seq_gaps":3,
          "superseded":0,"foreign":0,"rate_hz":19.6,"last_rx_ms":40,
          "sender":"7C:4F:AD:2A:9F:04","mac":"60:01:94:70:53:ED"},
 "pose":{"seq":152,"age_ms":87,"x":7.012,"y":1.498,"yaw_rad":0.5236,"sigma":1.06,"flags":3}}
```

| Field | Meaning |
|---|---|
| `rx` / `bad` / `dropped` | packets accepted / rejected (format, checksum, invalid numbers) / queue full |
| `duplicates` | repeated or late packets ignored |
| `seq_gaps` | frames never received; includes frames where the drone did not see the UGV |
| `superseded` | older queued packets skipped in favour of a newer one |
| `foreign` | packets from a sender other than `DRONE_MAC` (filter off by default) |
| `rate_hz` | packets per second currently arriving (0 if none for 2 s) |
| `last_rx_ms` / `sender` | ms since the last packet / its sender's MAC |
| `pose.age_ms` | age of the measurement now, including radio hop and waiting time on the ESP |

`espnow_monitor.py` writes these to `results/espnow-latest.json` and prints them with
`effective_pose_age_s` (age + time since the reply).
