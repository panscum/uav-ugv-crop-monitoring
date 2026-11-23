# UGV (ground robot) side

The UGV's ESP8266 receives the drone's ESP-NOW pose packets (channel 1, 24 bytes) and passes them
to the Orange Pi over USB at **921600 baud**. Two firmware options:

| Path | Runs on | What it is |
|---|---|---|
| `orangepi_esp_link/` | ESP8266 + Orange Pi | **Group firmware (UGV_SERIAL_V4)**: motor/steering control over USB *and* ESP-NOW pose reception. The pose is returned inside `STATUS` replies. Includes the Orange Pi side (`ugv_test/serial_link.py`, `espnow_monitor.py`, `steering_pwm.py`). See `orangepi_esp_link/ESPNOW_CONTROL.md` |
| `esp8266_receiver/ugv_espnow_rx_8266/` | ESP8266 | **Receive-only** firmware: prints one `POSE,...` line per packet. No motor control. Handy for testing the radio link with the Arduino Serial Monitor |
| `esp32_receiver/ugv_espnow_rx/` | ESP32 | Same receive-only firmware for an ESP32 (also reports signal strength) |

Only one firmware can be on the ESP8266 at a time: uploading one replaces the other.

## Group firmware notes

- `ugv_test/firmware/straight_test/EspNowPose.h` is the **optimised receive header**: it keeps the
  newest packet, rejects duplicates, fixes the age calculation, and adds `rate_hz`, `last_rx_ms`,
  `sender` and other diagnostics to the `radio` object. Motor control (`straight_test.ino`,
  `Deadlines.h`) and the Python files are unchanged.
- Settings at the top of `EspNowPose.h`:
  - `DRONE_MAC`: accept packets from the drone ESP only (all zeros = any sender).
  - `POSE_STREAM 1`: also print each new pose as its own `{"pose_stream":...}` line.
- `heading_hold.py` (referenced in `ESPNOW_CONTROL.md`) is not in this repo.

## Quick checks

```bash
# receive-only firmware: Arduino Serial Monitor at 921600, expect POSE lines
# group firmware, while parked (closes before any controller runs):
cd orangepi_esp_link && python3 espnow_monitor.py --receive-only
```

ESP8266 MAC: `60:01:94:70:53:ED`. See `../MESSAGE_FORMATS.md` for every field.
