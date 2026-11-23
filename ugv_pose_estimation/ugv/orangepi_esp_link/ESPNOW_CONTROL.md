# ESP-NOW pose reception with USB motor control

The merged sketch is `ugv_test/firmware/straight_test/straight_test.ino` plus `EspNowPose.h`. It identifies itself as **UGV_SERIAL_V4**. The ESP-to-Pi USB serial connection runs at **921600 baud**; the heading controller and monitor use this rate through the shared serial driver. It combines the supplied receiver's 24-byte protocol with existing steering/throttle commands. The original Downloads file is untouched. Upload the merged sketch instead of uploading the receiver separately: each upload replaces the ESP firmware.

Driving steering is **1400–1900 us**, centre 1700. Heading PID defaults match this range and reject settings outside it. Other existing controllers retain their narrower host command ranges. Neutral steering-only sessions retain 1300–2000 us with throttle enforced at neutral. Forward throttle stays 1550 and stop stays 1500.

## Upload

On the Orange Pi, disconnect motor power and close ESP controllers/serial monitors:

```bash
cd /home/orangepi/Desktop/vla
arduino-cli compile --fqbn esp8266:esp8266:nodemcuv2 ugv_test/firmware/straight_test
arduino-cli upload --fqbn esp8266:esp8266:nodemcuv2 --port /dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0 ugv_test/firmware/straight_test
```

Verify the port is your ESP. Firmware compiled successfully during implementation but has not been uploaded. Re-upload after the baud-rate change: older installed firmware uses 115200 and cannot communicate with the updated 921600 host driver. Physical reception, radio-load timing and movement remain unverified.

The receiver uses channel **1**, matching the attached sketch. The drone transmitter must use the same channel and packet format. If using addressed unicast rather than broadcast, its peer must be this ESP's station MAC; the radio status reports that MAC. ESP-NOW uses station mode without joining an access point. The Pi's remote-desktop network remains separate; no ESP Wi-Fi network or phone gate is required.

## View while moving

In one remote-desktop terminal, run the existing IMU driver as described in `HEADING_HOLD.md`. In another, source ROS and run the controller. Begin commissioning with all driven wheels securely supported off the floor:

```bash
cd /home/orangepi/Desktop/vla
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
python3 heading_hold.py --drive --wheels-up --seconds 2
```

Keep stationary for a second, then `a` starts the run. Space/q/Esc/Ctrl+C stops. This sends forward throttle. Floor mode still requires the recorded commissioning checks; never use `--wheels-up` with wheels on the ground. Maximum driving session remains ten seconds.

In a separate remote-desktop terminal:

```bash
cd /home/orangepi/Desktop/vla
python3 espnow_monitor.py
```

This terminal reads `results/espnow-latest.json` at 5 Hz. It never opens USB and can remain running during control. Keep keyboard focus on the controller terminal to use its stop keys. Ctrl+C in the viewer closes only the viewer.

Each displayed JSON record includes radio ready/channel/MAC, received/bad/dropped counters, active driving state and pose: sequence, source age plus receiver waiting time, x, y, yaw in radians, sigma and flags. Original flags: bit0 world frame valid, bit1 yaw valid, bit2 ENU. Flags are displayed as supplied, not assumed valid. `pose:null` means no accepted packet since ESP boot. `stale:true` means the displayed pose or host snapshot is more than one second old, or no pose exists. The viewer adds host elapsed time to the reported age. Timestamps use the Pi wall clock for display; clock changes can affect this display estimate. The packet age originates at the transmitter and does not independently measure radio transit time.

The script polls status while preparing and about every 200 ms while actively driving. Normal timed completion stops polling; the viewer then marks the last snapshot stale. Shadow heading mode opens no ESP and therefore supplies no new radio telemetry.

## Receive while parked

Without the heading controller or another USB owner running:

```bash
python3 espnow_monitor.py --receive-only
```

This opens USB exclusively, verifies the firmware and disarmed state, and polls status without arming or sending forward commands. Stop it before starting a driving controller. Do not open Arduino Serial Monitor at the same time as a controller.

## Integration and checks

The radio callback validates length, AA55 header, XOR checksum, finite float fields and nonnegative sigma before adding packets to a bounded queue. Excess packets are dropped and counted. The main loop consumes at most one packet per pass. USB status replies include the latest decoded pose; reception never writes unsolicited serial bytes that could compete with command acknowledgements. The host matches request IDs and publishes snapshots atomically; display file errors do not block acknowledgement handling.

Radio packets cannot arm, steer or refresh the command watchdog. They are telemetry only and do not correct the PID target. No authenticated sender filtering, duplicate rejection or localization trust decision is added; sequence and validity flags are available for a later localization consumer. Missing/invalid pose does not prevent IMU heading control. A radio init failure appears as `ready:false`; USB motion control still works.

The existing session/sequence checks, firmware 250 ms command watchdog, ten-second cap, neutral on stop, heading/IMU checks and floor lock remain. Status queries do not refresh the motor watchdog. Radio service is bounded, but powered operation and stop timing under real radio traffic must still be checked with wheels raised. Neutral can coast; retain access to motor power.

Validation: 28 focused Python tests passed, including driving bounds/anti-windup, firmware compatibility, matching replies, telemetry publication and display failure isolation. ESP8266 firmware compiled successfully. No firmware upload, live ESP-NOW reception or motor movement was performed during this change.
