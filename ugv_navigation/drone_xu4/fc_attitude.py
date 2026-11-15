#!/usr/bin/env python3
"""
fc_attitude.py - print the drone's orientation on the Odroid XU4.

Reads MAVLink from an ArduPilot flight controller (e.g. Matek H743-MINI)
connected over USB and prints:
  - roll / pitch / yaw from the FC's attitude estimate (ATTITUDE)
  - body rotation rates (gyro) in deg/s
  - optionally, raw gyro data integrated into a yaw angle (--gyro-yaw),
    to show how fast pure-gyro heading drifts compared with the FC's EKF

Usage:
  python3 fc_attitude.py                  # auto-detect port, 20 Hz
  python3 fc_attitude.py --port /dev/ttyACM0 --rate 50
  python3 fc_attitude.py --gyro-yaw       # also integrate raw gyro yaw

Install:  pip3 install pymavlink pyserial
Angles follow the NED convention: roll right = +, nose up = +,
yaw clockwise seen from above = + (0 deg = north when a compass is calibrated).
"""

import argparse
import glob
import math
import sys
import time

from pymavlink import mavutil


def find_port():
    """Return the first likely flight-controller serial port."""
    candidates = sorted(glob.glob("/dev/serial/by-id/*")) + sorted(glob.glob("/dev/ttyACM*"))
    if not candidates:
        sys.exit("No flight controller found (no /dev/ttyACM* or /dev/serial/by-id/*). "
                 "Check the USB cable and that the FC is running ArduPilot.")
    return candidates[0]


def request_message(master, msg_id, hz):
    """Ask the FC to stream one MAVLink message at the given rate."""
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
        0,                      # confirmation
        msg_id,                 # message to stream
        int(1e6 / hz),          # interval in microseconds
        0, 0, 0, 0, 0,
    )


def main():
    parser = argparse.ArgumentParser(description="Print drone attitude from an ArduPilot FC over MAVLink.")
    parser.add_argument("--port", help="serial port (default: auto-detect)")
    parser.add_argument("--baud", type=int, default=115200, help="baud rate (ignored over USB)")
    parser.add_argument("--rate", type=float, default=20.0, help="requested stream rate in Hz")
    parser.add_argument("--gyro-yaw", action="store_true",
                        help="also integrate raw gyro z into a yaw angle to show drift")
    args = parser.parse_args()

    port = args.port or find_port()
    print(f"Connecting to {port} ...")
    master = mavutil.mavlink_connection(port, baud=args.baud)

    hb = master.wait_heartbeat(timeout=10)
    if hb is None:
        sys.exit("No heartbeat in 10 s. Is the FC running ArduPilot (not Betaflight)? "
                 "Is another program (Mission Planner, MAVProxy) using the port?")
    if hb.autopilot != mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
        print("Warning: heartbeat is not from ArduPilot; output may differ.")
    print(f"Heartbeat from system {master.target_system}, component {master.target_component}")

    request_message(master, mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, args.rate)
    if args.gyro_yaw:
        request_message(master, mavutil.mavlink.MAVLINK_MSG_ID_RAW_IMU, args.rate)

    wanted = ["ATTITUDE", "RAW_IMU"] if args.gyro_yaw else ["ATTITUDE"]

    gyro_yaw_deg = None          # integrated raw-gyro yaw
    last_imu_us = None
    att_count, t_rate, hz = 0, time.monotonic(), 0.0
    last_att = None

    print("Tilt the drone (PROPS OFF). Ctrl+C to stop.\n")
    try:
        while True:
            msg = master.recv_match(type=wanted, blocking=True, timeout=2)
            if msg is None:
                print("\nNo data for 2 s - check the connection and stream rates.")
                continue

            if msg.get_type() == "RAW_IMU":
                # ArduPilot fills RAW_IMU gyro fields in milli-rad/s.
                if last_imu_us is not None and msg.time_usec > last_imu_us:
                    dt = (msg.time_usec - last_imu_us) * 1e-6
                    if gyro_yaw_deg is None:
                        gyro_yaw_deg = math.degrees(last_att.yaw) if last_att else 0.0
                    gyro_yaw_deg += math.degrees(msg.zgyro / 1000.0) * dt
                    gyro_yaw_deg = (gyro_yaw_deg + 180.0) % 360.0 - 180.0
                last_imu_us = msg.time_usec
                continue

            # ATTITUDE: angles in rad, rates in rad/s, time_boot_ms = FC clock
            last_att = msg
            att_count += 1
            now = time.monotonic()
            if now - t_rate >= 1.0:
                hz = att_count / (now - t_rate)
                att_count, t_rate = 0, now

            line = (f"t={msg.time_boot_ms / 1000:8.2f}s  "
                    f"roll={math.degrees(msg.roll):7.1f}  "
                    f"pitch={math.degrees(msg.pitch):7.1f}  "
                    f"yaw={math.degrees(msg.yaw):7.1f} deg  |  "
                    f"rates p={math.degrees(msg.rollspeed):6.1f} "
                    f"q={math.degrees(msg.pitchspeed):6.1f} "
                    f"r={math.degrees(msg.yawspeed):6.1f} deg/s  "
                    f"[{hz:4.1f} Hz]")
            if gyro_yaw_deg is not None:
                line += f"  gyro-only yaw={gyro_yaw_deg:7.1f}"
            print("\r" + line, end="", flush=True)
    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()
