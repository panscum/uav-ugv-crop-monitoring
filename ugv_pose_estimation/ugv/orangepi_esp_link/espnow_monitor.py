#!/usr/bin/env python3
"""View ESP-NOW data without opening the controller's serial port."""
import argparse
import json
import time
from ugv_test.espnow_telemetry import LATEST
from ugv_test.serial_link import SerialLink
from steering_pwm import ESP_PORT


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--receive-only', action='store_true', help='Own USB and poll telemetry while disarmed; close before driving')
    p.add_argument('--serial-port', default=ESP_PORT)
    args = p.parse_args()
    link = None
    try:
        if args.receive_only:
            link = SerialLink(args.serial_port)
        while True:
            if link:
                status = link.status()
                if status.get('firmware') != 'UGV_SERIAL_V4':
                    raise RuntimeError('Upload UGV_SERIAL_V4 for ESP-NOW reception')
            try:
                row = json.loads(LATEST.read_text())
                host_age = max(0, time.time()-row['received_unix'])
                pose = row.get('pose')
                age = None if pose is None else pose['age_ms']/1000 + host_age
                stale = host_age > 1 or age is None or age > 1
                print(json.dumps(dict(stale=stale, host_age_s=round(host_age, 2), effective_pose_age_s=age, **row)), flush=True)
            except (OSError, ValueError, KeyError):
                print('Waiting for controller telemetry. Run heading_hold.py --drive or use --receive-only while parked.', flush=True)
            time.sleep(.2)
    except KeyboardInterrupt:
        return 0
    finally:
        if link:
            link.close()


if __name__ == '__main__':
    raise SystemExit(main())
