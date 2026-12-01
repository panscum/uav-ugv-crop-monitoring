#!/usr/bin/env python3
"""Display ESP-NOW telemetry and finalize a dated session log on exit."""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import signal
import sys
import time
from zoneinfo import ZoneInfo
from ugv_test.espnow_telemetry import LATEST, describe_device
from ugv_test.serial_link import SerialLink
from steering_pwm import ESP_PORT

TZ = ZoneInfo('Asia/Karachi')


class SessionLog:
    def __init__(self, directory, settings):
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        now = datetime.now(TZ)
        self.final = directory / (now.strftime('espnow-%Y-%m-%d_%H-%M-%S-%f_PKT')+'.jsonl')
        self.partial = self.final.with_suffix('.jsonl.partial')
        self.file = self.partial.open('x', buffering=1)
        self.started = time.monotonic()
        self.count = 0
        self.devices = {}
        self.write('start', timezone='Asia/Karachi', settings=settings)

    def write(self, event, **fields):
        self.file.write(json.dumps(dict(event=event, timestamp=datetime.now(TZ).isoformat(), **fields), allow_nan=False)+'\n')

    def sample(self, row):
        device = row.get('device') or dict(receiver_mac=(row.get('radio') or {}).get('mac'), connection_details='Unavailable in producer snapshot')
        self.devices[json.dumps(device, sort_keys=True)] = device
        self.count += 1
        self.write('sample', data=row)

    def finish(self, reason):
        self.write('end', reason=reason, duration_s=time.monotonic()-self.started,
                   sample_count=self.count, devices=list(self.devices.values()))
        self.file.close()
        self.partial.replace(self.final)
        print(f'Session log saved: {self.final}', flush=True)

ESPNOW_FIRMWARE = tuple(f'UGV_SERIAL_V{n}' for n in range(4, 9))   # all include pose reception


def format_display(row):
    radio = row.get('radio') or {}
    device = row.get('device') or {}
    pose = row.get('pose')
    def number(value, digits=3):
        return f'{value:.{digits}f}' if isinstance(value, (int, float)) and math.isfinite(value) else '--'
    state = 'NO POSE' if pose is None else ('STALE' if row.get('stale') else 'FRESH')
    active = {True: 'ACTIVE', False: 'DISARMED'}.get(row.get('active'), 'UNKNOWN')
    lines = [
        f"ESP-NOW Monitor   {datetime.now(TZ).strftime('%Y-%m-%d %H:%M:%S %Z')}",
        f"Data: {state:<9}  Controller: {active}   (Ctrl+C to exit)",
        '',
        f"Device: {device.get('serial_port') or 'Reported by controller; port unavailable'}",
        f"Baud: {device.get('baudrate', '--')}   Firmware: {device.get('firmware') or '--'}",
        f"Receiver MAC: {radio.get('mac') or device.get('receiver_mac') or '--'}",
        f"Radio: {'READY' if radio.get('ready') else 'NOT READY'}   Channel: {radio.get('channel', '--')}",
        f"Packets accepted: {radio.get('rx', 0)}   Bad: {radio.get('bad', 0)}   Dropped: {radio.get('dropped', 0)}",
        f"Host update age: {number(row.get('host_age_s'), 2)} s",
        '',
    ]
    if pose is None:
        lines.append('Waiting for the first valid pose packet.')
    else:
        flags = pose.get('flags', 0)
        yaw = pose.get('yaw_rad')
        degrees = math.degrees(yaw) if isinstance(yaw, (int, float)) else None
        age = number(row.get('effective_pose_age_s'), 2)
        if pose.get('age_ms') == 65535:
            age = '>=' + age + ' (age counter saturated)'
        lines.extend([
            f"Sequence: {pose.get('seq', '--')}   Pose age: {age} s",
            f"Position X: {number(pose.get('x'))}   Y: {number(pose.get('y'))}",
            f"Heading: {number(degrees, 2)} deg   ({number(yaw, 4)} rad)",
            f"Sigma: {number(pose.get('sigma'))}",
            f"Sender flags: position {'VALID' if flags & 1 else 'INVALID'} | yaw {'VALID' if flags & 2 else 'INVALID'} | frame {'ENU' if flags & 4 else 'unspecified'}",
        ])
        if row.get('stale'):
            lines.append('STALE: the displayed pose or host update is over 1 second old.')
    return '\n'.join(lines)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--json', action='store_true', help='Print raw JSON instead of the readable display')
    p.add_argument('--receive-only', action='store_true', help='Own USB and poll while disarmed; close before driving')
    p.add_argument('--serial-port', default=ESP_PORT)
    p.add_argument('--baud', type=int, choices=(115200, 921600), default=921600)
    p.add_argument('--log-dir', type=Path, default=Path(__file__).resolve().parent/'results/espnow-logs')
    args = p.parse_args()
    session = SessionLog(args.log_dir, dict(mode='receive-only' if args.receive_only else 'viewer', requested_device=describe_device(args.serial_port, args.baud) if args.receive_only else None))
    link = None
    reason = 'normal exit'
    old_handlers = {}
    def stop(signum, _frame):
        raise KeyboardInterrupt(f'signal {signum}')
    for sig in (signal.SIGTERM, signal.SIGHUP):
        old_handlers[sig] = signal.signal(sig, stop)
    try:
        if args.receive_only:
            link = SerialLink(args.serial_port, baudrate=args.baud)
        while True:
            if link:
                status = link.status()
                if status.get('firmware') not in ESPNOW_FIRMWARE:
                    raise RuntimeError('Upload UGV_SERIAL_V4 or newer firmware for ESP-NOW reception')
            try:
                row = json.loads(LATEST.read_text())
                host_age = max(0, time.time()-row['received_unix'])
                pose = row.get('pose')
                age = None if pose is None else pose['age_ms']/1000 + host_age
                display = dict(row, stale=host_age > 1 or age is None or age > 1,
                               host_age_s=round(host_age, 2), effective_pose_age_s=age)
            except (OSError, ValueError, KeyError, TypeError):
                print('Waiting for controller telemetry. Run heading_hold.py --drive or use --receive-only while parked.', flush=True)
            else:
                session.sample(display)
                if args.json:
                    print(json.dumps(display), flush=True)
                else:
                    prefix = '\033[H\033[J' if sys.stdout.isatty() else ''
                    print(prefix + format_display(display) + '\n', flush=True)
            time.sleep(.2)
    except KeyboardInterrupt as exc:
        reason = f'stopped: {exc or "Ctrl+C"}'
        return 0
    except Exception as exc:
        reason = f'{type(exc).__name__}: {exc}'
        print(reason, flush=True)
        return 1
    finally:
        try:
            if link:
                link.close()
        except Exception as exc:
            reason += f'; close failed: {exc}'
        finally:
            session.finish(reason)
            for sig, handler in old_handlers.items():
                signal.signal(sig, handler)


if __name__ == '__main__':
    raise SystemExit(main())
