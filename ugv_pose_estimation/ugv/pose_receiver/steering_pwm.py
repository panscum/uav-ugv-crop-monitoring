#!/usr/bin/env python3
"""Interactive steering PWM hold; dry-run unless --apply. Throttle stays neutral."""
import argparse
import math
import select
import signal
import sys
import time
from ugv_test.serial_link import SerialLink

ESP_PORT='/dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0'


def parse_pwm(text):
    try:
        value=int(text.strip())
    except ValueError:
        raise ValueError('Enter an integer PWM in microseconds, 1300..2000') from None
    if not 1300<=value<=2000:
        raise ValueError('Steering PWM must be 1300..2000 us')
    return value


def hold(link, initial, poll, seconds=None, clock=time.monotonic, wait=time.sleep):
    """poll returns None (no input), a line, or '' (EOF). No auto-rearming."""
    current=parse_pwm(str(initial))
    started=clock()
    try:
        link.arm_steering()
        while seconds is None or clock()-started<seconds:
            tick=clock()
            line=poll()
            if line=='':break
            if line is not None:
                if line.strip().lower() in ('q','quit','exit'):break
                try:
                    current=parse_pwm(line)
                    print(f'Holding {current} us; throttle 1500 us. New PWM or Ctrl+C:',flush=True)
                except ValueError as exc:
                    print(f'{exc}; keeping {current} us.',flush=True)
            link.send_steering(current)
            wait(max(0,.04-(clock()-tick)))
    finally:
        link.stop()


class DryRunLink:
    def arm_steering(self):print('DRY RUN: no serial port opened.')
    def send_steering(self,pwm):pass
    def stop(self):print('STOP: return steering to 1700 us and throttle to 1500 us.')
    def close(self):pass


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('pwm',nargs='?',type=int,default=1700,help='Initial PWM, default centre 1700')
    p.add_argument('--serial-port',default=ESP_PORT,help='ESP port, never the IMU')
    p.add_argument('--apply',action='store_true',help='Actually send commands to the ESP')
    p.add_argument('--seconds',type=float,default=None,help='Optional hold limit; otherwise until Ctrl+C/EOF/q')
    args=p.parse_args()
    try:parse_pwm(str(args.pwm))
    except ValueError as exc:p.error(str(exc))
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds<=0):p.error('seconds must be positive and finite')
    if args.apply and not sys.stdin.isatty():p.error('--apply requires an interactive terminal')
    print('Keep hands clear of linkage. Throttle remains 1500 us neutral.',flush=True)
    print(f'Starting at {args.pwm} us. Type a new PWM (1300..2000), then Enter. Ctrl+C/q stops and centres.',flush=True)
    def interrupt(signum,frame):raise KeyboardInterrupt
    for sig in (signal.SIGTERM,signal.SIGHUP):signal.signal(sig,interrupt)
    link=None
    try:
        link=SerialLink(args.serial_port) if args.apply else DryRunLink()
        def poll():
            return sys.stdin.readline() if select.select([sys.stdin],[],[],0)[0] else None
        hold(link,args.pwm,poll,args.seconds)
        if args.apply and link.status().get('active') is not False:
            raise RuntimeError('ESP did not confirm disarmed state')
    except KeyboardInterrupt:
        print('\nStopped; neutral/centre requested.')
        return 130
    except Exception as exc:
        print(f'Test failed: {exc}. No automatic rearm.')
        return 1
    finally:
        if link is not None:link.close()
    return 0


if __name__=='__main__':raise SystemExit(main())
