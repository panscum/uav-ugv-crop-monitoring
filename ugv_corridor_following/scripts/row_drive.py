#!/usr/bin/env python3
"""Drive the car along a crop row: row follower steering -> ESP8266 throttle and steering.

Reads /corridor/state from corridor_follower.py and sends CMD packets to the car's
ESP8266 over USB 20 times a second: a fixed forward throttle (default 1560 us) and a
steering pulse centre 1700 +- 200 us from the follower's steering. Run it in its own
terminal (over SSH from the laptop): the keyboard is the controls.

  Keys:  g = go (only when the row is in view)    any other key = STOP    q / Ctrl+C = quit

  python3 scripts/row_drive.py                     # dry run: shows what it would send
  python3 scripts/row_drive.py --check-steering --drive   # wheels off the ground: left/right check
  python3 scripts/row_drive.py --drive             # really drive

Failsafes, each one stops the car (throttle 1500 = neutral, steering centre) and waits
for g again:
  - the ESP's own 250 ms watchdog: if commands stop arriving (this program crashes or
    freezes, USB unplugged, SSH connection lost), the ESP goes neutral by itself
  - row lost (no valid estimate for --lost s), follower/camera silent (--stale s),
    steering at full lock (--saturation s), run time limit (--max-run s)
  - any key, q, Ctrl+C, closing the terminal, losing the SSH connection
  - from another terminal: ros2 topic pub --once /row_drive/stop std_msgs/msg/Empty
Software STOP is neutral, not a brake: the car coasts to a halt.
"""
import argparse
import os
import select
import signal
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty, Float32MultiArray, String

from row_drive_logic import CENTRE_US, STEER_MAX_US, STEER_MIN_US, STOP_US, Config, RowDrive

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ugv_pose_estimation', 'ugv', 'pose_receiver'))
ESP_PORT = '/dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0'


class Bridge(Node):
    """ROS side: receives the follower's state and the remote stop; publishes a status line."""

    def __init__(self, drive):
        super().__init__('row_drive')
        self.drive = drive
        self.lock = threading.Lock()
        self.create_subscription(Float32MultiArray, '/corridor/state', self.on_state, 10)
        self.create_subscription(Empty, '/row_drive/stop', self.on_stop, 10)
        self.status_pub = self.create_publisher(String, '/row_drive/status', 10)

    def on_state(self, msg):
        d = list(msg.data) + [float('nan')] * 7
        with self.lock:      # valid, offset, heading_deg, left, right, width, angular
            self.drive.on_state(time.monotonic(), d[0] > 0.5, d[6], d[1], d[2])

    def on_stop(self, _msg):
        with self.lock:
            self.drive.stop('stop requested on /row_drive/stop')

    def publish_status(self, text):
        self.status_pub.publish(String(data=text))


class Keyboard:
    """Single key presses from the terminal, without Enter."""

    def __enter__(self):
        self.fd = sys.stdin.fileno()
        self.old = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def key(self, timeout):
        r, _, _ = select.select([sys.stdin], [], [], timeout)
        return sys.stdin.read(1) if r else None

    def __exit__(self, *exc):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)


def check_steering(link, cfg):
    """Steering-only session (the firmware locks throttle at 1500): centre, LEFT, centre, RIGHT."""
    left = CENTRE_US + cfg.steer_direction * cfg.steer_range_us
    right = CENTRE_US - cfg.steer_direction * cfg.steer_range_us
    steps = [(CENTRE_US, 1.5, 'centre'), (left, 2.5, 'LEFT'), (CENTRE_US, 1.5, 'centre'),
             (right, 2.5, 'RIGHT'), (CENTRE_US, 1.0, 'centre')]
    link.arm_steering()
    try:
        for pulse, seconds, name in steps:
            print(f'  {pulse} us: the front wheels should now point {name}', flush=True)
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                link.send_steering(pulse)
                time.sleep(0.05)
    finally:
        link.stop()
    print('If LEFT and RIGHT were swapped, run with --steer-direction -1 (and use it every time).')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--drive', action='store_true', help='open the ESP and really send commands (default: dry run)')
    ap.add_argument('--check-steering', action='store_true', help='turn the wheels left and right, throttle locked at 1500')
    ap.add_argument('--port', default=ESP_PORT, help='the ESP8266 serial port')
    ap.add_argument('--throttle', type=int, default=1560, help='forward throttle in us while driving (1550-1560)')
    ap.add_argument('--steer-range', type=int, default=200, help='full steering = centre +- this many us (max 200)')
    ap.add_argument('--steer-direction', type=int, choices=(1, -1), default=1,
                    help='+1 if a larger pulse turns left, -1 if right (check with --check-steering)')
    ap.add_argument('--max-angular', type=float, default=1.0, help="the follower's max_angular (rad/s)")
    ap.add_argument('--max-run', type=float, default=60.0, help='stop after this many seconds of driving')
    ap.add_argument('--lost', type=float, default=1.0, help='stop if the row is not seen for this many seconds')
    ap.add_argument('--stale', type=float, default=1.0, help='stop if the follower is silent for this many seconds')
    ap.add_argument('--saturation', type=float, default=3.0, help='stop if steering stays at full lock this long')
    ap.add_argument('--rate', type=float, default=20.0, help='commands per second (the ESP watchdog is 250 ms)')
    a = ap.parse_args()
    if not (a.throttle == STOP_US or 1550 <= a.throttle <= 1560):
        raise SystemExit('--throttle must be 1550-1560 (the firmware refuses anything else)')
    if not 0 < a.steer_range <= 200:
        raise SystemExit('--steer-range must be 1-200 us (firmware limit while driving: 1400-1900)')
    if a.rate < 8:
        raise SystemExit('--rate below 8 Hz would trip the ESP 250 ms watchdog')
    cfg = Config(throttle_us=a.throttle, steer_range_us=a.steer_range, steer_direction=a.steer_direction,
                 max_angular=a.max_angular, max_run_s=a.max_run, stale_s=a.stale, lost_s=a.lost,
                 saturation_s=a.saturation)

    # closing the terminal or losing SSH (SIGHUP), and kill (SIGTERM), end cleanly with a STOP
    def _exit(signum, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGHUP, _exit)
    signal.signal(signal.SIGTERM, _exit)

    link = None
    if a.drive:
        from ugv_test.serial_link import SerialLink
        print(f'Opening the ESP on {a.port} ...', flush=True)
        link = SerialLink(a.port)                # checks firmware and limits; refuses if already active
        if a.throttle > link.forward_cap_us:
            link.close()
            raise SystemExit(f'The ESP allows forward throttle up to {link.forward_cap_us} us; '
                             f'upload firmware UGV_SERIAL_V5 for {a.throttle} (see FIELD_GUIDE.md)')
        print(f'ESP ready: forward throttle up to {link.forward_cap_us} us, sessions up to {link.max_run_s:g} s')
    if a.check_steering:
        if not link:
            raise SystemExit('--check-steering needs --drive (it moves the steering servo)')
        try:
            check_steering(link, cfg)
        finally:
            link.close()
        return
    if not sys.stdin.isatty():
        raise SystemExit('Run this in a terminal: the keyboard is the stop control.')

    rclpy.init()
    drive = RowDrive(cfg)
    node = Bridge(drive)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    period = 1.0 / a.rate
    session = False                              # an ARMed session is open on the ESP
    last_print, last_reason = 0.0, None
    mode = 'DRIVE' if link else 'DRY RUN (nothing is sent; use --drive)'
    print(f'{mode}. Throttle {a.throttle} us, steering {CENTRE_US} +- {a.steer_range} us '
          f'(direction {a.steer_direction:+d}).\nKeys: g = go, any other key = STOP, q = quit.\n', flush=True)
    try:
        with Keyboard() as kb:
            next_t = time.monotonic()
            while True:
                k = kb.key(max(0.0, next_t - time.monotonic()))
                now = time.monotonic()
                with node.lock:
                    if k in ('q', 'Q', '\x03'):
                        drive.stop('quit')
                        break
                    if k in ('g', 'G'):
                        ok, msg = drive.go(now)
                        print(f'\n>>> {"GO" if ok else "not starting"}: {msg}', flush=True)
                    elif k is not None:
                        drive.stop('stopped by key press')
                    if k is not None and now < next_t:
                        continue                 # keep the command timing
                    cmd = drive.tick(now)
                    state, reason, steer, est = drive.state, drive.reason, drive.steer, drive.estimate
                next_t = now + period
                try:
                    if cmd and link:
                        if not session:
                            # The full driving steering range must be requested explicitly:
                            # SerialLink.arm() otherwise limits steering to 1670-1730 us and
                            # send() would refuse any real correction.
                            link.arm(min(cfg.max_run_s + 2, link.max_run_s),
                                     config={'drive_steering_min_us': STEER_MIN_US,
                                             'drive_steering_max_us': STEER_MAX_US})
                            session = True
                        link.send(*cmd)
                    elif session:
                        link.stop()              # neutral throttle, centre steering
                        session = False
                except Exception as e:           # ESP rejected, timed out or unplugged
                    with node.lock:
                        drive.stop(f'ESP link error: {e}')
                    session = False
                    if link:
                        link.stop()
                if reason != last_reason and state != 'DRIVING':
                    print(f'\n### STOPPED: {reason}' if state == 'STOPPED' else f'\n{reason}', flush=True)
                    last_reason = reason
                if now - last_print > 0.5:
                    last_print = now
                    if state == 'DRIVING':
                        off, hdg = est if est else (float('nan'), float('nan'))
                        text = (f'DRIVING {now - drive.started_t:5.1f} s | throttle {cmd[0] if cmd else STOP_US} | '
                                f'steer {steer:+.2f} -> {drive.steer_us()} us | row offset {off:+.2f} m, '
                                f'heading {hdg:+.1f} deg')
                        last_reason = None
                    else:
                        seen = drive.last_valid_t is not None and now - drive.last_valid_t < cfg.lost_s
                        text = f'{state}: {reason} | row {"IN VIEW" if seen else "not in view"}'
                    print('\r' + text[:118].ljust(118), end='', flush=True)
                    node.publish_status(text)
    except KeyboardInterrupt:
        pass
    finally:
        if link:
            link.close()                         # sends STOP twice, then closes the port
        print('\nStopped and disconnected.', flush=True)
        executor.shutdown()
        spinner.join(timeout=2)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
