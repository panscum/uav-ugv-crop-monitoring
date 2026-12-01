#!/usr/bin/env python3
"""Drive the car along a crop row: row follower estimates -> ESP8266 throttle and steering.

Reads /corridor/state from corridor_follower.py (where the row is) and the RealSense gyro
(how the robot really turns) and sends CMD packets to the car's ESP8266 over USB 20 times a
second: a fixed forward throttle (default 1560 us) and a steering pulse. Run it in its own
terminal (over SSH from the laptop): the keyboard is the controls.

  Keys:  g = go (only when both sides of the row are in view)   any other key = STOP   q = quit

  python3 scripts/row_drive.py                     # dry run: shows what it would send
  python3 scripts/row_drive.py --check-steering --drive   # wheels off the ground: left/right check
  python3 scripts/row_drive.py --drive             # really drive

Each of these stops the car (throttle 1500 = neutral, steering centre) and waits for g again:
  - the ESP's own 250 ms watchdog: if commands stop arriving (this program crashes or
    freezes, USB unplugged, SSH connection lost), the ESP goes neutral by itself
  - no believable estimate (--lost), follower silent (--stale), only one side in view
    (--one-side), turned or off-centre too far, the gyro showing a turn against the steering,
    gyro silent, steering at full lock (--saturation), run time limit (--max-run)
  - any key, q, Ctrl+C, closing the terminal, losing the SSH connection
  - from another terminal: ros2 topic pub --once /row_drive/stop std_msgs/msg/Empty
Software STOP is neutral, not a brake: the car coasts to a halt. Every run is logged to
~/row_logs/. Gains can be changed live: ros2 param set /row_drive k_offset 0.5
"""
import argparse
import csv
import os
import select
import signal
import sys
import termios
import threading
import time
import tty

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
from std_msgs.msg import Empty, Float32MultiArray, String

from row_drive_logic import STEER_MAX_US, STEER_MIN_US, STOP_US, Config, RowDrive

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ugv_pose_estimation', 'ugv', 'pose_receiver'))
ESP_PORT = '/dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0'


# --profile: settings that go together. Anything given on the command line still wins.
PROFILES = {
    'corridor': {},
    # straw furrow about as wide as the robot: straight is ~1770 (measured 29 Nov 2026), firmer gains,
    # tight stops. Gains from simulation with 3 cm / 2 deg noisy estimates, lost frames and bumps.
    # throttle 1650: below that the car does not drive properly in the straw field (team, 1 Dec 2026)
    'field': dict(centre=1770, k_offset=1.0, k_heading=2.5, max_offset=0.25, max_heading=18.0, one_side=1.0, max_run=3.0,
                  throttle=1650),
}
PROFILE_CONFIG = {'corridor': {}, 'field': dict(jump_offset_m=0.15)}


class Bridge(Node):
    """ROS side: receives the follower's state and the remote stop; publishes a status line."""

    def __init__(self, drive):
        super().__init__('row_drive')
        self.drive = drive
        self.lock = threading.Lock()
        self.up = self.bias = None                # gravity direction and gyro bias, learned at rest
        self.rest = []
        for name in ('k_offset', 'k_heading'):
            self.declare_parameter(name, float(getattr(drive.cfg, name)))
        self.add_on_set_parameters_callback(self.on_params)
        self.create_subscription(Float32MultiArray, '/corridor/state', self.on_state, 10)
        self.create_subscription(Imu, '/camera/camera/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Empty, '/row_drive/stop', self.on_stop, 10)
        self.status_pub = self.create_publisher(String, '/row_drive/status', 10)

    def on_params(self, params):
        for p in params:
            if p.name in ('k_offset', 'k_heading'):
                if not 0.0 <= float(p.value) <= 3.0:
                    return SetParametersResult(successful=False, reason='use 0.0 to 3.0')
                setattr(self.drive.cfg, p.name, float(p.value))
        return SetParametersResult(successful=True)

    def on_imu(self, m):
        w = np.array([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])
        a = np.array([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
        now = time.monotonic()
        with self.lock:
            if self.drive.state != 'DRIVING':     # standing still: learn which way is up, and the bias
                self.rest.append(np.concatenate([w, a]))
                if len(self.rest) >= 200:         # 1 s
                    r, self.rest = np.array(self.rest), []
                    if r[:, :3].std(0).max() < 0.02 and r[:, 3:].std(0).max() < 0.3:
                        up = r[:, 3:].mean(0)
                        self.up, self.bias = up / np.linalg.norm(up), r[:, :3].mean(0)
            else:
                self.rest = []
            if self.up is not None:
                self.drive.on_gyro(now, float((w - self.bias) @ self.up))

    def on_state(self, msg):
        d = list(msg.data) + [float('nan')] * 7
        with self.lock:      # valid, offset, heading_deg, left, right, width, angular
            self.drive.on_state(time.monotonic(), d[0] > 0.5, d[1], d[2], d[3], d[4])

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
        """None, 'q' (quit or the terminal is gone), 'g' or 'stop'. Reads everything waiting:
        a STOP pressed together with other keys must never be left in a buffer."""
        r, _, _ = select.select([self.fd], [], [], timeout)
        if not r:
            return None
        try:
            data = os.read(self.fd, 256)
        except OSError:
            data = b''
        if not data or data.strip(b'gG') in (b'q', b'Q', b'\x03'):
            return 'q'
        return 'g' if not data.strip(b'gG') else 'stop'

    def __exit__(self, *exc):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)


def check_steering(link, cfg):
    """Steering-only session (the firmware locks throttle at 1500): centre, LEFT, centre, RIGHT."""
    def pulse(sign):
        return max(STEER_MIN_US, min(cfg.steer_max_us, cfg.centre_us + sign * cfg.steer_direction * cfg.steer_range_us))
    left, right = pulse(1), pulse(-1)
    steps = [(cfg.centre_us, 1.5, 'STRAIGHT'), (left, 3.0, 'LEFT'), (cfg.centre_us, 1.5, 'STRAIGHT'),
             (right, 3.0, 'RIGHT'), (cfg.centre_us, 1.5, 'STRAIGHT')]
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
    print('Left and right are as seen from behind the robot, looking forward.\n'
          f'If LEFT and RIGHT were swapped, do NOT drive: use --steer-direction {-cfg.steer_direction}, check again.\n'
          'If STRAIGHT was not straight, adjust --centre (a larger pulse turns this car right).')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--drive', action='store_true', help='open the ESP and really send commands (default: dry run)')
    ap.add_argument('--check-steering', action='store_true', help='turn the wheels left and right, throttle locked at 1500')
    ap.add_argument('--port', default=ESP_PORT, help='the ESP8266 serial port')
    ap.add_argument('--throttle', type=int, default=1560, help='forward throttle in us while driving (1550-1650; speed rises quickly)')
    c = Config()
    ap.add_argument('--centre', type=int, default=c.centre_us, help='steering pulse that drives straight')
    ap.add_argument('--steer-range', type=int, default=c.steer_range_us, help='full steering = centre +- this many us (cut off at the firmware limits)')
    ap.add_argument('--steer-direction', type=int, choices=(1, -1), default=c.steer_direction,
                    help='+1 if a larger pulse turns left, -1 if right (this car); see --check-steering')
    ap.add_argument('--k-offset', type=float, default=c.k_offset, help='steering per metre off-centre')
    ap.add_argument('--k-heading', type=float, default=c.k_heading, help='steering per radian turned')
    ap.add_argument('--max-run', type=float, default=c.max_run_s, help='stop after this many seconds of driving')
    ap.add_argument('--lost', type=float, default=c.lost_s, help='stop with no believable estimate for this long')
    ap.add_argument('--stale', type=float, default=c.stale_s, help='stop if the follower is silent for this long')
    ap.add_argument('--one-side', type=float, default=c.one_side_s, help='stop if only one side is seen for this long')
    ap.add_argument('--max-heading', type=float, default=c.max_heading_deg, help='stop if turned further (degrees)')
    ap.add_argument('--max-offset', type=float, default=c.max_offset_m, help='stop if further off-centre (metres)')
    ap.add_argument('--saturation', type=float, default=c.saturation_s, help='stop if at full lock this long')
    ap.add_argument('--no-gyro', action='store_true', help='drive without the gyro (removes the wrong-way stop)')
    ap.add_argument('--rate', type=float, default=20.0, help='commands per second (the ESP watchdog is 250 ms)')
    ap.add_argument('--profile', choices=sorted(PROFILES), default='corridor',
                    help='corridor (walls) or field (straw furrow: tight limits, 3 s runs)')
    profile = ap.parse_known_args()[0].profile
    ap.set_defaults(**PROFILES[profile])
    a = ap.parse_args()
    if not 1550 <= a.throttle <= 1650:
        raise SystemExit('--throttle must be 1550-1650 (the firmware refuses anything else)')
    if not (STEER_MIN_US + 100 <= a.centre <= STEER_MAX_US - 100) or not 50 <= a.steer_range <= 350:
        raise SystemExit(f'--centre must be {STEER_MIN_US + 100}-{STEER_MAX_US - 100} and --steer-range 50-350 us')
    if a.rate < 8:
        raise SystemExit('--rate below 8 Hz would trip the ESP 250 ms watchdog')
    if min(a.lost, a.stale, a.one_side, a.max_run, a.saturation) <= 0 or a.max_run > 120:
        raise SystemExit('the time limits must be above 0 (and --max-run at most 120)')
    cfg = Config(throttle_us=a.throttle, centre_us=a.centre, steer_range_us=a.steer_range,
                 steer_direction=a.steer_direction, k_offset=a.k_offset, k_heading=a.k_heading, max_run_s=a.max_run,
                 stale_s=a.stale, lost_s=a.lost, one_side_s=a.one_side, max_heading_deg=a.max_heading,
                 max_offset_m=a.max_offset, saturation_s=a.saturation, require_gyro=not a.no_gyro, **PROFILE_CONFIG[profile])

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
                             f'upload firmware UGV_SERIAL_V8 for {a.throttle}')
        print(f'ESP ready: forward throttle up to {link.forward_cap_us} us, sessions up to {link.max_run_s:g} s')
        cfg.steer_max_us = link.steer_max_us(link.status())
        if cfg.steer_max_us < STEER_MAX_US:
            print(f'NOTE: this ESP firmware stops steering at {cfg.steer_max_us} us; upload UGV_SERIAL_V6 for {STEER_MAX_US}')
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

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)     # keep the handlers set above
    drive = RowDrive(cfg)
    node = Bridge(drive)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    logdir = os.path.expanduser('~/row_logs')
    os.makedirs(logdir, exist_ok=True)
    logfile = open(os.path.join(logdir, time.strftime('row_%Y%m%d_%H%M%S.csv')), 'w', newline='')
    log = csv.writer(logfile)
    log.writerow(['t', 'state', 'reason', 'throttle_us', 'steer_us', 'steer', 'trim', 'offset_m', 'heading_deg',
                  'sides', 'gyro_left_deg_s', 'rejected'])
    period = 1.0 / a.rate
    session = False                              # an ARMed session is open on the ESP
    last_print, last_reason = 0.0, None
    mode = 'DRIVE' if link else 'DRY RUN (nothing is sent; use --drive)'
    print(f'Profile {profile}. {mode}. Throttle {a.throttle} us, steering {a.centre} +- {a.steer_range} us '
          f'(direction {a.steer_direction:+d}).\nKeys: g = go, any other key = STOP, q = quit.\n', flush=True)
    try:
        with Keyboard() as kb:
            next_t = time.monotonic()
            while True:
                k = kb.key(max(0.0, next_t - time.monotonic()))
                now = time.monotonic()
                with node.lock:
                    if k == 'q':
                        drive.stop('quit')
                        break
                    if k == 'g':
                        ok, msg = drive.go(now)
                        print(f'\n>>> {"GO" if ok else "not starting"}: {msg}', flush=True)
                    elif k is not None:
                        drive.stop('stopped by key press')
                    if k is not None and now < next_t:
                        continue                 # keep the command timing
                    cmd = drive.tick(now)
                    state, reason, steer, est = drive.state, drive.reason, drive.steer, drive.estimate
                    seen, yaw = drive.row_in_view(now), np.degrees(drive.yaw_rate)
                    if state == 'DRIVING' or reason != last_reason:
                        log.writerow([f'{time.time():.3f}', state, reason, *(cmd or (STOP_US, 0)), f'{steer:.3f}',
                                      f'{drive.trim:.3f}', *(est or ('', '')), drive.est[3] if drive.est else 0,
                                      f'{yaw:.1f}', drive.rejected])
                        logfile.flush()
                next_t = now + period
                try:
                    if cmd and link:
                        if not session:
                            # The full driving steering range must be requested explicitly:
                            # SerialLink.arm() otherwise limits steering to 1670-1730 us and
                            # send() would refuse any real correction.
                            link.arm(min(cfg.max_run_s + 2, link.max_run_s),
                                     config={'drive_steering_min_us': STEER_MIN_US,
                                             'drive_steering_max_us': cfg.steer_max_us})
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
                                f'steer {steer:+.2f} -> {drive.steer_us()} us | offset {off:+.2f} m, '
                                f'heading {hdg:+.1f} | gyro {yaw:+.0f} deg/s')
                        last_reason = None
                    else:
                        text = f'{state}: {reason} | row {"IN VIEW" if seen else "not in view"} | gyro {yaw:+.0f}'
                        if cfg.require_gyro and not drive.gyro_ok(now):
                            text += ' | NO GYRO (keep it still)'
                    print('\r' + text[:118].ljust(118), end='', flush=True)
                    node.publish_status(text)
    except KeyboardInterrupt:
        pass
    finally:
        for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
            signal.signal(sig, signal.SIG_IGN)   # nothing may interrupt the STOP below
        if link:
            link.close()                         # sends STOP, then closes the port
        try:                                     # the terminal or ROS may already be gone
            node.publish_status(f'ENDED: {drive.reason}')
            logfile.close()
            print(f'\nStopped and disconnected. Log: {logfile.name}', flush=True)
        except Exception:
            pass
        executor.shutdown()
        spinner.join(timeout=2)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
