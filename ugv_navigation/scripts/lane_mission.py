#!/usr/bin/env python3
"""Drive the field lane by lane from the drone's map, with no drone overhead.

The row follower (row_fusion.py) steers inside each lane exactly as row_drive.py does; the
camera odometry (ground_odometry.py) and the map (~/maps/current from map_receiver.py) say
where the car is and when a lane has ended; then it U-turns into the next lane.
Run it in its own terminal over SSH: the keyboard is the controls, as in row_drive.py.

  Keys:  g = go / resume (only with both sides of a furrow in view)   any other key = STOP   q = quit

  python3 scripts/lane_mission.py                         # dry run: plan + what it would send
  python3 scripts/lane_mission.py --lanes 2 --drive       # really drive: 2 lanes, one U-turn
  python3 scripts/lane_mission.py --start-lane L3 --start-end a   # if the drone didn't see the car

Start: where the drone saw the car parked during the survey (map.json ugv_start), or
--start-lane/--start-end. The car must be at the start of that lane, pointing into it.

Stops (car neutral, waits for g): every row_drive.py failsafe while in a lane (row lost
before the lane end, one side, turned or off-centre too far, gyro, steering), plus: camera
odometry silent, stalled (no movement for 2 s), tilted over 12 deg, a headland step taking too long, a U-turn too wide for the next lane, not
lined up at the next lane's mouth, no furrow found in the next lane, the map saying it is on
a bed during a turn, the mission time limit, the ESP watchdog (250 ms), any key, Ctrl+C,
closing the terminal, or: ros2 topic pub --once /lane_mission/stop std_msgs/msg/Empty
Every run is logged to ~/row_logs/mission_<time>.csv.
"""
import argparse
import csv
import math
import os
import signal
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
from std_msgs.msg import Empty, Float32MultiArray, Float64MultiArray, String

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ugv_corridor_following', 'scripts'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ugv_pose_estimation', 'ugv', 'pose_receiver'))
import lane_mission_core as M                                         # noqa: E402
from map_receiver import FieldMap                                     # noqa: E402
from row_drive import ESP_PORT, PROFILE_CONFIG, PROFILES, Keyboard    # noqa: E402
from row_drive_logic import STEER_MAX_US, STEER_MIN_US, STOP_US, Config, RowDrive   # noqa: E402


class Bridge(Node):
    def __init__(self, mission):
        super().__init__('lane_mission')
        self.m = mission
        self.lock = threading.Lock()
        self.up = self.bias = None
        self.rest = []
        self.acc = None                          # low-passed accelerometer, for the tilt
        self.create_subscription(Float32MultiArray, '/corridor/state', self.on_state, 10)
        self.create_subscription(Imu, '/camera/camera/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/ugv/odom', self.on_odom, 20)
        self.create_subscription(Empty, '/lane_mission/stop', self.on_stop, 10)
        self.status_pub = self.create_publisher(String, '/lane_mission/status', 10)

    def on_imu(self, m):
        w = np.array([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])
        a = np.array([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
        now = time.monotonic()
        with self.lock:
            if self.m.phase in ('IDLE', 'STOPPED', 'DONE'):   # standing still: learn 'up' and the gyro bias
                self.rest.append(np.concatenate([w, a]))
                if len(self.rest) >= 200:
                    r, self.rest = np.array(self.rest), []
                    if r[:, :3].std(0).max() < 0.02 and r[:, 3:].std(0).max() < 0.3:
                        up = r[:, 3:].mean(0)
                        self.up, self.bias = up / np.linalg.norm(up), r[:, :3].mean(0)
            else:
                self.rest = []
            if self.up is not None:
                self.m.on_gyro(now, float((w - self.bias) @ self.up))
                self.acc = a if self.acc is None else self.acc + 0.05 * (a - self.acc)   # ~0.1 s at 200 Hz
                n = np.linalg.norm(self.acc)
                if n > 1.0:
                    self.m.on_tilt(now, float(np.degrees(np.arccos(np.clip(self.acc @ self.up / n, -1, 1)))))

    def on_state(self, msg):
        d = list(msg.data) + [float('nan')] * 7
        with self.lock:
            self.m.on_state(time.monotonic(), d[0] > 0.5, d[1], d[2], d[3], d[4])

    def on_odom(self, msg):
        d = list(msg.data)
        if len(d) < 5:
            return
        with self.lock:
            self.m.on_odom(time.monotonic(), d[1] > 0.5, d[2], d[3], d[4], stamp=d[0])

    def on_stop(self, _msg):
        with self.lock:
            self.m.stop(time.monotonic(), 'stop requested on /lane_mission/stop')

    def publish_status(self, text):
        self.status_pub.publish(String(data=text))


def describe(runs, cfg):
    lines = []
    total = 0.0
    for i, r in enumerate(runs):
        total += r.length
        turn = ''
        if i + 1 < len(runs):
            side = 'left' if r.across(runs[i + 1].start) > 0 else 'right'
            gap = abs(r.across(runs[i + 1].start))
            turn = f'  then U-turn {side} ({gap:.1f} m across)'
            total += gap + 2 * cfg.exit_m
        lines.append(f'  {i + 1}. {r.name} (lane id {r.lane["id"]}), {r.length:.1f} m, entered from end {r.entry}{turn}')
    return '\n'.join(lines), total


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--map', default='~/maps/current', help='map package (default: the one map_receiver.py made current)')
    ap.add_argument('--start-lane', help='L3 = priority rank 3 as map_receiver prints it, or id5 (default: where the drone saw the car)')
    ap.add_argument('--start-end', choices=('a', 'b'), help="which end of the start lane the car is at (map.json end_a_ne / end_b_ne)")
    ap.add_argument('--start-along', type=float, default=None, help='metres into the start lane (default 0.5, or from the drone)')
    ap.add_argument('--lanes', type=int, default=0, help='drive this many lanes (0 = all in the plan)')
    ap.add_argument('--order', choices=('sweep', 'priority'), default='sweep',
                    help='sweep = neighbouring lanes across the field; priority = by priority rank (longer crossings)')
    ap.add_argument('--skip', type=int, default=1, help='sweep every Nth lane (2 = every other lane, for wider U-turns)')
    ap.add_argument('--odometry', choices=('camera', 'speed'), default='camera',
                    help='camera = ground_odometry.py; speed = assume --speed and the gyro (much less accurate)')
    ap.add_argument('--speed', type=float, default=M.MissionConfig.speed_mps, help='m/s assumed with --odometry speed')
    ap.add_argument('--exit', type=float, default=M.MissionConfig.exit_m, help='m driven out of a lane before turning')
    ap.add_argument('--turn-radius', type=float, default=M.MissionConfig.turn_radius_m, help='first guess, m (measured on the first turn)')
    ap.add_argument('--max-time', type=float, default=M.MissionConfig.max_time_s, help='stop after this many seconds')
    ap.add_argument('--drive', action='store_true', help='open the ESP and really send commands (default: dry run)')
    ap.add_argument('--port', default=ESP_PORT)
    ap.add_argument('--throttle', type=int, default=1650,
                    help='forward throttle, us (1550-1650; in the straw field the car does not drive properly below 1650)')
    c = Config()
    f = PROFILES['field']
    ap.add_argument('--centre', type=int, default=f['centre'])
    ap.add_argument('--steer-range', type=int, default=c.steer_range_us)
    ap.add_argument('--steer-direction', type=int, choices=(1, -1), default=c.steer_direction)
    ap.add_argument('--k-offset', type=float, default=f['k_offset'])
    ap.add_argument('--k-heading', type=float, default=f['k_heading'])
    ap.add_argument('--rate', type=float, default=20.0)
    a = ap.parse_args()
    if not 1550 <= a.throttle <= 1650:
        raise SystemExit('--throttle must be 1550-1650 (the firmware refuses anything else)')
    if not (STEER_MIN_US + 100 <= a.centre <= STEER_MAX_US - 100) or not 50 <= a.steer_range <= 350:
        raise SystemExit(f'--centre must be {STEER_MIN_US + 100}-{STEER_MAX_US - 100} and --steer-range 50-350 us')
    if a.rate < 8 or a.skip < 1:
        raise SystemExit('--rate must be at least 8 Hz and --skip at least 1')

    # ------------------------------------------------------------------ the map and the plan
    fm = FieldMap.load(os.path.expanduser(a.map))
    lanes = fm.lanes
    if not lanes:
        raise SystemExit('this map has no lanes')
    if a.start_lane:
        start = M.find_lane(lanes, a.start_lane)
        entry = a.start_end
        if entry is None:
            if fm.ugv_start and fm.ugv_start.get('lane_id') == start['id']:
                entry = fm.ugv_start.get('near_end', 'a')
            else:
                raise SystemExit('give --start-end a or b: which end of %s the car is at '
                                 '(end a is at N %.1f E %.1f, end b at N %.1f E %.1f)'
                                 % (a.start_lane, *start['end_a_ne'], *start['end_b_ne']))
        along = 0.5 if a.start_along is None else a.start_along
    else:
        got = M.start_from_map(lanes, fm.ugv_start)
        if got is None:
            raise SystemExit('The drone did not see the car parked in a lane during the survey; give --start-lane '
                             'and --start-end. Lanes: ' + ', '.join('L%d' % L['priority_rank'] for L in
                                                                   sorted(lanes, key=lambda L: L['priority_rank'])))
        start, entry, along = got
        if a.start_along is not None:
            along = a.start_along
    runs = M.plan_lanes(lanes, start, entry, order=a.order, count=a.lanes, skip=a.skip)
    mcfg = M.MissionConfig(exit_m=a.exit, turn_radius_m=a.turn_radius, speed_mps=a.speed, max_time_s=a.max_time)
    text, total = describe(runs, mcfg)
    print(f'Map {fm.folder}\nPlan ({a.order}{", every %d" % a.skip if a.skip > 1 else ""}), '
          f'start {along:.1f} m into {runs[0].name} from end {entry}:\n{text}\n'
          f'About {total:.0f} m of driving. Headlands need about {a.exit + a.turn_radius + 0.5:.1f} m of open ground '
          f'past the bed ends.\n', flush=True)

    cfg = Config(throttle_us=a.throttle, centre_us=a.centre, steer_range_us=a.steer_range,
                 steer_direction=a.steer_direction, k_offset=a.k_offset, k_heading=a.k_heading,
                 max_run_s=1e6, stale_s=c.stale_s, lost_s=c.lost_s, one_side_s=f['one_side'],
                 max_heading_deg=f['max_heading'], max_offset_m=f['max_offset'], **PROFILE_CONFIG['field'])

    def _exit(signum, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGHUP, _exit)
    signal.signal(signal.SIGTERM, _exit)

    link = None
    if a.drive:
        from ugv_test.serial_link import SerialLink
        print(f'Opening the ESP on {a.port} ...', flush=True)
        link = SerialLink(a.port)
        if a.throttle > link.forward_cap_us:
            link.close()
            raise SystemExit(f'The ESP allows forward throttle up to {link.forward_cap_us} us; '
                             f'upload firmware UGV_SERIAL_V8 for {a.throttle}')
        cfg.steer_max_us = link.steer_max_us(link.status())
        print(f'ESP ready: forward throttle up to {link.forward_cap_us} us, sessions up to {link.max_run_s:g} s')
    if not sys.stdin.isatty():
        raise SystemExit('Run this in a terminal: the keyboard is the stop control.')

    rd = RowDrive(cfg)
    mission = M.Mission(runs, rd, mcfg, start_along=along, odometry=a.odometry, map_state=fm.state)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Bridge(mission)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    logdir = os.path.expanduser('~/row_logs')
    os.makedirs(logdir, exist_ok=True)
    logfile = open(os.path.join(logdir, time.strftime('mission_%Y%m%d_%H%M%S.csv')), 'w', newline='')
    log = csv.writer(logfile)
    log.writerow(['t', 'phase', 'reason', 'lane', 'along_m', 'lane_m', 'north', 'east', 'heading_deg',
                  'throttle_us', 'steer_us', 'steer', 'odom_age_s', 'row_in_view'])
    period = 1.0 / a.rate
    session_t = None
    last_print, last_reason, n_events = 0.0, None, 0
    mode = 'DRIVE' if link else 'DRY RUN (nothing is sent; use --drive)'
    print(f'{mode}. Keys: g = go / resume, any other key = STOP, q = quit.\n', flush=True)
    try:
        with Keyboard() as kb:
            next_t = time.monotonic()
            while True:
                k = kb.key(max(0.0, next_t - time.monotonic()))
                now = time.monotonic()
                with node.lock:
                    if k == 'q':
                        mission.stop(now, 'quit')
                        break
                    if k == 'g':
                        ok, msg = mission.go(now)
                        print(f'\n>>> {"GO" if ok else "not starting"}: {msg}', flush=True)
                    elif k is not None:
                        mission.stop(now, 'stopped by key press')
                    if k is not None and now < next_t:
                        continue
                    cmd = mission.tick(now)
                    phase, reason, run = mission.phase, mission.reason, mission.run
                    s = run.along(mission.loc.p)
                    odom_age = (now - mission.odom_t) if mission.odom_t else float('nan')
                    seen = rd.row_in_view(now)
                    log.writerow([f'{time.time():.3f}', phase, reason, run.name, f'{s:.2f}', f'{run.length:.2f}',
                                  f'{mission.loc.p[0]:.2f}', f'{mission.loc.p[1]:.2f}',
                                  f'{math.degrees(mission.loc.h):.1f}', *(cmd or (STOP_US, '')), f'{rd.steer:.3f}',
                                  f'{odom_age:.2f}', int(seen)])
                    events = mission.events[n_events:]
                    n_events = len(mission.events)
                next_t = now + period
                for _, e in events:
                    print(f'\n--- {e}', flush=True)
                try:
                    if cmd and link:
                        # one ESP session can last link.max_run_s: renew it at the start of a lane
                        if session_t is not None and now - session_t > link.max_run_s - 45 and phase == 'IN_LANE' \
                                and s < 1.0:
                            link.stop()
                            session_t = None
                        if session_t is None:
                            link.arm(link.max_run_s, config={'drive_steering_min_us': STEER_MIN_US,
                                                             'drive_steering_max_us': cfg.steer_max_us})
                            session_t = now
                        link.send(*cmd)
                    elif session_t is not None:
                        link.stop()
                        session_t = None
                except Exception as e:
                    with node.lock:
                        mission.stop(now, f'ESP link error: {e}')
                    session_t = None
                    if link:
                        link.stop()
                if reason != last_reason and phase in ('STOPPED', 'DONE'):
                    print(f'\n### {phase}: {reason}', flush=True)
                    last_reason = reason
                if now - last_print > 0.5:
                    last_print = now
                    text = (f'{phase:8s} {run.name} {s:5.1f}/{run.length:.1f} m | N {mission.loc.p[0]:6.1f} '
                            f'E {mission.loc.p[1]:6.1f} hdg {math.degrees(mission.loc.h) % 360:5.1f} | '
                            f'steer {rd.steer:+.2f} | odom {"ok" if odom_age < 0.3 else "OLD"} | row {"IN VIEW" if seen else "-"}')
                    if phase in ('IDLE', 'STOPPED', 'DONE'):
                        text += f' | {reason}'
                    print('\r' + text[:140].ljust(140), end='', flush=True)
                    node.publish_status(text)
                    logfile.flush()
    except KeyboardInterrupt:
        pass
    finally:
        for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
            signal.signal(sig, signal.SIG_IGN)
        if link:
            link.close()
        try:
            node.publish_status(f'ENDED: {mission.reason}')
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
