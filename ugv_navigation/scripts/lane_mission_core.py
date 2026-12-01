"""Drive the UGV lane by lane over the drone's field map, without the drone. No ROS, no serial.

  - Where it is: MapLocalizer adds up the ground odometry (camera + gyro). While the row
    follower holds the robot in a lane, its sideways position and heading are pulled onto that
    lane's centre line (the follower measures both), so drift only builds up along the lane
    and during turns.
  - Inside a lane the existing row follower steers (row_drive_logic.RowDrive, unchanged).
  - The lane has ended when the follower loses the furrow AND the odometry says the robot is
    near the end of the lane on the map. Losing it much earlier is a stop, not a turn.
  - Then a U-turn into the next lane: drive out, turn 90 deg, cross, turn 90 deg, steer onto
    the next lane's centre line until the follower sees both sides, then follow it again.

Map frame: metres north, east (map.json). Headings are compass bearings (rad, clockwise from
north). Robot frame: x forward, y left; turns and steering + = LEFT.
"""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def bearing_of(v):
    return math.atan2(v[1], v[0])                 # (north, east) vector -> compass bearing


def unit(b):
    return np.array([math.cos(b), math.sin(b)])   # compass bearing -> (north, east)


def left_of(b):
    """Unit vector to the left of a compass bearing (north up, east right)."""
    return np.array([math.sin(b), -math.cos(b)])


# ======================================================================= lanes and the plan
class LaneRun:
    """One lane, driven from one end. along = metres from the entry end, across = + left."""

    def __init__(self, lane, entry):
        a, b = np.array(lane['end_a_ne'], float), np.array(lane['end_b_ne'], float)
        self.lane, self.entry = lane, entry
        self.start, self.finish = (a, b) if entry == 'a' else (b, a)
        d = self.finish - self.start
        self.length = float(np.linalg.norm(d))
        self.bearing = bearing_of(d)
        self.u, self.l = unit(self.bearing), left_of(self.bearing)

    @property
    def name(self):
        return 'L%d' % self.lane['priority_rank']

    def along(self, p):
        return float((np.asarray(p) - self.start) @ self.u)

    def across(self, p):
        return float((np.asarray(p) - self.start) @ self.l)

    def point(self, along, across=0.0):
        return self.start + along * self.u + across * self.l


def find_lane(lanes, key):
    """'L3' = priority rank 3 (as printed by map_receiver.py); 'id5' = lane id 5."""
    k = key.strip().lower()
    for L in lanes:
        if (k.startswith('id') and L['id'] == int(k[2:])) or (k.startswith('l') and L['priority_rank'] == int(k[1:])):
            return L
    raise ValueError('no lane %s in this map (lanes: %s)'
                     % (key, ', '.join('L%d' % L['priority_rank'] for L in sorted(lanes, key=lambda L: L['priority_rank']))))


def plan_lanes(lanes, start_lane, start_entry, order='sweep', count=0, skip=1):
    """The lanes to drive, in order, each with the end to enter from.

    sweep: from the start lane across the field towards the side with more lanes, every
    `skip`-th lane (2 = every other lane, for wider U-turns). priority: the start lane, then
    the others by priority rank. Each lane is entered from the field end where the last one
    was left, so consecutive lanes are joined by one U-turn (or a longer crossing)."""
    first = LaneRun(start_lane, start_entry)
    axis_u, axis_l = first.u, first.l

    def lat(L):
        c = (np.array(L['end_a_ne'], float) + np.array(L['end_b_ne'], float)) / 2
        return float((c - first.start) @ axis_l)
    if order == 'priority':
        rest = sorted([L for L in lanes if L is not start_lane], key=lambda L: L['priority_rank'])
    else:
        others = sorted([L for L in lanes if L is not start_lane], key=lat)
        left = [L for L in others if lat(L) > 0.2]
        right = [L for L in others if lat(L) < -0.2][::-1]
        rest = (left if len(left) >= len(right) else right)[skip - 1::skip]
    seq = [start_lane] + rest
    if count > 0:
        seq = seq[:count]
    runs = [first]
    for L in seq[1:]:
        a, b = np.array(L['end_a_ne'], float), np.array(L['end_b_ne'], float)
        # enter from the end on the side of the field where the previous lane finished
        prev_far = (runs[-1].finish - first.start) @ axis_u
        entry = 'a' if abs((a - first.start) @ axis_u - prev_far) < abs((b - first.start) @ axis_u - prev_far) else 'b'
        runs.append(LaneRun(L, entry))
    return runs


def start_from_map(lanes, ugv_start):
    """(lane, entry end, metres along from that end) from map.json's ugv_start, or None."""
    if not ugv_start or 'lane_id' not in ugv_start or ugv_start.get('lane_distance_m', 9) > 0.6:
        return None
    lane = next((L for L in lanes if L['id'] == ugv_start['lane_id']), None)
    if lane is None:
        return None
    entry = ugv_start.get('near_end', 'a')
    along = ugv_start['lane_along_m'] if entry == 'a' else lane['length_m'] - ugv_start['lane_along_m']
    return lane, entry, max(0.0, along)


# ======================================================================= where the robot is
class MapLocalizer:
    """Pose (north, east, heading) in the map, from odometry, pulled onto the lane while in it."""

    def __init__(self, n, e, heading):
        self.p = np.array([n, e], float)
        self.h = heading                       # compass bearing, rad
        self.distance = 0.0

    def move(self, dx, dy, dyaw):
        """Robot moved dx forward, dy left, turned dyaw left (all since the last call)."""
        mid = self.h - dyaw / 2
        self.p += dx * unit(mid) + dy * left_of(mid)
        self.h = wrap(self.h - dyaw)
        self.distance += math.hypot(dx, dy)

    def correct(self, run, offset, heading_rad, gain=0.25):
        """Row follower inside `run`: the row centre is offset m to the LEFT of the robot and
        the row runs heading_rad to the left of where the robot points."""
        across_meas = -offset
        h_meas = run.bearing + heading_rad
        across = run.across(self.p)
        self.p += gain * (across_meas - across) * run.l
        self.h = wrap(self.h + gain * wrap(h_meas - self.h))


# ======================================================================= the mission
@dataclass
class MissionConfig:
    end_margin_m: float = 1.5       # furrow lost within this (or 10 % of the lane) of the end = lane end
    overrun_m: float = 1.5          # odometry this far past the map's lane end = lane end anyway
    exit_m: float = 1.0             # drive this far out of the lane before turning (room to line up again)
    turn_lead_deg: float = 12.0     # stop turning this early (steering takes time to centre)
    turn_radius_m: float = 0.7      # first guess (29 Nov straw runs: ~0.5 m left, ~0.7 m right); measured on each first turn
    enter_lookahead_m: float = 0.8
    enter_max_m: float = 2.5        # no furrow this far into the next lane: stop
    enter_tolerance_m: float = 0.35 # further than this from the lane line at its mouth: stop
    max_overshoot_m: float = 0.45   # a U-turn that would land further past the next lane: stop first
    k_heading: float = 1.6          # headland steering per radian of heading error
    k_across: float = 0.8           # ... per metre off the line
    odom_lost_s: float = 0.8        # turns need fresh odometry; stop after this long without
    lane_odom_lost_s: float = 2.0   # in a lane the follower steers, so allow longer
    phase_s: float = 12.0           # any headland step taking longer than this: stop
    bed_stop_s: float = 1.0         # the map says it's on a bed this long during a turn: stop
    speed_mps: float = 0.5          # 'speed' odometry (no camera odometry): assumed speed
    max_time_s: float = 600.0
    stall_s: float = 2.0            # driving but the odometry shows no movement this long: stop (thick straw)
    stall_mps: float = 0.05
    max_tilt_deg: float = 12.0      # tilted further (climbing a bed) for tilt_s: stop. Not checked in the turns,
    tilt_s: float = 0.3             # where the sideways acceleration looks like tilt


HEADLAND = ('EXIT', 'TURN1', 'CROSS', 'TURN2', 'ENTER')
MOVING = ('IN_LANE',) + HEADLAND


class Mission:
    """IDLE -> IN_LANE -> (lane end) EXIT -> TURN1 -> CROSS -> TURN2 -> ENTER -> IN_LANE ... -> DONE.
    Any problem -> STOPPED; 'g' resumes only with a row in view (it then follows that lane)."""

    def __init__(self, runs, drive, cfg=None, start_along=0.0, odometry='camera', map_state=None):
        self.runs, self.rd, self.cfg = runs, drive, cfg or MissionConfig()
        self.idx = 0
        r0 = runs[0]
        self.loc = MapLocalizer(*r0.point(start_along), r0.bearing)
        self.phase, self.reason = 'IDLE', 'press g to start in %s' % r0.name
        self.odometry = odometry
        self.map_state = map_state             # f(n, e) -> 'crop' / 'free' / 'unknown', or None
        self.phase_t = self.start_t = None
        self.odom_t = None
        self.last_t = None
        self.gyro_yaw = 0.0                    # integrated gyro: every turn comes from here
        self.gyro_used = 0.0                   # ... up to here it is already in the heading
        self.odom_stamp = None                 # camera time of the last odometry frame, valid or not
        self.moved_to = None                   # the position covers the movement up to this time
        self.ahead = 0.0                       # m added by dead reckoning since the last odometry frame
        self.turn_from = None                  # (heading, position) at the start of TURN1
        self.radius = self.cfg.turn_radius_m
        self.radius_measured = False
        self.side = 1                          # U-turn to the left (+1) or right (-1)
        self.on_bed_since = None
        self.stopped_in = None                 # the phase it was in when it stopped
        self.tilt_since = None
        self.tilt = 0.0                        # degrees from level, from the accelerometer
        self.trail = deque()                   # (t, position) over the last stall_s, for the stall check
        self.go_t = 0.0
        self.exit_from = 0.0                   # odometry distance when the last lane ended
        self.cross_gap = 0.0                   # metres across to the next lane
        self.last_speed = 0.0                  # m/s forward from the camera odometry, for dropouts
        self._tick_t = None
        self.events = []                       # (t, text) for the log

    # ---------------------------------------------------------------- inputs
    @property
    def run(self):
        return self.runs[min(self.idx, len(self.runs) - 1)]

    def on_gyro(self, t, rate):
        self.rd.on_gyro(t, rate)
        if self.last_t is not None:
            self.gyro_yaw += rate * min(max(t - self.last_t, 0.0), 0.05)
        self.last_t = t

    def on_state(self, t, valid, offset, heading_deg, left, right):
        self.rd.on_state(t, valid, offset, heading_deg, left, right)
        if (self.phase == 'IN_LANE' and valid and math.isfinite(left) and math.isfinite(right)
                and math.isfinite(offset) and math.isfinite(heading_deg)):
            self.loc.correct(self.run, offset, math.radians(heading_deg))

    def on_tilt(self, t, deg):
        self.tilt = deg

    def _turned(self):
        """Turn (rad, left +) from the gyro that is not in the heading yet; marks it as used."""
        dyaw = self.gyro_yaw - self.gyro_used
        self.gyro_used = self.gyro_yaw
        return dyaw

    def on_odom(self, t, valid, dx, dy, dyaw, stamp=None):
        """One odometry frame. Each frame is measured against the one before it, so a frame that
        gave nothing (29 Nov: 23-30 % of them in the fast runs) is a piece of movement that no
        later frame includes: its turn comes from the gyro, its distance from the last speed."""
        if self.odometry != 'camera':
            return
        stamp = t if stamp is None else stamp
        span = None if self.odom_stamp is None else stamp - self.odom_stamp
        self.odom_stamp = stamp
        gyro = self.last_t is not None and t - self.last_t < 0.3
        turned = self._turned()
        if valid:
            if span is not None and span > 0.02:
                self.last_speed += 0.5 * (max(0.0, min(dx / span, 2.0)) - self.last_speed)
            self.loc.move(dx - self.ahead, dy, turned if gyro else dyaw)
            self.odom_t = t
        else:
            gap = 0.0 if self.moved_to is None else max(0.0, min(t - self.moved_to, 0.5))
            go = self.last_speed * gap if self.phase in MOVING else 0.0
            self.loc.move(go, 0.0, turned)
        self.moved_to, self.ahead = t, 0.0

    def _dead_reckon(self, t, dt):
        """No odometry frames arriving: assumed speed forward, turns from the gyro."""
        if self.odometry == 'speed':
            self.loc.move(self.cfg.speed_mps * dt, 0.0, self._turned())
            return
        go = self.last_speed * max(0.0, min(t - (t if self.moved_to is None else self.moved_to), 0.5))
        self.loc.move(go, 0.0, self._turned())
        self.ahead += go
        self.moved_to = t

    # ---------------------------------------------------------------- control helpers
    def _event(self, t, text):
        self.events.append((t, text))

    def _set(self, t, phase, reason=''):
        self.phase, self.phase_t, self.reason = phase, t, reason
        self._event(t, '%s %s' % (phase, reason))

    def stop(self, t, reason):
        if self.phase not in ('IDLE', 'DONE', 'STOPPED'):
            self.stopped_in = self.phase
            self.rd.stop(reason)
            self._set(t, 'STOPPED', reason)
        else:
            self.reason = reason

    def _steer_cmd(self, steer):
        lo, hi = self.rd.steer_limits()
        self.rd.steer = max(lo, min(hi, steer))
        return self.rd.cfg.throttle_us, self.rd.steer_us()

    def _hold(self, bearing, line=None):
        """Steering towards a bearing, and onto a line (LaneRun) if given."""
        c = self.cfg
        s = -c.k_heading * wrap(bearing - self.loc.h)
        if line is not None:
            s -= c.k_across * line.across(self.loc.p)
        return s - self.rd.trim

    def _full(self, side):
        lo, hi = self.rd.steer_limits()
        return hi if side > 0 else lo

    def go(self, t):
        """Start, or resume after a stop: the row follower must see the lane (both sides)."""
        if self.phase == 'DONE':
            return False, 'all lanes done'
        if self.phase in ('IN_LANE',) + HEADLAND:
            return False, 'already running'
        if self.odometry == 'camera' and (self.odom_t is None or t - self.odom_t > 0.5):
            return False, 'no camera odometry (/ugv/odom): is ground_odometry.py running and seeing the ground?'
        if self.phase == 'STOPPED' and self.stopped_in in ('EXIT', 'TURN1', 'CROSS', 'TURN2'):
            self.idx += 1                      # stopped between lanes: it must now be put in the next one
            self.stopped_in = None
        ok, msg = self.rd.go(t)
        if not ok:
            return False, msg
        self.rd.cfg.max_run_s = 1e6            # the mission has its own limits
        if self.start_t is None:
            self.start_t = t
        self.tilt_since = None
        self.trail.clear()
        self.go_t = t
        self._set(t, 'IN_LANE', self.run.name)
        return True, 'following %s (%d of %d), %.1f m long' % (self.run.name, self.idx + 1, len(self.runs), self.run.length)

    # ---------------------------------------------------------------- the step
    def tick(self, t):
        """Called at the command rate. (throttle_us, steer_us) while moving, else None."""
        c = self.cfg
        dt = 0.0 if self._tick_t is None else min(max(t - self._tick_t, 0.0), 0.2)
        self._tick_t = t
        if self.phase in MOVING and (self.odometry == 'speed' or self.ahead > 0.0
                                     or self.moved_to is None or t - self.moved_to > 0.2):
            self._dead_reckon(t, dt)
        if self.phase in ('IDLE', 'DONE', 'STOPPED'):
            return None
        if self.start_t is not None and t - self.start_t > c.max_time_s:
            self.stop(t, 'mission time limit (%g s)' % c.max_time_s)
            return None
        if self.rd.cfg.require_gyro and not self.rd.gyro_ok(t):
            self.stop(t, 'RealSense gyro data stopped')
            return None
        if self.odometry == 'camera':
            limit = c.lane_odom_lost_s if self.phase == 'IN_LANE' else c.odom_lost_s
            if self.odom_t is None or t - self.odom_t > limit:
                self.stop(t, 'no camera odometry for %.1f s (/ugv/odom)' % limit)
                return None
        # stalled: commanded forward but the camera odometry sees (almost) no movement over stall_s
        # (29 Nov: thick straw). Net movement, so odometry noise standing still doesn't hide it.
        if self.odometry == 'camera':
            self.trail.append((t, self.loc.p.copy()))
            while len(self.trail) > 2 and self.trail[1][0] <= t - c.stall_s:
                self.trail.popleft()
            t0, p0 = self.trail[0]
            if (t - t0 >= c.stall_s and t - self.go_t > c.stall_s + 1.0
                    and float(np.linalg.norm(self.loc.p - p0)) < c.stall_mps * c.stall_s):
                self.stop(t, 'stalled: moved under %.0f cm in %g s (thick straw? push it free, then g)'
                          % (100 * c.stall_mps * c.stall_s, c.stall_s))
                return None
        if self.phase not in ('TURN1', 'TURN2') and self.tilt > c.max_tilt_deg:
            self.tilt_since = t if self.tilt_since is None else self.tilt_since
            if t - self.tilt_since > c.tilt_s:
                self.stop(t, 'tilted %.0f deg (climbing a bed?)' % self.tilt)
                return None
        else:
            self.tilt_since = None
        run = self.run
        s = run.along(self.loc.p)

        if self.phase == 'IN_LANE':
            cmd = self.rd.tick(t)
            near_end = s >= run.length - max(c.end_margin_m, 0.10 * run.length)
            if cmd is None:                    # the follower stopped: lane end, or a real problem
                if near_end:
                    return self._lane_end(t, 'furrow ended at %.1f of %.1f m' % (s, run.length))
                self.stop(t, '%s (at %.1f of %.1f m in %s)' % (self.rd.reason, s, run.length, run.name))
                return None
            if s > run.length + c.overrun_m:
                self.rd.stop('lane end (map)')
                return self._lane_end(t, 'odometry %.1f m is past the lane end (%.1f m)' % (s, run.length))
            return cmd

        limit = c.phase_s + (2.0 * self.cross_gap if self.phase == 'CROSS' else 0.0)   # long crossings take longer
        if self.phase in HEADLAND and t - self.phase_t > limit:
            self.stop(t, '%s took longer than %.0f s' % (self.phase, limit))
            return None
        if self.phase in ('TURN1', 'CROSS', 'TURN2') and self.map_state is not None:
            if self.map_state(*self.loc.p) == 'crop':
                self.on_bed_since = t if self.on_bed_since is None else self.on_bed_since
                if t - self.on_bed_since > c.bed_stop_s:
                    self.stop(t, 'the map says it is on a bed during the turn (position estimate off?)')
                    return None
            else:
                self.on_bed_since = None

        nxt = self.runs[self.idx + 1] if self.idx + 1 < len(self.runs) else None
        if self.phase == 'EXIT':
            # out past the map's lane end AND far enough since the furrow ended (short odometry
            # distances are accurate even when the map or the long-run odometry is off)
            if s >= run.length + c.exit_m and self.loc.distance - self.exit_from >= c.exit_m:
                self.turn_from = (self.loc.h, self.loc.p.copy())
                self._set(t, 'TURN1', 'towards %s' % nxt.name)
            else:
                return self._steer_cmd(self._hold(run.bearing, run))
        if self.phase == 'TURN1':
            turned = abs(wrap(self.loc.h - self.turn_from[0]))
            if turned >= math.radians(90 - c.turn_lead_deg):
                # sideways move during an arc of angle a is R (1 - cos a): measure R from it
                moved = float((self.loc.p - self.turn_from[1]) @ (self.side * run.l))
                r = moved / max(1.0 - math.cos(turned), 0.3)
                if 0.2 < r < 5.0:
                    self.radius = r if not self.radius_measured else 0.5 * (self.radius + r)
                    self.radius_measured = True
                self._set(t, 'CROSS', 'turn radius about %.2f m' % self.radius)
            else:
                return self._steer_cmd(self._full(self.side) - self.rd.trim)
        if self.phase == 'CROSS':
            # remaining distance sideways to the next lane's centre line, measured along the crossing
            remaining = self.side * nxt.across(self.loc.p)
            cross_bearing = run.bearing - self.side * math.pi / 2
            if remaining <= self.radius:
                overshoot = self.radius - remaining
                if overshoot > c.max_overshoot_m:
                    self.stop(t, 'the U-turn (radius about %.2f m) is too wide for %s, only %.2f m away: '
                                 'stopped in the headland (try --skip 2)' % (self.radius, nxt.name, remaining))
                    return None
                self._set(t, 'TURN2', '%.2f m to the next lane' % remaining)
            else:
                return self._steer_cmd(self._hold(cross_bearing))
        if self.phase == 'TURN2':
            if abs(wrap(nxt.bearing - self.loc.h)) <= math.radians(c.turn_lead_deg):
                self.idx += 1
                self._set(t, 'ENTER', nxt.name)
            else:
                return self._steer_cmd(self._full(self.side) - self.rd.trim)
        if self.phase == 'ENTER':
            run = self.run
            s = run.along(self.loc.p)
            ok, msg = self.rd.go(t)
            if ok:
                self.rd.cfg.max_run_s = 1e6
                self._set(t, 'IN_LANE', '%s (%d of %d)' % (run.name, self.idx + 1, len(self.runs)))
                return self.rd.tick(t)
            if s > c.enter_max_m:
                self.stop(t, 'no furrow found %.1f m into %s (%s)' % (s, run.name, msg))
                return None
            off_line = abs(run.across(self.loc.p))
            mouth = -0.3 - 0.04 * self.runs[self.idx - 1].length      # allow for odometry error over the last lane
            if s > mouth and off_line > c.enter_tolerance_m and not self.rd.row_in_view(t):
                self.stop(t, 'not lined up with %s: %.2f m to the side at the lane mouth '
                             '(turn too wide? try --skip 2)' % (run.name, off_line))
                return None
            est = self.rd.est
            if self.rd.row_in_view(t) and est is not None and est[3] == 2:
                # the follower sees the furrow: steer onto it (the map line can be off by tens of cm)
                rc = self.rd.cfg
                return self._steer_cmd(rc.k_offset * est[1] + rc.k_heading * est[2] - self.rd.trim)
            target = run.point(max(s, 0.0) + c.enter_lookahead_m)
            d = target - self.loc.p
            return self._steer_cmd(-c.k_heading * wrap(bearing_of(d) - self.loc.h) - self.rd.trim)
        return None

    def _lane_end(self, t, why):
        run = self.run
        self._event(t, 'lane end %s: %s' % (run.name, why))
        if self.idx >= len(self.runs) - 1:
            self._set(t, 'DONE', 'all %d lanes driven' % len(self.runs))
            return None
        nxt = self.runs[self.idx + 1]
        self.side = 1 if run.across(nxt.start) > 0 else -1     # the next lane is to the left: turn left
        self.cross_gap = abs(run.across(nxt.start))
        self.exit_from = self.loc.distance
        self._set(t, 'EXIT', '%s -> %s, U-turn %s' % (run.name, nxt.name, 'left' if self.side > 0 else 'right'))
        self.rd.state, self.rd.reason = 'STOPPED', 'mission: headland'
        return self._steer_cmd(self._hold(run.bearing, run))
