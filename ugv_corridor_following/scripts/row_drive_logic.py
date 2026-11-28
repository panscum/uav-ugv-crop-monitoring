"""Decision logic for row_drive.py: when to drive, how to steer, when to stop. No ROS, no serial.

Kept separate so every failsafe can be tested without the car. Signs: offset > 0 the row
centre is to the LEFT; heading > 0 the row runs to the LEFT; steer and turn rate > 0 LEFT.
"""
import math
from collections import deque
from dataclasses import dataclass
from typing import Optional

CENTRE_US = 1700           # steering the firmware returns to when stopped
STEER_MIN_US = 1400        # firmware limits while driving
STEER_MAX_US = 2000        # firmware V6; V5 stops at 1900 (row_drive.py asks the board)
STOP_US = 1500             # throttle: stop / neutral


@dataclass
class Config:
    throttle_us: int = 1560          # forward throttle while driving (firmware V5 allows 1550-1560)
    centre_us: int = 1750            # pulse that drives straight (chosen; about 1728 measured on 29 Nov 2026)
    steer_range_us: int = 250        # full steering = centre +- this, cut off at the firmware limits
    steer_max_us: int = STEER_MAX_US # what the board on the car allows
    steer_direction: int = -1        # this car: a larger pulse turns RIGHT (gyro, 29 Nov 2026)
    k_offset: float = 0.7            # steering per metre off-centre  (see FIELD_GUIDE.md)
    k_heading: float = 1.5           # steering per radian turned
    yaw_gain: float = 0.0034         # rad/s per us of steering, about, at the tested speed
    steer_delay_s: float = 0.45      # pulse to turn, measured
    estimate_age_s: float = 0.15     # how old the camera estimate is when it arrives, measured
    max_run_s: float = 10.0          # stop after this long, whatever happens
    stale_s: float = 0.6             # stop if the follower sends nothing for this long
    lost_s: float = 0.6              # stop if there was no acceptable estimate for this long
    one_side_s: float = 1.5          # stop if only one side has been seen for this long
    max_heading_deg: float = 25.0    # stop if turned further than this from the row
    max_offset_m: float = 1.0        # stop if further than this from the centre
    saturation_s: float = 1.5        # stop if steering stays at full lock for this long
    wrong_way_s: float = 0.5         # stop if the gyro shows turning against the steering this long
    jump_offset_m: float = 0.35      # an estimate that jumps more than this isn't believed
    jump_heading_deg: float = 12.0   # ... or disagrees with the gyro by more than this
    require_gyro: bool = True


def finite(x):
    return x is not None and math.isfinite(x)


class RowDrive:
    """State machine: IDLE -> (go) -> DRIVING -> (any failsafe or stop) -> STOPPED -> (go) ..."""

    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.state = 'IDLE'
        self.reason = 'press g to drive'
        self.last_state_t: Optional[float] = None
        self.last_valid_t: Optional[float] = None     # last estimate that was believed
        self.both_t: Optional[float] = None           # last believed estimate with both sides
        self.est = None                               # (t, offset m, heading rad, sides)
        self.estimate = None                          # (offset m, heading deg), for display
        self.steer = 0.0                              # -1 (full right) .. +1 (full left)
        self.trim = 0.0                               # steering needed to go straight, learned
        self.started_t = 0.0
        self.saturated_since = self.wrong_since = None
        self.gyro_t: Optional[float] = None
        self.yaw_rate = 0.0                           # rad/s, + = left, filtered
        self.gyro = deque(maxlen=400)                 # (t, integrated yaw)
        self.sent = deque(maxlen=200)                 # (t, steer) as sent
        self.rejected = 0

    # ---------------------------------------------------------------- inputs
    def on_gyro(self, t, yaw_rate):
        yaw = 0.0
        if self.gyro:
            t0, y0 = self.gyro[-1]
            yaw = y0 + yaw_rate * min(max(t - t0, 0.0), 0.1)
        self.gyro.append((t, yaw))
        self.gyro_t = t
        self.yaw_rate += 0.1 * (yaw_rate - self.yaw_rate)     # ~50 ms at 200 Hz

    def turned(self, t0, t1):
        """How far the robot turned (rad, + = left) between two times, from the gyro."""
        def at(t):
            best = None
            for tt, y in reversed(self.gyro):
                best = y
                if tt <= t:
                    break
            return best
        a, b = at(t0), at(t1)
        return 0.0 if a is None or b is None else b - a

    def gyro_ok(self, t):
        return self.gyro_t is not None and t - self.gyro_t < 0.3

    def sent_at(self, t):
        v = 0.0
        for tt, s in reversed(self.sent):
            if tt <= t:
                return s
        return v

    def on_state(self, t, valid, offset, heading_deg, left, right):
        """One /corridor/state message. left/right are the side distances, NaN if not seen."""
        self.last_state_t = t
        if not (valid and finite(offset) and finite(heading_deg)):
            return
        sides = int(finite(left)) + int(finite(right))
        heading = math.radians(heading_deg)
        tc = t - self.cfg.estimate_age_s              # when the camera saw it
        if self.state == 'DRIVING' and self.est is not None:
            tp, op, hp, _ = self.est
            predicted = hp - self.turned(tp, tc) if self.gyro_ok(t) else hp
            if (abs(offset - op) > self.cfg.jump_offset_m
                    or abs(math.degrees(heading - predicted)) > self.cfg.jump_heading_deg):
                self.rejected += 1
                return                                # not believed: the lost timer keeps running
        self.est = (tc, offset, heading, sides)
        self.estimate = (offset, heading_deg)
        self.last_valid_t = t
        if sides == 2:
            self.both_t = t

    def row_in_view(self, t):
        return self.both_t is not None and t - self.both_t <= self.cfg.lost_s

    def go(self, t):
        """Operator asks to drive. Needs a fresh estimate from BOTH sides, roughly lined up."""
        if self.state == 'DRIVING':
            return False, 'already driving'
        if self.cfg.require_gyro and not self.gyro_ok(t):
            return False, 'no RealSense gyro data (/camera/camera/imu)'
        if not self.row_in_view(t) or self.est is None or self.est[3] != 2:
            return False, 'the row is not in view: both sides must be visible'
        if abs(math.degrees(self.est[2])) > 15:
            return False, f'turned {math.degrees(self.est[2]):+.0f} deg from the row: point it along the row'
        if abs(self.est[1]) > 0.6 * self.cfg.max_offset_m:
            return False, f'{self.est[1]:+.2f} m from the centre: put it nearer the middle'
        self.state, self.reason = 'DRIVING', ''
        self.started_t, self.saturated_since, self.wrong_since = t, None, None
        self.rejected, self.steer = 0, 0.0
        self.sent.clear()
        return True, 'driving'

    def stop(self, reason):
        if self.state == 'DRIVING':
            self.state = 'STOPPED'
        self.reason = reason

    # ---------------------------------------------------------------- output
    def steer_limits(self):
        """(most right, most left) the firmware limits leave: not the same when off the middle."""
        c = self.cfg
        up, down = (c.steer_max_us - c.centre_us) / c.steer_range_us, (c.centre_us - STEER_MIN_US) / c.steer_range_us
        right, left = (up, down) if c.steer_direction < 0 else (down, up)
        return -min(1.0, right), min(1.0, left)

    def steer_us(self):
        us = self.cfg.centre_us + self.cfg.steer_direction * self.cfg.steer_range_us * self.steer
        return int(round(max(STEER_MIN_US, min(self.cfg.steer_max_us, us))))

    def _steer(self, t):
        """Steering for now: the last estimate, brought up to date with the gyro."""
        c = self.cfg
        tc, offset, heading, _ = self.est
        turned = self.turned(tc, t) if self.gyro_ok(t) else 0.0
        heading_now = heading - turned                # turning left makes the row run further right
        offset_now = offset + 0.8 * math.sin(heading - turned / 2) * min(t - tc, 0.5)
        if self.gyro_ok(t) and t - self.started_t > 1.0:
            want = self.yaw_rate / (c.yaw_gain * c.steer_range_us) - self.sent_at(t - c.steer_delay_s)
            self.trim += 0.025 * (max(-0.25, min(0.25, want)) - self.trim)   # ~2 s at 20 Hz
        low, high = self.steer_limits()
        return max(low, min(high, c.k_offset * offset_now + c.k_heading * heading_now - self.trim))

    def tick(self, t):
        """Called at the command rate. Returns (throttle_us, steer_us) while driving, else None.
        Every failsafe below ends the run; the operator must press g again."""
        if self.state != 'DRIVING':
            return None
        c = self.cfg

        def halt(reason):
            self.stop(reason)
            return None
        if self.last_state_t is None or t - self.last_state_t > c.stale_s:
            return halt(f'no data from the row follower for {c.stale_s:g} s (camera or follower stopped)')
        if self.last_valid_t is None or t - self.last_valid_t > c.lost_s:
            return halt(f'row lost: no believable estimate for {c.lost_s:g} s ({self.rejected} rejected)')
        if self.both_t is None or t - self.both_t > c.one_side_s:
            return halt(f'only one side seen for {c.one_side_s:g} s')
        if c.require_gyro and not self.gyro_ok(t):
            return halt('RealSense gyro data stopped')
        heading = math.degrees(self.est[2])
        if abs(heading) > c.max_heading_deg:
            return halt(f'turned {heading:+.0f} deg from the row')
        if abs(self.est[1]) > c.max_offset_m:
            return halt(f'{self.est[1]:+.2f} m from the row centre')
        self.steer = self._steer(t)
        # steering asked for in the last steer_delay_s should show up in the gyro; if the robot
        # turns the other way the steering is reversed, jammed or it has hit something
        asked = self.sent_at(t - c.steer_delay_s)
        if self.gyro_ok(t) and abs(asked) > 0.15 and asked * self.yaw_rate < 0 and abs(self.yaw_rate) > math.radians(4):
            self.wrong_since = t if self.wrong_since is None else self.wrong_since
            if t - self.wrong_since > c.wrong_way_s:
                return halt('the gyro shows it turning AGAINST the steering (steering reversed or jammed?)')
        else:
            self.wrong_since = None
        low, high = self.steer_limits()
        if self.steer <= low + 0.01 or self.steer >= high - 0.01:
            self.saturated_since = t if self.saturated_since is None else self.saturated_since
            if t - self.saturated_since > c.saturation_s:
                return halt(f'steering at full lock for {c.saturation_s:g} s')
        else:
            self.saturated_since = None
        if t - self.started_t > c.max_run_s:
            return halt(f'run time limit ({c.max_run_s:g} s)')
        self.sent.append((t, self.steer))
        return c.throttle_us, self.steer_us()
