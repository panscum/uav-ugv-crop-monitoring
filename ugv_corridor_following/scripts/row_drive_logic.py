"""Decision logic for row_drive.py: when to drive, how to steer, when to stop. No ROS, no serial.

Kept separate so every failsafe can be tested without the car.
"""
from dataclasses import dataclass
from typing import Optional

CENTRE_US = 1700           # steering centre (firmware)
STEER_MIN_US = 1400        # firmware limits while driving
STEER_MAX_US = 1900
STOP_US = 1500             # throttle: stop / neutral


@dataclass
class Config:
    throttle_us: int = 1560          # forward throttle while driving (firmware V5 allows 1550-1560)
    steer_range_us: int = 200        # full steering = centre +- this
    steer_direction: int = 1         # +1 if a larger pulse turns LEFT, -1 if it turns right
    max_angular: float = 1.0         # follower's max_angular: angular / max_angular = -1..+1
    max_run_s: float = 60.0          # stop after this long, whatever happens
    stale_s: float = 1.0             # stop if the follower sends nothing for this long
    lost_s: float = 1.0              # stop if the row hasn't been seen (valid estimate) for this long
    saturation_s: float = 3.0        # stop if steering stays at full lock for this long


class RowDrive:
    """State machine: IDLE -> (go) -> DRIVING -> (any failsafe or stop) -> STOPPED -> (go) ..."""

    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.state = 'IDLE'
        self.reason = 'press g to drive'
        self.last_state_t: Optional[float] = None
        self.last_valid_t: Optional[float] = None
        self.steer = 0.0                   # -1 (full right) .. +1 (full left)
        self.estimate = None               # (offset m, heading deg) of the last valid estimate
        self.started_t = 0.0
        self.saturated_since: Optional[float] = None

    # ---------------------------------------------------------------- inputs
    def on_state(self, t, valid, angular, offset=None, heading_deg=None):
        """One /corridor/state message: valid flag and steering (rad/s, + = left)."""
        self.last_state_t = t
        if valid and angular == angular:   # not NaN
            self.last_valid_t = t
            self.steer = max(-1.0, min(1.0, angular / self.cfg.max_angular))
            self.estimate = (offset, heading_deg)

    def go(self, t):
        """Operator asks to drive. Only allowed with a fresh, valid row estimate."""
        if self.state == 'DRIVING':
            return False, 'already driving'
        if self.last_valid_t is None or t - self.last_valid_t > self.cfg.lost_s:
            return False, 'no row in view: the follower has no valid estimate'
        self.state, self.reason = 'DRIVING', ''
        self.started_t, self.saturated_since = t, None
        return True, 'driving'

    def stop(self, reason):
        if self.state == 'DRIVING':
            self.state = 'STOPPED'
        self.reason = reason

    # ---------------------------------------------------------------- output
    def steer_us(self):
        us = CENTRE_US + self.cfg.steer_direction * self.cfg.steer_range_us * self.steer
        return int(round(max(STEER_MIN_US, min(STEER_MAX_US, us))))

    def tick(self, t):
        """Called at the command rate. Returns (throttle_us, steer_us) while driving, else None.
        Every failsafe below ends the run; the operator must press g again."""
        if self.state != 'DRIVING':
            return None
        c = self.cfg
        if self.last_state_t is None or t - self.last_state_t > c.stale_s:
            self.stop(f'no data from the row follower for {c.stale_s:g} s (camera or follower stopped)')
            return None
        if self.last_valid_t is None or t - self.last_valid_t > c.lost_s:
            self.stop(f'row lost: no valid estimate for {c.lost_s:g} s')
            return None
        if abs(self.steer) >= 0.99:
            self.saturated_since = t if self.saturated_since is None else self.saturated_since
            if t - self.saturated_since > c.saturation_s:
                self.stop(f'steering at full lock for {c.saturation_s:g} s')
                return None
        else:
            self.saturated_since = None
        if t - self.started_t > c.max_run_s:
            self.stop(f'run time limit ({c.max_run_s:g} s)')
            return None
        return c.throttle_us, self.steer_us()
