#!/usr/bin/env python3
"""Check row_drive_logic.py: steering, every failsafe, and closed-loop driving of a simulated
car with the response measured in the 29 Nov 2026 test drive. No ROS, car or ESP needed.
  python3 tests/test_row_drive.py
"""
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from row_drive_logic import Config, RowDrive  # noqa: E402

NAN = float('nan')


def feed(d, t, offset=0.0, heading=0.0, yaw=0.0, left=1.0, right=1.0, valid=True, dt=0.05):
    for k in range(10):
        d.on_gyro(t - dt + dt * (k + 1) / 10, yaw)
    d.on_state(t, valid, offset, heading, left, right)


def driving(cfg=None, **kw):
    d = RowDrive(cfg or Config())
    for k in range(10):
        feed(d, k * 0.05, **kw)
    ok, msg = d.go(0.45)
    assert ok, msg
    return d


def run(d, seconds=5.0, t0=0.45, **kw):
    """Feed constant input until it stops. Returns (time driven, reason)."""
    t = t0
    while t < t0 + seconds:
        t += 0.05
        feed(d, t, **kw)
        if d.tick(t) is None:
            return t - t0, d.reason
    return None, 'still driving'


def simulate(car_sign=-1, speed=1.2, delay=0.45, trim_us=0, y=0.3, th=0.1, seconds=9.0, hz=15, seed=0, cfg=None):
    """Car: yaw rate = 0.56 * speed * (response to the pulse, delayed). Returns the driver and |y| history."""
    rng = random.Random(seed)
    d = RowDrive(cfg or Config(max_run_s=60))
    dt, t, pulses, w, nxt, hist, ys = 0.005, 0.0, [], 0.0, 0.0, [], []
    tick = 0.0
    while t < seconds + 1.0:
        t += dt
        go = d.state == 'DRIVING'
        pulse = pulses[-int(delay / dt)] if len(pulses) > int(delay / dt) else None
        w = 0.0 if pulse is None or not go else 0.56 * speed * car_sign * (pulse - 1728 - trim_us) / 200
        th += w * dt
        y += (speed if go else 0.0) * math.sin(th) * dt
        hist.append((y, th))
        d.on_gyro(t, w + rng.gauss(0, 0.02))
        if t >= nxt and len(hist) > 40:
            nxt = t + 1 / hz
            yo, to = hist[-int(0.15 / dt)]
            d.on_state(t, True, -yo + rng.gauss(0, .015), math.degrees(-to) + rng.gauss(0, 1), 1.1 - yo, 1.1 + yo)
        if t > 0.8 and d.state == 'IDLE':
            ok, msg = d.go(t)
            assert ok, msg
        if t >= tick:
            tick = t + 0.05
            cmd = d.tick(t)
            if d.state == 'STOPPED':
                break
            last = cmd[1] if cmd else 1700
        pulses.append(last)
        ys.append(abs(y))
    return d, ys


def main():
    # starting
    d = RowDrive(Config())
    assert not d.go(0.0)[0] and d.tick(0.0) is None
    for bad, word in ((dict(right=NAN), 'both sides'), (dict(heading=20.0), 'turned'), (dict(offset=0.8), 'centre')):
        d = RowDrive(Config())
        for k in range(10):
            feed(d, k * 0.05, **bad)
        ok, msg = d.go(0.45)
        assert not ok and word in msg, (bad, msg)
    d = RowDrive(Config())
    d.on_state(0.0, True, 0.0, 0.0, 1.0, 1.0)
    assert 'gyro' in d.go(0.1)[1]
    print('OK: starts only with both sides in view, roughly lined up and centred, and the gyro running')

    # direction: this car's larger pulse turns right
    d = driving(offset=0.3)
    us = d.tick(0.46)[1]
    assert us < 1750, 'row centre to the left -> steer left -> smaller pulse'
    d = driving(offset=-0.3)
    assert d.tick(0.46)[1] > 1750
    for off in (3.0, -3.0):                         # the firmware limits cut it off, and that counts as full lock
        d = driving(Config(max_offset_m=9))
        d.est = (0.4, off, 0.0, 2)
        us = d.tick(0.46)[1]
        assert us == (1500 if off > 0 else 2000), (off, us)
        assert d.saturated_since is not None
    d = driving(Config(max_offset_m=9, steer_max_us=1900))      # older V5 board
    d.est = (0.4, -3.0, 0.0, 2)
    assert d.tick(0.46)[1] == 1900
    print('OK: centre to the left gives a smaller pulse (left), to the right a larger one')

    # failsafes
    for kw, word, limit in ((dict(valid=False), 'row lost', 0.7), (dict(right=NAN), 'only one side', 1.6),
                            (dict(heading=10.0, offset=1.2), 'row lost', 0.7)):
        s, why = run(driving(), **kw)
        assert s is not None and s <= limit and word in why, (kw, s, why)
    d = driving()
    t = 0.45
    while d.tick(t) is not None:                   # gyro alive, follower silent
        t += 0.05
        d.on_gyro(t, 0.0)
    assert 'no data' in d.reason and t < 1.2, (t, d.reason)
    s, why = run(driving(Config(jump_offset_m=9, jump_heading_deg=90)), heading=30.0)
    assert 'turned' in why, why
    s, why = run(driving(Config(jump_offset_m=9)), offset=1.3)
    assert 'from the row centre' in why, why
    s, why = run(driving(Config(jump_offset_m=9, max_offset_m=9, k_offset=3)), offset=2.0)
    assert 'full lock' in why, why
    s, why = run(driving(Config(max_run_s=2)))
    assert 'time limit' in why and s <= 2.1, (s, why)
    d = driving()
    t = 0.45
    for _ in range(30):                            # follower alive, gyro silent
        t += 0.05
        d.on_state(t, True, 0.0, 0.0, 1.0, 1.0)
        if d.tick(t) is None:
            break
    assert 'gyro' in d.reason, d.reason
    d = driving()
    d.stop('stopped by key press')
    assert d.tick(0.5) is None and d.state == 'STOPPED'
    print('OK: lost row, jump, one side, silence, turned, off-centre, full lock, time, gyro loss and key all stop it')

    # closed loop with the measured car
    worst, stopped = 0.0, 0
    for speed in (0.5, 0.8, 1.2, 1.5):
        for delay in (0.35, 0.45, 0.55):
            for trim in (-30, 0, 30):
                for hz in (6, 15):
                    d, ys = simulate(speed=speed, delay=delay, trim_us=trim, hz=hz, y=0.25, th=0.08)
                    if speed > 1.2 and d.state == 'STOPPED':     # too fast for this delay: a safe stop is fine
                        stopped += 1
                        continue
                    assert d.state == 'DRIVING', (speed, delay, trim, hz, d.reason)
                    worst = max(worst, max(ys[-200:]))
    assert worst < 0.25, worst
    print(f'OK: 72 simulated drives (0.5-1.5 m/s, steering delay 0.35-0.55 s, trim +-30 us, 6 and 15 Hz): '
          f'worst final error {worst:.2f} m, {stopped} at 1.5 m/s ended by a safety stop')

    # the test drive's fault: steering the wrong way round must be caught quickly
    worst = 0.0
    for speed in (0.8, 1.2, 1.5):
        for y, th in ((0.0, 0.03), (0.2, 0.05), (-0.2, -0.05)):
            d, ys = simulate(car_sign=1, speed=speed, y=y, th=th)
            assert d.state == 'STOPPED', 'a reversed car must be stopped'
            worst = max(worst, max(ys))
            print(f'   reversed car at {speed} m/s from {y:+.1f} m: {d.reason[:62]} (reached {max(ys):.2f} m)')
    assert worst < 1.0, worst
    print('OK: a reversed car is stopped every time')


if __name__ == '__main__':
    main()
