#!/usr/bin/env python3
"""Check row_drive_logic.py: steering mapping and every failsafe. No ROS, car or ESP needed.
  python3 tests/test_row_drive.py
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from row_drive_logic import Config, RowDrive  # noqa: E402


def driving(cfg=None, t=0.0):
    d = RowDrive(cfg or Config())
    d.on_state(t, True, 0.0, 0.0, 0.0)
    ok, _ = d.go(t)
    assert ok
    return d


def main():
    # refuses to start without the row in view
    d = RowDrive(Config())
    assert d.go(0.0)[0] is False and d.tick(0.0) is None
    d.on_state(0.0, False, float('nan'))
    assert d.go(0.1)[0] is False
    print('OK: will not start without a valid row estimate')

    # steering mapping: + = left; centre 1700 +- 200; clipped; direction flip
    d = driving()
    for angular, us in ((0.0, 1700), (0.5, 1800), (-0.5, 1600), (3.0, 1900), (-3.0, 1500)):
        d.on_state(0.1, True, angular, 0.0, 0.0)
        assert d.tick(0.1) == (1560, us), (angular, d.tick(0.1))
    d = driving(Config(steer_direction=-1))
    d.on_state(0.1, True, 0.5)
    assert d.tick(0.1) == (1560, 1600)
    print('OK: steering 1700 +- 200 us from the follower, clipped, direction can be flipped')

    # each failsafe stops the run and needs g again
    d = driving()
    assert d.tick(0.9) is not None and d.tick(1.1) is None and d.state == 'STOPPED' and 'no data' in d.reason
    d = driving()
    for t in (0.3, 0.6, 0.9, 1.2):
        d.on_state(t, False, float('nan'))       # follower alive, row not found
    assert d.tick(1.2) is None and 'row lost' in d.reason
    d = driving()
    t = 0.0
    while t < 4.0:
        t += 0.2
        d.on_state(t, True, 5.0)                  # full left lock the whole time
        cmd = d.tick(t)
        if cmd is None:
            break
    assert 3.0 < t <= 3.4 and 'full lock' in d.reason, (t, d.reason)
    d = driving(Config(max_run_s=5.0))
    t = 0.0
    while d.tick(t) is not None:
        t += 0.1
        d.on_state(t, True, 0.1)
    assert 5.0 <= t <= 5.2 and 'time limit' in d.reason, (t, d.reason)
    d = driving()
    d.stop('stopped by key press')
    assert d.tick(0.1) is None and d.state == 'STOPPED'
    d.on_state(0.2, True, 0.0)
    assert d.go(0.2)[0] and d.tick(0.3) is not None
    print('OK: stale follower, lost row, full lock, time limit and key press each stop the car; g restarts')


if __name__ == '__main__':
    main()
