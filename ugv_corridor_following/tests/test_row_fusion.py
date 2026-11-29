#!/usr/bin/env python3
"""Check the merged depth + colour follower on simulated fields (tests/field_sim.py). No ROS.
  python3 tests/test_row_fusion.py            # full table
"""
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'scripts'), HERE]
from field_sim import scene  # noqa: E402
from row_fusion_core import FusionParams, excess_green, find_furrow  # noqa: E402


def run(n, rng, robot=True, prm=None, **kw):
    """n frames. Returns share valid, offset errors, heading errors, notes, sources."""
    prm = prm or FusionParams()
    oe, he, notes, src, ms = [], [], [], [], []
    for _ in range(n):
        off, yaw = (rng.uniform(-0.1, 0.1), rng.uniform(-8, 8)) if robot else (0.0, 0.0)
        pc, col, has, up = scene(rng, off=off, yaw=yaw, **kw)
        gr = excess_green(col)
        up = up + rng.normal(0, 0.01, 3)
        up /= np.linalg.norm(up)
        t = time.perf_counter()
        f = find_furrow(pc, gr, has, up, prm, rng)
        ms.append(1000 * (time.perf_counter() - t))
        if f.valid:
            oe.append(f.offset + off)
            he.append(math.degrees(f.heading) + yaw)
            src.append(f.source)
        else:
            notes.append(f.note)
    return len(oe) / n, np.array(oe), np.array(he), notes, src, np.median(ms)


def main():
    rng = np.random.default_rng(4)
    good = [('typical (6 cm lower, straw in furrow)', {}), ('straw level with the beds', dict(drop=0.02, straw=0.04)),
            ('narrow furrow 30 cm', dict(width=0.30)), ('wide furrow 55 cm', dict(width=0.55)),
            ('a lot of straw on the beds', dict(spill=0.30, bare=0.35)), ('sun washing out the right', dict(sun=0.8)),
            ('dull colours (half saturation)', dict(dull=0.5)), ('sloping ground 4 deg', dict(slope=0.07)),
            ('tall crop 25 cm', dict(plant=0.25)), ('camera at 45 cm, 22 deg', dict(cam=0.45, pitch=22))]
    print(f'{"field":38s} valid  offset rms/max cm  heading rms/max deg  source')
    for name, kw in good:
        v, o, h, notes, src, ms = run(16, rng, prm=FusionParams(camera_height=kw.get('cam', 0.17)), **kw)
        print(f'{name:38s} {100 * v:4.0f}%  {100 * np.sqrt((o**2).mean()) if len(o) else 0:5.1f} /{100 * np.abs(o).max() if len(o) else 0:5.1f}'
              f'    {np.sqrt((h**2).mean()) if len(h) else 0:5.1f} /{np.abs(h).max() if len(h) else 0:5.1f}'
              f'  bias {100 * o.mean() if len(o) else 0:+.1f} cm  {" ".join(f"{s}:{src.count(s)}" for s in sorted(set(src)))}  {ms:.0f} ms  {notes[:1]}', flush=True)
        if name.startswith(('typical', 'camera at')):
            assert v >= 0.85 and np.abs(o).max() < 0.13 and np.abs(h).max() < 7, (name, v, o, h)
    print('must be refused (no furrow, or not safe):')
    bad = 0
    for name, kw in [('all green', dict(kind='green')), ('all straw', dict(kind='straw')), ('plain floor', dict(kind='plain')),
                     ('a person in the row at 0.9 m', dict(person=0.9)), ('a person at 0.6 m', dict(person=0.6)),
                     ('a person at 1.2 m', dict(person=1.2)), ('a person at 0.9 m, camera 45 cm', dict(person=0.9, cam=0.45, pitch=22))]:
        v, _, _, notes, _, _ = run(16, rng, prm=FusionParams(camera_height=kw.get('cam', 0.17)), **kw)
        print(f'   {name:34s} accepted {100 * v:3.0f}%   {max(set(notes), key=notes.count) if notes else ""}', flush=True)
        bad += v > 0.1
    assert not bad, 'accepted a scene it must refuse'
    print('OK')


if __name__ == '__main__':
    main()
