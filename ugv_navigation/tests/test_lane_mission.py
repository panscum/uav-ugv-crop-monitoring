#!/usr/bin/env python3
"""
Closed-loop simulation of lane_mission_core.py: lanes, lane ends and U-turns, no robot needed.

A simulated car (steering lag, a turning radius, a steering trim error) drives a simulated
field of crop beds and straw lanes. The simulated row follower sees the TRUE furrows; the map
the mission uses is deliberately a little wrong (lanes shifted, ends off), the camera odometry
has a scale error and noise. Checks: every lane is driven, the car stays in the furrows, it
never drives onto a bed, and with a turn too wide for the lane spacing it stops at the lane
mouth instead of driving onto a bed.

    python3 tests/test_lane_mission.py
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ugv_corridor_following', 'scripts'))
import lane_mission_core as M                     # noqa: E402
from row_drive_logic import Config, RowDrive      # noqa: E402

results = []


def check(name, cond, detail=''):
    print('%-50s %s  %s' % (name, 'PASS' if cond else 'FAIL', detail))
    results.append(cond)


BEARING = math.radians(30.0)
U, LFT = M.unit(BEARING), M.left_of(BEARING)
BED_W, LANE_W, LENGTH = 1.15, 0.5, 18.0
N_LANES = 6
ORIGIN = np.array([3.0, -2.0])


def true_lanes():
    """Lane centre lines (start, end) in the real field, lanes numbered across to the left."""
    out = []
    for k in range(N_LANES):
        c = ORIGIN + LFT * (k * (BED_W + LANE_W))
        out.append((c, c + U * LENGTH))
    return out


def map_lanes(shift=0.0, end_err=0.0, rng=None):
    """What the drone's map says (lane dicts as in map.json), with errors."""
    lanes = []
    for k, (a, b) in enumerate(true_lanes()):
        e = rng.normal(0, end_err, 2) if rng is not None else (0, 0)
        a2, b2 = a + LFT * shift + U * e[0], b + LFT * shift + U * e[1]
        flip = k % 2 == 1                          # map ends come in either order
        lanes.append(dict(id=10 + k, priority_rank=N_LANES - k, beds=[], width_m=LANE_W,
                          end_a_ne=list(b2 if flip else a2), end_b_ne=list(a2 if flip else b2),
                          length_m=float(np.linalg.norm(b2 - a2))))
    return lanes


def on_bed(p):
    """Is this point on a crop bed (between two lanes, along the beds)?"""
    a = (p - ORIGIN) @ U
    lat = (p - ORIGIN) @ LFT
    if a < 0 or a > LENGTH:
        return False
    k = lat / (BED_W + LANE_W)
    frac = (k - math.floor(k)) * (BED_W + LANE_W)
    return LANE_W / 2 < frac < LANE_W / 2 + BED_W and -0.5 < k < N_LANES - 1


def follower(p, h, rng):
    """Simulated row follower: (valid, offset, heading_deg, left, right) from the true field."""
    for a, b in true_lanes():
        d = b - a
        for start, bearing in ((a, M.bearing_of(d)), (b, M.bearing_of(-d))):
            along = (p - start) @ M.unit(bearing)
            across = (p - start) @ M.left_of(bearing)
            herr = M.wrap(h - bearing)
            if -1.0 < along < LENGTH - 0.6 and abs(across) < 0.4 and abs(herr) < math.radians(22):
                off = -across + rng.normal(0, 0.02)
                hd = math.degrees(herr) + rng.normal(0, 1.0)
                return True, off, hd, LANE_W / 2 + off, LANE_W / 2 - off
    return False, float('nan'), float('nan'), float('nan'), float('nan')


def simulate(lanes, start_lane_key='L6', radius=0.7, odo_scale=1.03, trim=0.05, count=0, skip=1,
             seed=0, t_max=300.0, stall_at=None, drop=0.0, silent=0.0):
    rng = np.random.default_rng(seed)
    cfg = Config(centre_us=1770, k_offset=1.0, k_heading=2.5, max_offset_m=0.25, max_heading_deg=18.0,
                 one_side_s=1.0, max_run_s=3.0, jump_offset_m=0.15)
    rd = RowDrive(cfg)
    start = M.find_lane(lanes, start_lane_key)
    entry = 'a' if np.linalg.norm(np.array(start['end_a_ne']) - ORIGIN) < 2 else 'b'
    runs = M.plan_lanes(lanes, start, entry, count=count, skip=skip)
    mission = M.Mission(runs, rd, start_along=0.5,
                        map_state=lambda n, e: 'crop' if on_bed(np.array([n, e])) else 'free')
    a0, b0 = true_lanes()[0]
    p = a0 + U * 0.5
    h = BEARING
    steer_act = 0.0
    t, dt = 0.0, 0.01
    last_odo, last_state, last_cmd = 0.0, 0.0, -1.0
    odo_acc = np.zeros(3)
    drop_until = silent_until = -1.0
    frames = np.zeros((2, 2))                  # [turning?][gave a movement?]
    worst_heading, worst_pos = 0.0, 0.0
    cmd = None
    worst_in_lane, bed_hits, path = 0.0, 0, []
    worst_at = bed_first = None
    started = False
    # let the gyro settle, then press g
    while t < t_max:
        moving = cmd is not None
        v = 1.0 if moving and (stall_at is None or t < stall_at) else 0.0
        target = (rd.steer if moving else 0.0) + trim
        steer_act += (target - steer_act) * min(1.0, dt / 0.25)       # steering lag
        rate = v * steer_act / radius                                 # + = left
        dyaw = rate * dt
        mid = h - dyaw / 2
        step = np.array([v * dt, 0.0])
        p = p + step[0] * M.unit(mid)
        h = M.wrap(h - dyaw)
        odo_acc += [step[0] * odo_scale, 0.0, dyaw]
        t += dt
        mission.on_gyro(t, rate + rng.normal(0, 0.01))
        if t - last_odo >= 1 / 15:
            last_odo = t
            # dropouts as on 29 Nov: bursts of frames that give nothing (a frame after one does not
            # include what it missed), more often while turning; or no frames at all for a while
            if t > drop_until and rng.random() < drop * (2.0 if abs(rate) > 0.4 else 1.0):
                drop_until = t + rng.uniform(0.05, 0.28)
            if silent and t > silent_until + 4.0 and rng.random() < 0.02:
                silent_until = t + silent
            if t > silent_until:
                ok = t > drop_until
                frames[int(abs(rate) > 0.4), int(ok)] += 1
                mission.on_odom(t, ok, (odo_acc[0] + rng.normal(0, 0.003)) * ok, rng.normal(0, 0.003) * ok, odo_acc[2] * ok)
                odo_acc[:] = 0
        if t - last_state >= 1 / 15:
            last_state = t
            mission.on_state(t, *follower(p, h, rng))
        if t - last_cmd >= 0.05:
            last_cmd = t
            if not started and t > 1.0:
                ok, msg = mission.go(t)
                started = ok
                if not ok:
                    return mission, dict(error='did not start: ' + msg)
            cmd = mission.tick(t) if started else None
            if mission.phase in ('DONE', 'STOPPED'):
                break
        if mission.phase in ('TURN1', 'CROSS', 'TURN2', 'ENTER'):
            worst_heading = max(worst_heading, abs(math.degrees(M.wrap(mission.loc.h - h))))
            worst_pos = max(worst_pos, float(np.linalg.norm(mission.loc.p - p)))
        if mission.phase == 'IN_LANE':
            valid, off, *_ = follower(p, h, rng)
            if valid and mission.run.along(mission.loc.p) > 0.3:      # between the beds
                if abs(off) > worst_in_lane:
                    worst_at = (round(t, 2), round(mission.run.along(mission.loc.p), 2), mission.run.name)
                worst_in_lane = max(worst_in_lane, abs(off))
        if on_bed(p):
            bed_hits += 1
            if bed_hits == 1:
                bed_first = (round(t, 2), mission.phase, round(float((p - ORIGIN) @ U), 2), round(float((p - ORIGIN) @ LFT), 2))
        path.append(p.copy())
    return mission, dict(bed_first=bed_first, worst_at=worst_at, worst_in_lane=worst_in_lane, worst_heading=worst_heading, worst_pos=worst_pos, frames=frames, bed_s=bed_hits * dt, t=t, runs=runs, path=np.array(path))


def lanes_done(mission):
    return sum(1 for _, e in mission.events if e.startswith('lane end'))


# 1. perfect map, 4 lanes
lanes = map_lanes()
m, r = simulate(lanes, count=4)
check('4 lanes, exact map: finished', m.phase == 'DONE', '%s: %s' % (m.phase, m.reason))
check('4 lanes, exact map: every lane driven', lanes_done(m) == 4, '%d lane ends' % lanes_done(m))
check('4 lanes, exact map: stayed in the furrow', r.get('worst_in_lane', 9) < 0.2, '%.2f m worst' % r.get('worst_in_lane', 9))
check('4 lanes, exact map: never on a bed', r.get('bed_s', 9) == 0, '%.2f s on beds' % r.get('bed_s', 9))

# 2. map 15 cm off sideways, lane ends +-0.4 m, odometry 5 % long, all 6 lanes
m, r = simulate(map_lanes(shift=0.15, end_err=0.4, rng=np.random.default_rng(5)), odo_scale=1.05, seed=2)
check('6 lanes, map off 15 cm + odometry 5 %: finished', m.phase == 'DONE', '%s: %s' % (m.phase, m.reason))
check('6 lanes, map off: every lane driven', lanes_done(m) == 6, '%d lane ends' % lanes_done(m))
check('6 lanes, map off: stayed in the furrow', r.get('worst_in_lane', 9) < 0.2, '%.2f m worst' % r.get('worst_in_lane', 9))
check('6 lanes, map off: never on a bed', r.get('bed_s', 9) == 0, '%.2f s on beds' % r.get('bed_s', 9))

# 3. every other lane (--skip 2)
m, r = simulate(map_lanes(), skip=2, seed=3)
names = [x.name for x in r['runs']]
check('--skip 2: plan is every other lane', names == ['L6', 'L4', 'L2'], str(names))
check('--skip 2: finished, never on a bed', m.phase == 'DONE' and r['bed_s'] == 0, '%s, %.2f s on beds' % (m.phase, r['bed_s']))

# 4. a car that can't turn tightly enough for the next lane: must stop, not drive onto a bed
m, r = simulate(map_lanes(), radius=1.3, count=3, seed=4)
check('turn too wide: stops before the next lane', m.phase == 'STOPPED' and ('too wide' in m.reason or 'lined up' in m.reason)
      and lanes_done(m) == 1, m.reason)
check('turn too wide: never on a bed', r['bed_s'] == 0, '%.2f s on beds' % r['bed_s'])

# 5. the furrow lost in the middle of a lane is a stop, not a turn
lanes = map_lanes()
saved = follower


def gappy(p, h, rng):
    if 6.0 < (p - ORIGIN) @ U < 7.0:
        return False, float('nan'), float('nan'), float('nan'), float('nan')
    return saved(p, h, rng)


follower = gappy
m, r = simulate(lanes, count=2, seed=5)
follower = saved
check('furrow lost mid-lane: stops (no turn)', m.phase == 'STOPPED' and lanes_done(m) == 0, m.reason)

# 6. stuck in thick straw: the odometry sees no movement -> stop
m, r = simulate(map_lanes(), count=2, seed=6, stall_at=8.0)
check('stalled in straw: stops', m.phase == 'STOPPED' and 'stalled' in m.reason, m.reason)

# 6b. the odometry dropping out for moments (29 Nov: 23-30 % of frames), mostly while turning
runs_d = [simulate(map_lanes(), count=4, seed=20 + k, odo_scale=1.0, drop=0.10) for k in range(10)]
done = sum(m.phase == 'DONE' for m, _ in runs_d)
fr = sum(r['frames'] for _, r in runs_d)
lost = fr[:, 0] / fr.sum(1)
check('odometry dropouts: 4 lanes finished', done >= 9, '%d of 10, %.0f %% of frames lost driving, %.0f %% turning %s' % (
    done, 100 * lost[0], 100 * lost[1], [m.reason for m, _ in runs_d if m.phase != 'DONE'][:2]))
check('odometry dropouts: never on a bed', all(r['bed_s'] == 0 for _, r in runs_d),
      '%.2f s on beds' % max(r['bed_s'] for _, r in runs_d))
wh = max(r['worst_heading'] for _, r in runs_d)
check('odometry dropouts: heading kept in the turns', wh < 12, '%.0f deg worst' % wh)
m, r = simulate(map_lanes(), count=4, seed=40, odo_scale=1.0, silent=0.45)
check('no odometry frames for 0.45 s at a time: finished', m.phase == 'DONE' and r['bed_s'] == 0,
      '%s: %s, heading %.0f deg off at worst' % (m.phase, m.reason, r['worst_heading']))
# each piece counted once: turn 90 deg and drive 1 m with every third frame giving nothing
runs = M.plan_lanes(map_lanes(), M.find_lane(map_lanes(), 'L6'), 'a', count=2)
m = M.Mission(runs, RowDrive(Config(max_run_s=1e6)))
m.phase = 'TURN1'
h0, d0 = m.loc.h, m.loc.distance
for i in range(1, 91):
    for k in range(10):
        m.on_gyro((i - 1) / 15 + k / 150, math.radians(90) / 6.0)
    m.on_odom(i / 15, i % 3 > 0, (i % 3 > 0) / 90, 0.0, (i % 3 > 0) * math.radians(1))
check('dropouts: the turn is counted once', abs(abs(math.degrees(M.wrap(m.loc.h - h0))) - 90) < 2,
      '%.1f deg of 90' % abs(math.degrees(M.wrap(m.loc.h - h0))))
check('dropouts: the distance is counted once', abs(m.loc.distance - d0 - 1.0) < 0.05, '%.2f m of 1' % (m.loc.distance - d0))

# 7. climbing a bed (tilt) in a lane -> stop
lanes = map_lanes()
runs = M.plan_lanes(lanes, M.find_lane(lanes, 'L6'), 'a', count=2)
m = M.Mission(runs, RowDrive(Config(max_run_s=1e6)))
for i in range(100):
    m.on_gyro(i * 0.01, 0.0)
m.on_odom(1.0, True, 0.0, 0.0, 0.0)
m.on_state(1.0, True, 0.0, 0.0, 0.25, 0.25)
ok, msg = m.go(1.0)
tick_t = 1.0
for i in range(1, 30):
    tick_t = 1.0 + 0.05 * i
    m.on_gyro(tick_t, 0.0)
    m.on_odom(tick_t, True, 0.05, 0.0, 0.0)
    m.on_state(tick_t, True, 0.0, 0.0, 0.25, 0.25)
    m.on_tilt(tick_t, 16.0 if i > 10 else 2.0)
    m.tick(tick_t)
check('tilted over 12 deg in a lane: stops', ok and m.phase == 'STOPPED' and 'tilted' in m.reason, m.reason)

# 8. no camera odometry: refuses to start
rd = RowDrive(Config())
lanes = map_lanes()
runs = M.plan_lanes(lanes, M.find_lane(lanes, 'L6'), 'a', count=2)
m = M.Mission(runs, rd)
for i in range(100):
    m.on_gyro(i * 0.01, 0.0)
m.on_state(1.0, True, 0.0, 0.0, 0.25, 0.25)
ok, msg = m.go(1.0)
check('no camera odometry: refuses to start', not ok and 'odometry' in msg, msg)

print('ALL PASSED' if all(results) else 'SOME FAILED')
sys.exit(0 if all(results) else 1)
