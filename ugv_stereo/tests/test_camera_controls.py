#!/usr/bin/env python3
"""Check camera_controls.py against a simulated v4l2-ctl.

The fake camera behaves like the C920s on the Orange Pi: old control names,
manual values ignored while the matching auto mode is on, the newer camera
rounding exposure down to fixed steps, and the firmware switching back to
automatic exposure. No ROS, cameras or v4l2-ctl needed.
  python3 tests/test_camera_controls.py
"""
import os
import re
import sys
import types

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from camera_controls import (CameraSettings, V4L2Camera, desired_settings, next_exposure_gain,  # noqa: E402
                             next_gain)

EXPOSURE_STEPS = [3, 9, 19, 39, 78, 156, 312, 625, 1250, 2047]


class FakeC920:
    def __init__(self, rounds_exposure=False, late_rounding=False):
        self.rounds = rounds_exposure
        # Like the real C920s: a new gain or exposure reads back as requested at first,
        # then the firmware rounds it down by one a moment later (see tick()).
        self.late_rounding = late_rounding
        self.pending = {}
        self.c = dict(brightness=50, gain=0, white_balance_temperature_auto=1,
                      white_balance_temperature=4000, exposure_auto=3, exposure_absolute=250,
                      exposure_auto_priority=1, focus_absolute=0, focus_auto=1,
                      power_line_frequency=2)
        self.calls = 0

    def inactive(self, name):
        return ((name == 'exposure_absolute' and self.c['exposure_auto'] != 1)
                or (name == 'white_balance_temperature' and self.c['white_balance_temperature_auto'])
                or (name == 'focus_absolute' and self.c['focus_auto']))

    def run(self, cmd, capture_output=True, text=True):
        self.calls += 1
        args = cmd[3:]
        out, code = '', 0
        if args[0] == '-l':
            out = '\n'.join(f'{" " * 10}{k} 0x00980900 (int) : value={v}' for k, v in self.c.items())
        elif args[0] == '-C':
            out = '\n'.join(f'{k}: {self.c[k]}' for k in args[1].split(',') if k in self.c)
        elif args[0] == '-c':
            name, value = args[1].split('=')
            value = int(value)
            if name not in self.c:
                out, code = f'unknown control {name}', 1
            elif self.inactive(name):
                out, code = f'{name}: Invalid or incomplete multibyte or wide character\nVIDIOC_S_EXT_CTRLS: failed', 255
            else:
                if name == 'exposure_absolute' and self.rounds:
                    value = max(s for s in EXPOSURE_STEPS if s <= value)
                self.c[name] = value
                if self.late_rounding and name in ('gain', 'exposure_absolute') and value > 0:
                    self.pending[name] = value - 1
        return types.SimpleNamespace(returncode=code, stdout=out, stderr='')

    def firmware_reset(self):
        self.c['exposure_auto'] = 3

    def tick(self, seconds=None):
        """Time passes: the firmware applies its rounding."""
        self.c.update(self.pending)
        self.pending = {}


def test_apply_and_rounding():
    left, right = FakeC920(), FakeC920(rounds_exposure=True)
    sl = CameraSettings(V4L2Camera('/dev/cam_left', left.run), desired_settings(300, 100), settle=0)
    sr = CameraSettings(V4L2Camera('/dev/cam_right', right.run), desired_settings(300, 100), settle=0)
    assert sl.apply() == []
    assert left.c['exposure_auto'] == 1 and left.c['exposure_absolute'] == 300
    assert left.c['exposure_auto_priority'] == 0 and left.c['focus_auto'] == 0
    assert left.c['white_balance_temperature'] == 5000 and left.c['power_line_frequency'] == 1
    notes = sr.apply()
    assert any('exposure_absolute: requested 300, camera uses 156' in n for n in notes), notes
    assert sr.drifted() == [], 'a rounded value must not count as drift'
    print('OK: settings applied in order; rounded exposure reported, not treated as drift')


def test_reset_detected_and_fixed():
    cam = FakeC920()
    s = CameraSettings(V4L2Camera('/dev/cam_left', cam.run), desired_settings(300, 100), settle=0)
    s.apply()
    cam.firmware_reset()
    assert s.drifted() == ['exposure_auto']
    s.apply()
    assert cam.c['exposure_auto'] == 1 and s.drifted() == []
    print('OK: firmware reset to automatic exposure is detected and re-applied')


def test_new_control_names():
    cam = FakeC920()
    for old, new in [('exposure_auto', 'auto_exposure'), ('exposure_absolute', 'exposure_time_absolute'),
                     ('focus_auto', 'focus_automatic_continuous'),
                     ('white_balance_temperature_auto', 'white_balance_automatic')]:
        cam.c[new] = cam.c.pop(old)
    orig_inactive = cam.inactive
    cam.inactive = lambda n: (n == 'exposure_time_absolute' and cam.c['auto_exposure'] != 1) or \
        (n == 'white_balance_temperature' and cam.c['white_balance_automatic']) or \
        (n == 'focus_absolute' and cam.c['focus_automatic_continuous'])
    s = CameraSettings(V4L2Camera('/dev/x', cam.run), desired_settings(300, 100), settle=0)
    assert s.apply() == []
    assert cam.c['auto_exposure'] == 1 and cam.c['exposure_time_absolute'] == 300
    cam.inactive = orig_inactive
    print('OK: newer kernel control names are handled')


def test_late_rounding_is_not_drift():
    # without waiting, the unrounded value is stored and the rounding looks like a reset
    cam = FakeC920(late_rounding=True)
    s = CameraSettings(V4L2Camera('/dev/cam_left', cam.run), desired_settings(300, 100), settle=0)
    s.apply()
    s.set_value('gain', 140)
    cam.tick()
    assert 'gain' in s.drifted(), s.drifted()
    # waiting for the value to settle stores what the camera really uses
    cam = FakeC920(late_rounding=True)
    s = CameraSettings(V4L2Camera('/dev/cam_left', cam.run), desired_settings(300, 100), sleep=cam.tick)
    s.apply()
    assert s.drifted() == [], s.drifted()
    assert s.set_value('gain', 140) == 139 and s.set_value('exposure_absolute', 78) == 77
    cam.tick()
    assert s.drifted() == [], s.drifted()
    print('OK: the firmware rounding a value a moment later is not mistaken for a reset')


def test_gain_matching_converges():
    # right camera brightness rises with gain; it starts much darker than the left
    left_mean = 120.0
    brightness = lambda gain: 40.0 * (1 + gain / 64)
    gain, steps = 0, 0
    while steps < 60:
        new = next_gain(gain, left_mean, brightness(gain))
        if new is None:
            break
        gain, steps = new, steps + 1
    final = brightness(gain)
    assert abs(final / left_mean - 1) < 0.06, (gain, final)
    assert next_gain(gain, left_mean, final) is None, 'must settle, not hunt'
    assert next_gain(100, 2.0, 1.0) is None, 'no change on near-black images'
    print(f'OK: gain matching settles in {steps} steps at gain {gain} '
          f'(right {final:.0f} vs left {left_mean:.0f})')


def test_auto_exposure():
    # brightness model: scene * exposure * (1 + gain / 64), saturating at 255
    def run(scene, exposure, gain, max_exposure=312, seconds=40):
        for t in range(seconds):
            m = min(255.0, scene * exposure * (1 + gain / 64))
            r = next_exposure_gain(exposure, gain, m, max_exposure=max_exposure, max_gain=192)
            if r is None:
                return exposure, gain, m, t
            exposure, gain = r
        raise AssertionError(f'did not settle (scene {scene})')
    for scene, label in [(0.6, 'overcast'), (0.9, 'sunlight'), (3.0, 'harsh sun')]:
        e, g, m, t = run(scene, 312, 100, max_exposure=78)
        assert 93 < m < 127 and e <= 78, (label, e, g, m)
        print(f'OK: auto exposure, {label:9s}: settles in {t:2d} s at exposure {e:2d}, gain {g:3d} (brightness {m:.0f})')
    # too dark for the exposure cap: stops at its limits (the node then warns)
    e, g, m, t = run(0.25, 39, 32, max_exposure=78)
    assert (e, g) == (78, 192) and m < 93, (e, g, m)
    print(f'OK: auto exposure, too dark : stops at its limits (exposure {e}, gain {g}, brightness {m:.0f})')
    # a cloud passes: must re-settle, and never oscillate
    e, g, seen = 39, 116, []
    for scene in [0.9] * 10 + [0.6] * 20 + [0.9] * 20:
        m = min(255.0, scene * e * (1 + g / 64))
        seen.append(m)
        r = next_exposure_gain(e, g, m, max_exposure=78, max_gain=192)
        if r:
            e, g = r
    assert 93 < seen[29] < 127 and 93 < seen[-1] < 127, seen
    print('OK: auto exposure re-settles when a cloud passes and when the sun returns')


if __name__ == '__main__':
    test_apply_and_rounding()
    test_reset_detected_and_fixed()
    test_new_control_names()
    test_late_rounding_is_not_drift()
    test_gain_matching_converges()
    test_auto_exposure()
