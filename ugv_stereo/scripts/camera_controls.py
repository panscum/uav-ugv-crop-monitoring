"""Camera control through v4l2-ctl: apply settings, detect resets, match gain.

Kept free of ROS so it can be tested with a simulated camera.

The C920s reset their controls (back to automatic exposure) when a program
opens them or starts streaming, and the two hardware revisions behave
differently: the newer one only accepts certain exposure values and rounds
others down. So settings are applied after streaming starts, read back to see
what each camera actually accepted, and re-checked periodically.
"""
import re
import subprocess

# Control names changed between kernel versions; try each spelling in turn.
ALIASES = {
    'focus_auto': ['focus_auto', 'focus_automatic_continuous'],
    'exposure_auto': ['exposure_auto', 'auto_exposure'],
    'exposure_absolute': ['exposure_absolute', 'exposure_time_absolute'],
    'exposure_auto_priority': ['exposure_auto_priority', 'exposure_dynamic_framerate'],
    'white_balance_temperature_auto': ['white_balance_temperature_auto', 'white_balance_automatic'],
}


def desired_settings(exposure, gain, white_balance=5000, focus=0, brightness=128,
                     power_line_frequency=1):
    """Settings in the order they must be applied: each automatic mode is
    switched off before its manual value is set, or the camera ignores it."""
    return [
        ('focus_auto', 0),
        ('focus_absolute', focus),
        ('exposure_auto', 1),                 # 1 = manual on both control spellings
        ('exposure_auto_priority', 0),        # don't lower the frame rate in dim light
        ('exposure_absolute', exposure),      # units of 100 us
        ('gain', gain),
        ('brightness', brightness),
        ('white_balance_temperature_auto', 0),
        ('white_balance_temperature', white_balance),
        ('power_line_frequency', power_line_frequency),   # 1 = 50 Hz, 2 = 60 Hz
    ]


class V4L2Camera:
    """Thin wrapper around v4l2-ctl for one device."""

    def __init__(self, device, run=subprocess.run):
        self.device = device
        self._run = run
        self._names = None

    def _cmd(self, *args):
        r = self._run(['v4l2-ctl', '-d', self.device, *args], capture_output=True, text=True)
        return r.returncode, (r.stdout or '') + (r.stderr or '')

    def available(self):
        if self._names is None:
            _, out = self._cmd('-l')
            self._names = set(re.findall(r'^\s*([a-z0-9_]+)\s+0x', out, re.M))
        return self._names

    def name(self, control):
        for n in ALIASES.get(control, [control]):
            if n in self.available():
                return n
        return None

    def set(self, control, value):
        n = self.name(control)
        if n is None:
            return False
        code, out = self._cmd('-c', f'{n}={int(value)}')
        return code == 0 and 'failed' not in out.lower()

    def get(self, controls):
        names = {c: self.name(c) for c in controls}
        present = [n for n in names.values() if n]
        if not present:
            return {}
        _, out = self._cmd('-C', ','.join(present))
        values = dict(re.findall(r'^\s*([a-z0-9_]+):\s*(-?\d+)', out, re.M))
        return {c: int(values[n]) for c, n in names.items() if n and n in values}


class CameraSettings:
    """Applies a list of settings to one camera and watches for them changing."""

    def __init__(self, camera, settings):
        self.camera = camera
        self.settings = list(settings)
        self.expected = {}     # what the camera actually accepted

    def apply(self):
        """Apply all settings in order. Returns a list of notes (rounded values,
        controls that could not be set)."""
        failed = [c for c, v in self.settings if not self.camera.set(c, v)]
        actual = self.camera.get([c for c, _ in self.settings])
        self.expected = actual
        notes = [f'{c}: requested {v}, camera uses {actual[c]}'
                 for c, v in self.settings if c in actual and actual[c] != v]
        if failed:
            notes.append('could not set: ' + ', '.join(failed))
        return notes

    def drifted(self):
        """Controls whose current value no longer matches what was applied."""
        if not self.expected:
            return []
        actual = self.camera.get(list(self.expected))
        return [c for c, v in self.expected.items() if c in actual and actual[c] != v]

    def value(self, control):
        return dict(self.settings).get(control)

    def set_value(self, control, value):
        """Change one setting now and remember it for future checks."""
        self.settings = [(c, value if c == control else v) for c, v in self.settings]
        self.camera.set(control, value)
        actual = self.camera.get([control])
        if control in actual:
            self.expected[control] = actual[control]
        return actual.get(control)


def next_gain(gain, left_mean, right_mean, deadband=0.06, max_step=16, low=0, high=255):
    """One step of matching the right camera's brightness to the left's by gain.

    Returns the new gain, or None if no change is needed. Small proportional
    steps, a dead band so it doesn't hunt, and no change on near-black images."""
    if left_mean < 5 or right_mean < 5:
        return None
    ratio = left_mean / right_mean
    if abs(ratio - 1) < deadband:
        return None
    step = max(-max_step, min(max_step, 40 * (ratio - 1)))
    step = step if abs(step) >= 1 else (1 if step > 0 else -1)
    new = int(round(max(low, min(high, gain + step))))
    return new if new != gain else None
