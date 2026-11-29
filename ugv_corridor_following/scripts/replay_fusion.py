#!/usr/bin/env python3
"""Run the depth + colour furrow follower on a RealSense recording, exactly as it runs live.

  python3 scripts/replay_fusion.py ~/bags/stereo_... --video out.mp4
  python3 scripts/replay_fusion.py ~/bags/stereo_... --set green_split=0.07 --set width_expected=0.4
Prints how often it finds the furrow and why not; --video shows every frame, --every N skips.
"""
import argparse
import os
import subprocess
from collections import Counter

import cv2
import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

from row_fusion_core import Engine, FusionParams, draw

BASE = '/camera/camera'


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('bag')
    ap.add_argument('--params', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'field_params.yaml'))
    ap.add_argument('--set', action='append', default=[], metavar='NAME=VALUE')
    ap.add_argument('--every', type=int, default=1)
    ap.add_argument('--video')
    a = ap.parse_args()
    prm = FusionParams()
    for k, v in yaml.safe_load(open(a.params))['/row_fusion']['ros__parameters'].items():
        if hasattr(prm, k):
            setattr(prm, k, type(getattr(prm, k))(v))
    for s in a.set:
        k, v = s.split('=')
        setattr(prm, k, type(getattr(prm, k))(v))
    eng = Engine(prm)
    r = SequentialReader()
    r.open(StorageOptions(uri=a.bag, storage_id='sqlite3'), ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [BASE + '/depth/image_rect_raw/compressedDepth', BASE + '/color/image_raw/compressed', BASE + '/depth/camera_info',
            BASE + '/color/camera_info', BASE + '/extrinsics/depth_to_color', BASE + '/imu']
    missing = [t for t in want if t not in types]
    if missing:
        raise SystemExit(f'not in this recording: {missing} (record with depth:=colour)')
    imu = None
    colours, depths, rows, notes, src = [], [], [], Counter(), Counter()
    vw = None
    n = 0

    def step():
        nonlocal vw, n
        d, dt = depths[0]
        c = min(colours, key=lambda x: abs(x[1] - dt), default=None)
        depths.pop(0)
        if c is None or abs(c[1] - dt) > 0.05 or not eng.ready():
            return
        n += 1
        if n % a.every:
            return
        dm = cv2.imdecode(np.frombuffer(d[12:], np.uint8), cv2.IMREAD_UNCHANGED)
        im = cv2.imdecode(np.frombuffer(c[0], np.uint8), cv2.IMREAD_COLOR)
        f = eng.process(dm, im[..., ::-1], dt)
        rows.append((dt, f.valid, f.offset, np.degrees(f.heading), f.width, f.contrast, f.height_cam))
        (src if f.valid else notes)[f.source if f.valid else f.note.split('(')[0].strip()] += 1
        if a.video:
            o = cv2.resize(im, (640, 480))
            fr = np.zeros((480, 1120, 3), np.uint8)
            fr[:, :640] = o
            fr[:480, 640:] = cv2.resize(draw(f, prm), (480, 480))
            if vw is None:
                vw = cv2.VideoWriter(a.video + '.raw.mp4', cv2.VideoWriter_fourcc(*'mp4v'), 15.0 / a.every, (1120, 480))
            vw.write(fr)
    while r.has_next():
        t, data, _ = r.read_next()
        if t not in want:
            continue
        m = deserialize_message(data, get_message(types[t]))
        if t.endswith('/imu'):
            ts = stamp(m)
            x = m.linear_acceleration
            eng.on_accel((x.x, x.y, x.z), 0.005 if imu is None else min(max(ts - imu, 0), 0.05))
            imu = ts
        elif t.endswith('depth/camera_info'):
            eng.Kd = np.array(m.k).reshape(3, 3)
        elif t.endswith('color/camera_info'):
            eng.Kc = np.array(m.k).reshape(3, 3)
        elif t.endswith('depth_to_color'):
            eng.R, eng.t = np.array(m.rotation).reshape(3, 3, order='F'), np.array(m.translation)
        elif t.endswith('compressedDepth'):
            depths.append((bytes(m.data), stamp(m)))
            while len(depths) > 3:
                step()
        else:
            colours = (colours + [(bytes(m.data), stamp(m))])[-12:]
    while depths:
        step()
    if vw is not None:
        vw.release()
        subprocess.run(['ffmpeg', '-v', 'error', '-y', '-i', a.video + '.raw.mp4', '-c:v', 'libx264', '-preset', 'veryfast', '-crf',
                        '24', '-pix_fmt', 'yuv420p', '-threads', '2', a.video], check=False)
        os.remove(a.video + '.raw.mp4')
        print('video:', a.video)
    if not rows:
        raise SystemExit('no frames with depth, colour, extrinsics and IMU')
    R = np.array([x[:7] for x in rows], float)
    v = R[:, 1] > 0.5
    print(f'{len(R)} frames, furrow found in {100 * v.mean():.0f}%  from {dict(src)}')
    print('why not:', dict(notes.most_common(5)))
    if v.any():
        q = R[v]
        dj = np.abs(np.diff(q[:, 2]))[np.diff(q[:, 0]) < 0.2]
        print(f'offset {np.median(q[:, 2]):+.2f} m ({np.percentile(q[:, 2], 5):+.2f}..{np.percentile(q[:, 2], 95):+.2f}), '
              f'heading {np.median(q[:, 3]):+.1f} deg, width {np.median(q[:, 4]):.2f} m, contrast {np.median(q[:, 5]):.2f}, '
              f'frame-to-frame jump median {100 * np.median(dj) if len(dj) else 0:.1f} cm max {100 * dj.max() if len(dj) else 0:.0f} cm')
        gap = np.diff(R[v, 0]).max() if v.sum() > 1 else 0
        print(f'camera height {np.median(q[:, 6]):.3f} m, longest gap without a furrow {gap:.1f} s')


if __name__ == '__main__':
    main()
