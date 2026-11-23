#!/usr/bin/env python3
"""Save stereo image pairs for calibration, with a live coverage display.

AUTO mode (default): a pair is saved by itself when the board has been held
still for about half a second at a new position. No keyboard needed.
Keys (click the window first):  SPACE = save now   a = auto on/off   q = quit
Green outline = board found in that camera. Dots = corners already saved,
so you can see which parts of each image still need covering.
"""
import os

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

COLS, ROWS = 6, 9
OUT = os.path.expanduser('~/stereo/calib_imgs')
STILL_PX = 1.0      # max average corner movement between frames to count as still
STILL_FRAMES = 8    # frames in a row that must be still (~0.5 s at 15 Hz)
NEW_PX = 40.0       # average corner shift from the last saved pose to count as new


def shift(a, b):
    if a is None or b is None:
        return None
    return float(np.linalg.norm(a - b, axis=1).mean())


class Capture(Node):
    def __init__(self):
        super().__init__('calib_capture')
        self.bridge = CvBridge()
        self.latest = None
        self.fresh = False
        subs = [message_filters.Subscriber(self, Image, f'/stereo_sync/{s}/image_raw')
                for s in ('left', 'right')]
        self.sync = message_filters.TimeSynchronizer(subs, 5)
        self.sync.registerCallback(self.cb)

    def cb(self, l, r):
        self.latest = (self.bridge.imgmsg_to_cv2(l, 'bgr8'),
                       self.bridge.imgmsg_to_cv2(r, 'bgr8'))
        self.fresh = True


def detect(img):
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
    ok, c = cv2.findChessboardCorners(gray, (COLS, ROWS), flags)
    return np.asarray(c, np.float32).reshape(-1, 2) if ok else None


def main():
    os.makedirs(OUT, exist_ok=True)
    n = len([f for f in os.listdir(OUT) if f.startswith('left_')])
    saved = {'left': [], 'right': []}
    prev = {'left': None, 'right': None}
    last_saved = {'left': None, 'right': None}
    still, auto = 0, True
    rclpy.init()
    node = Capture()
    print(f'Saving to {OUT} (starting at #{n}). AUTO on. SPACE = save, a = auto, q = quit.')
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.01)
        if node.latest is None or not node.fresh:
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
            continue
        node.fresh = False
        left, right = node.latest
        views = []
        found = {}
        for side, img in (('left', left), ('right', right)):
            vis = img.copy()
            for pts in saved[side]:
                for x, y in pts[::3]:
                    cv2.circle(vis, (int(x), int(y)), 2, (255, 180, 0), -1)
            c = detect(img)
            found[side] = c is not None
            if c is not None:
                hull = cv2.convexHull(c.astype(np.int32))
                cv2.polylines(vis, [hull], True, (0, 255, 0), 2)
            label = f'{side}: {"BOARD" if c is not None else "no board"}'
            cv2.putText(vis, label, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (0, 255, 0) if c is not None else (0, 0, 255), 2)
            views.append((vis, c))
        corners = {'left': views[0][1], 'right': views[1][1]}
        # stillness: every camera that sees the board must show it barely moving
        moves = [shift(corners[s], prev[s]) for s in corners if corners[s] is not None]
        if moves and all(m is not None and m < STILL_PX for m in moves):
            still += 1
        else:
            still = 0
        prev = corners
        # novelty: the pose must differ from the last saved one
        new = False
        if any(found.values()):
            dists = [shift(corners[s], last_saved[s]) for s in corners
                     if corners[s] is not None and last_saved[s] is not None]
            new = (not dists) or any(d > NEW_PX for d in dists)

        both = np.hstack([v[0] for v in views])
        status = f'saved: {n}   auto: {"ON" if auto else "off"}'
        if auto and any(found.values()):
            status += '   hold still...' if new else '   move to a new pose'
        cv2.putText(both, status, (10, both.shape[0] - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.imshow('calibration capture (SPACE save, a auto, q quit)', both)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord('a'):
            auto = not auto
        manual = key == ord(' ')
        if manual or (auto and new and still >= STILL_FRAMES):
            if not (found['left'] or found['right']):
                print('  no board in either camera, not saved')
                continue
            still = 0
            last_saved = dict(corners)
            cv2.imwrite(os.path.join(OUT, f'left_{n:03d}.png'), left)
            cv2.imwrite(os.path.join(OUT, f'right_{n:03d}.png'), right)
            for (vis, c), side in zip(views, ('left', 'right')):
                if c is not None:
                    saved[side].append(c)
            print(f'  saved #{n}: left {"yes" if found["left"] else "no"}, '
                  f'right {"yes" if found["right"] else "no"}')
            n += 1
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
