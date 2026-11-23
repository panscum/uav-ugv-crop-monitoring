"""Top-down debug picture of what the corridor follower sees. No ROS needed.

The robot is at the bottom centre looking up the image. Grey dots are points
that aren't floor or wall, green is the floor, orange/blue are the points used
for the left/right walls, red lines are the fitted walls and the yellow line is
the estimated corridor centre.
"""
import cv2
import numpy as np

COLOURS = {0: (110, 110, 110), 1: (60, 140, 60), 2: (0, 150, 255), 3: (255, 160, 0)}


def draw(est, steering=None, max_forward=4.0, half_width=2.0, scale=110, max_dots=6000):
    w, h = int(2 * half_width * scale), int(max_forward * scale) + 40
    img = np.zeros((h, w, 3), np.uint8)
    base = h - 30

    def px(forward, left):
        return int(w / 2 - left * scale), int(base - forward * scale)

    for m in np.arange(1, max_forward + 0.01, 1.0):                     # 1 m range rings
        cv2.line(img, px(m, -half_width), px(m, half_width), (45, 45, 45), 1)
        cv2.putText(img, f'{m:.0f} m', (5, px(m, 0)[1] - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (90, 90, 90), 1)

    g, c = est.ground_points, est.point_class
    if len(g):
        sel = np.arange(len(g))
        if len(sel) > max_dots:
            sel = np.random.default_rng(0).choice(sel, max_dots, replace=False)
        for i in sel:
            u, v = px(g[i, 0], g[i, 1])
            if 0 <= u < w and 0 <= v < h:
                img[v, u] = COLOURS.get(int(c[i]), COLOURS[0])

    for wall in (est.left, est.right):
        if wall:
            cv2.line(img, px(0, wall.intercept), px(max_forward, wall.intercept + wall.slope * max_forward),
                     (0, 0, 255), 2)
    if est.valid:
        cv2.line(img, px(0, est.offset), px(max_forward, est.offset + np.tan(est.heading) * max_forward),
                 (0, 220, 255), 1)

    cv2.arrowedLine(img, px(0, 0), px(0.5, 0), (255, 255, 255), 2, tipLength=0.3)   # robot
    if steering is not None:                                                      # steering direction
        cv2.arrowedLine(img, px(0, 0), px(0.45 * np.cos(steering), 0.45 * np.sin(steering)),
                        (0, 255, 0), 2, tipLength=0.3)

    lines = [('OK' if est.valid else 'NO ESTIMATE') + ('' if est.floor_fitted else ' (floor not found)')]
    if est.valid:
        lines.append(f'offset {est.offset:+.2f} m  heading {np.degrees(est.heading):+.1f} deg'
                     + (f'  width {est.width:.2f} m' if est.width else ''))
    if steering is not None:
        lines.append(f'steer {steering:+.2f} rad/s ({"left" if steering > 0 else "right"})')
    if est.note:
        lines.append(est.note[:60])
    for i, text in enumerate(lines):
        cv2.putText(img, text, (8, 20 + 18 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1)
    return img
