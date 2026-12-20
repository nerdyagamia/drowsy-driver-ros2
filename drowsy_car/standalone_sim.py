#!/usr/bin/env python3
"""Standalone demo (no ROS, no Gazebo): your laptop camera + a top-down 2D road.

Uses exactly the same detector (drowsy_car.detector) and pull-over logic
(drowsy_car.lane_change) as the ROS 2 nodes.

    ros2 run drowsy_car standalone_sim
    # or without building:  python3 src/drowsy_car/drowsy_car/standalone_sim.py

Keys: s start   r reset   space stop   c recalibrate   d simulate drowsiness
      1 toggle car in LEFT lane   2 toggle car in RIGHT lane   q quit
"""
import math
import os
import random
import sys
import time

import cv2
import numpy as np

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from drowsy_car.alarm import Alarm                                    # noqa: E402
from drowsy_car.detector import DrowsinessDetector                    # noqa: E402
from drowsy_car.lane_change import LaneChangeLogic, LaneChangeParams  # noqa: E402

LANE = 0.5
BARRIER_Y = 0.93          # inner face of the side barriers
CAR_L, CAR_W = 0.22, 0.16
# HC-SR04s on the REAR corners, angled 45 deg backward-outward like side mirrors: beam
# origin (transducer face) in base_link and beam yaw, same as urdf/kit_car.urdf.xacro
SONAR_X, SONAR_Y = -0.107, 0.055
SONAR_YAW = 3 * math.pi / 4
# traffic spawn offsets (x relative to the ego, m): BEHIND, inside the rear 'mirror' beams,
# which see a car in the adjacent lane ~0.3-0.85 m behind (same as sim.launch.py)
TRAFFIC_X = {'left': -0.55, 'right': -0.55}
PPM = 230                 # pixels per metre in the top view
VIEW_W, VIEW_H = 640, 480


def ray_box(ox, oy, dx, dy, box):
    """Slab test: distance along ray (ox,oy)+t(dx,dy) to axis-aligned box or inf."""
    x0, y0, x1, y1 = box
    tmin, tmax = -math.inf, math.inf
    for o, d, lo, hi in ((ox, dx, x0, x1), (oy, dy, y0, y1)):
        if abs(d) < 1e-9:
            if o < lo or o > hi:
                return math.inf
        else:
            t1, t2 = (lo - o) / d, (hi - o) / d
            tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
    if tmax < max(tmin, 0.0):
        return math.inf
    return tmin if tmin > 0 else math.inf


class World:
    def __init__(self, speed):
        self.speed = speed
        self.reset()

    def reset(self):
        self.x, self.y, self.th = 0.0, 0.0, 0.0
        # traffic: [lane_y, x_offset_from_ego_at_start, enabled]
        self.traffic = {'left': [LANE, TRAFFIC_X['left'], True], 'right': [-LANE, TRAFFIC_X['right'], False]}
        self.tx = {k: v[1] for k, v in self.traffic.items()}
        self.traffic_moving = False

    def step(self, v, w, dt):
        self.th += w * dt
        self.x += v * math.cos(self.th) * dt
        self.y += v * math.sin(self.th) * dt
        if self.traffic_moving:
            for k in self.tx:
                self.tx[k] += self.speed * dt

    def boxes(self):
        out = []
        for k, (ly, _, en) in self.traffic.items():
            if en:
                out.append((self.tx[k] - CAR_L / 2, ly - CAR_W / 2, self.tx[k] + CAR_L / 2, ly + CAR_W / 2))
        out.append((-1e3, BARRIER_Y, 1e4, BARRIER_Y + 0.04))
        out.append((-1e3, -BARRIER_Y - 0.04, 1e4, -BARRIER_Y))
        return out

    def sonar(self, side):
        s = 1.0 if side == 'left' else -1.0
        c, si = math.cos(self.th), math.sin(self.th)
        ox = self.x + SONAR_X * c - s * SONAR_Y * si
        oy = self.y + SONAR_X * si + s * SONAR_Y * c
        best = math.inf
        rays = []
        for a in np.linspace(-0.13, 0.13, 9):
            ang = self.th + s * SONAR_YAW + a
            dx, dy = math.cos(ang), math.sin(ang)
            d = min(ray_box(ox, oy, dx, dy, b) for b in self.boxes())
            d = d if d <= 4.0 else math.inf
            best = min(best, d)
            rays.append((ox, oy, dx, dy, d))
        if math.isfinite(best):
            best += random.gauss(0, 0.004)
        return best, (ox, oy), rays


def draw_world(world, logic, sonars, blink_on):
    img = np.full((VIEW_H, VIEW_W, 3), (60, 110, 50), np.uint8)
    cx = world.x - 0.6

    def px(x, y):
        return int((x - cx) * PPM), int(VIEW_H / 2 - y * PPM)

    cv2.rectangle(img, px(cx - 1, 1.0), px(cx + 5, -1.0), (48, 46, 46), -1)
    for y in (1.5 * LANE, -1.5 * LANE):
        cv2.line(img, px(cx - 1, y), px(cx + 5, y), (240, 240, 240), 3)
    for y in (0.5 * LANE, -0.5 * LANE):
        x = math.floor((cx - 1) / 0.75) * 0.75
        while x < cx + 4:
            cv2.line(img, px(x, y), px(x + 0.3, y), (240, 240, 240), 2)
            x += 0.75
    for y in (BARRIER_Y + 0.02, -BARRIER_Y - 0.02):
        cv2.rectangle(img, px(cx - 1, y + 0.02), px(cx + 5, y - 0.02), (150, 150, 155), -1)
    x = math.floor(cx)
    while x < cx + 4:                                   # metre ticks
        cv2.putText(img, f'{x:.0f} m', px(x, -0.82), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 220, 255), 1)
        x += 1

    for k, (ly, _, en) in world.traffic.items():
        if en:
            p1, p2 = px(world.tx[k] - CAR_L / 2, ly + CAR_W / 2), px(world.tx[k] + CAR_L / 2, ly - CAR_W / 2)
            cv2.rectangle(img, p1, p2, (200, 90, 25), -1)
            cv2.rectangle(img, p1, p2, (255, 255, 255), 1)

    # sonar cones
    for side, (d, _, rays) in sonars.items():
        free = logic.side_free(d, 0.0)
        col = (0, 220, 0) if free else (0, 0, 255)
        for ox, oy, dx, dy, rd in rays[::2]:
            L = min(rd, 1.0)
            cv2.line(img, px(ox, oy), px(ox + dx * L, oy + dy * L), col, 1, cv2.LINE_AA)
        _, (ox, oy), _ = sonars[side]
        txt = 'no echo' if not math.isfinite(d) else f'{d * 100:.0f} cm'
        cv2.putText(img, txt, px(ox - 0.1, oy + (0.2 if side == 'left' else -0.25)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)

    # ego car (kit look: clear chassis, yellow motors, ESP32, red L298N)
    c, s = math.cos(world.th), math.sin(world.th)

    def poly(pts_local, color, filled=True):
        pts = [px(world.x + a * c - b * s, world.y + a * s + b * c) for a, b in pts_local]
        pts = np.array(pts, np.int32)
        if filled:
            cv2.fillPoly(img, [pts], color, cv2.LINE_AA)
        else:
            cv2.polylines(img, [pts], True, color, 1, cv2.LINE_AA)

    def rect(x0, y0, x1, y1, color, filled=True):
        poly([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], color, filled)

    rect(-0.09, -0.065, 0.13, 0.065, (215, 205, 180))          # acrylic plate
    rect(-0.09, -0.065, 0.13, 0.065, (255, 255, 255), False)
    for sy in (1, -1):
        rect(-0.0825, sy * 0.065, -0.0175, sy * 0.091, (20, 20, 20))   # wheels
        rect(-0.06, sy * 0.034, 0.005, sy * 0.056, (10, 200, 255))     # TT motors
    rect(0.0, -0.025, 0.07, 0.025, (235, 235, 235))           # ESP32 shield
    rect(0.009, -0.014, 0.061, 0.014, (25, 25, 25))           # ESP32 DevKit
    rect(0.036, -0.008, 0.054, 0.008, (200, 200, 200))        # ESP32 module
    rect(-0.093, -0.021, -0.016, 0.021, (30, 30, 30))         # battery
    rect(0.07, -0.02, 0.11, 0.02, (30, 30, 200))              # L298N
    for sy in (1, -1):                                         # sonars on the rear corners, 135 deg
        ux, uy = math.cos(sy * SONAR_YAW), math.sin(sy * SONAR_YAW)   # beam direction
        bx, by = SONAR_X - 0.012 * ux, sy * SONAR_Y - 0.012 * uy      # board centre
        poly([(bx + a * ux - b * uy, by + a * uy + b * ux)
              for a, b in ((-0.004, -0.0225), (0.012, -0.0225), (0.012, 0.0225), (-0.004, 0.0225))],
             (190, 70, 15))
    for side, (bx, by) in (('left', (0.125, 0.055)), ('left', (-0.088, 0.018)),
                           ('right', (0.125, -0.055)), ('right', (-0.088, -0.018))):
        on = blink_on and logic.blinker in (side, 'hazard')
        p = px(world.x + bx * c - by * s, world.y + bx * s + by * c)
        cv2.circle(img, p, 6 if on else 3, (0, 165, 255) if on else (0, 70, 120), -1, cv2.LINE_AA)

    cv2.rectangle(img, (0, 0), (VIEW_W, 26), (0, 0, 0), -1)
    cv2.putText(img, logic.info, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 220, 0), 1, cv2.LINE_AA)
    cv2.putText(img, f'v={logic.v:.2f} m/s  w={logic.w:+.2f} rad/s  blinker={logic.blinker}',
                (8, VIEW_H - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(img, '1/2: toggle traffic left/right', (8, VIEW_H - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (220, 220, 220), 1, cv2.LINE_AA)
    return img


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('--camera', type=int, default=0)
    ap.add_argument('--no-sound', action='store_true')
    args = ap.parse_args()

    det = DrowsinessDetector()
    print('eye classifier:', 'loaded' if det.classifier else 'not found (EAR only)')
    logic = LaneChangeLogic(LaneChangeParams())
    world = World(logic.p.cruise_speed)
    alarm = None if args.no_sound else Alarm()
    cap = cv2.VideoCapture(args.camera, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise SystemExit(f'cannot open camera {args.camera}')
    started_once = False
    last = time.monotonic()
    while True:
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.02)
            continue
        frame = cv2.flip(frame, 1)
        now = time.monotonic()
        dt, last = min(now - last, 0.1), now
        s = det.process(frame, now)
        if s.calibrated and not started_once:         # auto start after calibration
            logic.start()
            started_once = True
        if logic.state != 'IDLE':
            world.traffic_moving = True

        sonars = {side: world.sonar(side) for side in ('left', 'right')}
        v, w = logic.update(dt, s.drowsy, (sonars['left'][0], 0.0), (sonars['right'][0], 0.0))
        world.step(v, w, dt)
        if alarm:
            alarm.set(logic.alarm)

        blink_on = int(now * 3) % 2 == 0
        cam = det.draw(frame, extra_lines=('s:start r:reset space:STOP c:calib d:test q:quit',),
                       car_state=logic.state, blinker=logic.blinker, blink_on=blink_on)
        cam = cv2.resize(cam, (VIEW_W, VIEW_H))
        view = draw_world(world, logic, sonars, blink_on)
        cv2.imshow('Drowsy driver - standalone simulation', np.hstack([cam, view]))
        k = cv2.waitKey(1) & 0xFF
        if k == ord('q') or k == 27:
            break
        elif k == ord('s'):
            logic.start()
        elif k == ord('r'):
            det.reset()
            logic.reset(start=False)
            world.reset()
            started_once = False
        elif k == ord(' '):
            logic.estop()
        elif k == ord('c'):
            det.recalibrate()
        elif k == ord('d'):
            det.force_drowsy('manual test (d key)')
        elif k in (ord('1'), ord('2')):
            key = 'left' if k == ord('1') else 'right'
            world.traffic[key][2] = not world.traffic[key][2]
            world.tx[key] = world.x + world.traffic[key][1]
    if alarm:
        alarm.close()
    cap.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
