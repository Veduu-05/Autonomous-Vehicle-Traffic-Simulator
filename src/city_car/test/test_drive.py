"""Drives the real decision code through a simple 2D city. Run: python3 -m pytest test"""
import math
import os
import subprocess
import sys

import cv2
import numpy as np

from city_car import vision
from city_car.brain import Brain, WHEELBASE
from city_car.city_map import GOALS, LAMP_Z, light_xy, plan
from city_car.maps import MAP
from city_car.traffic_plugin import TrafficPlugin, light_colours


def scan(x, y, yaw, objects, reach=32):
    """Ray-cast a 180 degree sensor against circles (x, y, radius); return world points."""
    ox, oy = x + 2.05 * math.cos(yaw), y + 2.05 * math.sin(yaw)
    a = yaw + np.linspace(-math.pi / 2, math.pi / 2, 181)
    best = np.full(181, np.inf)
    for cx, cy, r in objects:
        fx, fy = cx - ox, cy - oy
        along = fx * np.cos(a) + fy * np.sin(a)
        h2 = r * r - (fx * fx + fy * fy - along ** 2)
        d = np.where((h2 > 0) & (along > 0), along - np.sqrt(np.maximum(h2, 0)), np.inf)
        best = np.minimum(best, d)
    ok = best < reach
    return np.c_[ox + best[ok] * np.cos(a[ok]), oy + best[ok] * np.sin(a[ok])]


def drive(goals, objects_at, lights=True, limit=400, clock=0):
    path = plan(goals)
    brain = Brain(path)
    x, y = path.xy[0]
    yaw, v, steer, errors, crossed, log = 0.0, 0.0, 0.0, [], [], set()
    for n in range(limit * 25):
        t = n * 0.04
        ew, ns = light_colours(t + clock) if lights else ('green', 'green')
        nxt = [k for k in path.lights if k[0] > brain.s - 1]
        light = 'none'
        if nxt and nxt[0][0] - brain.s < 25:
            light = ew if abs(math.sin(nxt[0][2])) < 0.5 else ns
        objects = objects_at(t, (x, y, 0.3))
        old = brain.s
        speed, want, status = brain.step(t, x, y, yaw, v, scan(x, y, yaw, objects), light)
        log.add(status)
        if status == 'done':
            return path, errors, crossed, log, t
        for s, _, h in path.lights:
            if old < s + 1 <= brain.s:
                crossed.append(ew if abs(math.sin(h)) < 0.5 else ns)
        steer += np.clip(want - steer, -0.08, 0.08)
        v += np.clip(speed - v, -0.2, 0.1)
        x, y = x + v * math.cos(yaw) * 0.04, y + v * math.sin(yaw) * 0.04
        yaw += v * math.tan(steer) / WHEELBASE * 0.04
        if status != 'overtaking' and brain.shift == 0:
            errors.append(abs(path.project(x, y, brain.s)[1]))
        for ox, oy, r in objects:       # the car is a 2.4 x 1.3 m box
            fx = (ox - x) * math.cos(yaw) + (oy - y) * math.sin(yaw)
            fy = -(ox - x) * math.sin(yaw) + (oy - y) * math.cos(yaw)
            gap = math.hypot(fx - np.clip(fx, -0.4, 2.0), fy - np.clip(fy, -0.65, 0.65))
            assert gap > r, f'collision at t={t:.1f} s, s={brain.s:.0f} m, {status}'
    raise AssertionError(f'stuck at {brain.s:.0f} of {path.length:.0f} m: {status}')


def test_full_lap_with_lights_barrier_and_pedestrian():
    def objects(t, ego):
        k = (t % 40) / 20                       # walks across the road and back
        y = -31 + 12 * (k if k < 1 else 2 - k)
        return [(38, 3, 0.7), (20, y, 0.3)]
    _, errors, crossed, log, _ = drive(['SE', 'NE', 'NW', 'SW'], objects)
    assert crossed and 'red' not in crossed
    assert 'overtaking' in log
    assert np.mean(errors) < 0.25 and max(errors) < 1.0


class FakeWebots:
    """Just enough of the Supervisor API to run the real traffic code."""
    t, ego = 0.0, (0, 0, 0)
    robot = property(lambda self: self)
    getBasicTimeStep = lambda self: 40
    getTime = lambda self: self.t
    getFromDef = getField = lambda self, name: self
    getPosition = lambda self: self.ego
    setSFVec3f = setSFRotation = setSFColor = lambda self, value: None


def test_laps_with_the_real_traffic():
    for delay in range(0, 60, 4):
        fake, traffic = FakeWebots(), TrafficPlugin()
        traffic.init(fake, {})

        def objects(t, ego):
            fake.t, fake.ego = t, ego if t >= delay else (0, 0, 0)
            traffic.step()
            nx, ny = traffic.npc
            flat = abs(ny) > 26
            car = [(nx + d * flat, ny + d * (not flat), 0.8) for d in (-1.1, 0, 1.1)]
            return [(38, 3, 0.7), *car] + [(p['x'], p['y'], 0.3) for p in traffic.peds]
        for _ in range(delay * 25):
            objects(0, (0, 0, 0))
        crossed = drive(['SE', 'NE', 'NW', 'SW'], objects)[2]
        assert 'red' not in crossed


def test_other_routes():
    for goals in (['N'], ['N', 'SW'], ['NE', 'S', 'NW'], ['SE', 'N', 'SE']):
        _, errors, _, _, _ = drive(goals, lambda t, ego: [])
        assert max(errors) < 1.0, goals


def test_no_overtaking_into_traffic():
    """With a blocked lane and an occupied opposite lane, the car must wait."""
    try:
        drive(['SE', 'NE'], lambda t, ego: [(38, 3, 0.7), (42, 8, 0.9)], limit=90)
    except AssertionError as error:
        assert 'stuck' in str(error)
    else:
        raise AssertionError('it drove through')


def render(x, y, yaw, colour, junction, heading):
    """A synthetic camera image: ground lines of the south road, plus one lit lamp."""
    img = np.full((240, 320, 3), (180, 150, 120), np.uint8)
    cx, cy = x + vision.CAM_X * math.cos(yaw), y + vision.CAM_X * math.sin(yaw)

    def rel(px, py):
        dx, dy = px - cx, py - cy
        return dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)
    for y0, bgr, w in ((-33, (40, 40, 40), 16), (-25, (0, 180, 230), 0.15), (-21.15, (230, 230, 230), 0.15)):
        pts = []
        far, near = x + 60, x + 2
        for px, py in ((near, y0 - w / 2), (far, y0 - w / 2), (far, y0 + w / 2), (near, y0 + w / 2)):
            u, v, _ = vision.to_pixel(*rel(px, py), -vision.CAM_Z)
            pts.append((round(u), round(v)))
        cv2.fillPoly(img, [np.array(pts)], bgr)
    lx, ly = light_xy(junction, heading)
    u, v, depth = vision.to_pixel(*rel(lx, ly), LAMP_Z[colour] - vision.CAM_Z)
    bgr = {'red': (0, 0, 255), 'yellow': (0, 190, 255), 'green': (25, 255, 0)}[colour]
    cv2.circle(img, (round(u), round(v)), max(1, round(vision.F * 0.22 / depth)), bgr, -1)
    return img


def test_camera():
    for off, yaw in ((0, 0), (0.5, 0), (-0.6, 0), (0.2, 0.08), (-0.3, -0.08)):
        for colour in LAMP_Z:
            for x in (-7.5, -15):
                img = render(x, -23 + off, yaw, colour, 'S', 0.0)
                assert abs(vision.lane_offset(img) - off) < 0.15, (off, yaw, x)
                assert vision.read_light(img, x, -23 + off, yaw) == colour, (colour, x)


def test_town():
    """The town is chosen when Python starts, so it needs its own process."""
    subprocess.run([sys.executable, __file__], check=True, env={**os.environ, 'CITY_MAP': 'town.wbt'})


def town_laps():
    for delay in range(0, 26, 6):         # one full light cycle
        fake, traffic = FakeWebots(), TrafficPlugin()
        traffic.init(fake, {})
        near = {}

        def objects(t, ego):
            fake.t, fake.ego = t + delay, ego
            traffic.step()
            out = [(52 + d, 5.5, 0.9) for d in (-1.3, 0, 1.3)]
            out += [(p['x'], p['y'], 0.3) for p in traffic.peds]
            x, y = traffic.npc
            flat = abs(y) < 2.5 or abs(y) > 37.5
            out += [(x + d * flat, y + d * (not flat), 0.8) for d in (-1.1, 0, 1.1)]
            for name, a in zip(MAP.EVENTS, traffic.actors):
                x, y = a['pos']
                near[name] = min(near.get(name, 99), math.dist((x, y), ego[:2]))
                leg = min(a['leg'] or 0, len(a['path']) - 1)
                tx, ty = a['path'][leg][:2] if (a['leg'] or 0) < len(a['path']) else (x - 1, y)
                yaw = math.atan2(ty - y, tx - x)
                size = {'car': (1.1, 0.8), 'cow': (0.5, 0.35), 'person': (0, 0.3)}[a['kind']]
                out += [(x + d * math.cos(yaw), y + d * math.sin(yaw), size[1]) for d in (-size[0], 0, size[0])]
            return out
        path, errors, crossed, log, t = drive(GOALS, objects, clock=delay)
        assert 'red' not in crossed and 'overtaking' in log
        assert all(a['leg'] is not None for a in traffic.actors), 'a surprise did not happen'
        print(f'start {delay:2d} s: lap {t:.0f} s, max lane error {max(errors):.2f} m, nearest',
              {k: round(v, 1) for k, v in near.items()})


if __name__ == '__main__':
    town_laps()
