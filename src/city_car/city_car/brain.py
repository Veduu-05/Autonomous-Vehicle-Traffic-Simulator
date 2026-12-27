"""Driving decisions: lane following, traffic lights, stopping and overtaking. No ROS."""
import math

import numpy as np

from city_car.city_map import wrap

WHEELBASE, NOSE, MAX_STEER = 1.6, 2.0, 0.55   # NOSE: rear axle to front bumper
OVERTAKE = -4.0                              # one lane to the right


def speed_for(distance, decel=1.5):
    return math.sqrt(2 * decel * max(0.0, distance))


def observe(path, s, x, y, yaw, v):
    """Lane offset, heading error, speed, and how the lane bends 2, 4, 7 and 10 m ahead."""
    _, e = path.project(x, y, s)
    here = path.yaw_at(s)
    bends = [path.yaw_at(s + d) - here for d in (2, 4, 7, 10)]
    return np.clip(np.array([e / 2, wrap(yaw - here), v / 6, *bends], np.float32), -2, 2)


class Brain:
    def __init__(self, path, v_max=5.0):
        self.path, self.v_max = path, v_max
        self.s = 0.0
        self.shift = self.goal_shift = 0.0
        self.block = None        # (time, point) of the obstacle that we wait behind
        self.pass_s = 0.0
        self.passing = False     # from leaving the lane until back in it

    def hits(self, pts, shift_goal, reach, half):
        """World points (N,2) that lie on the lane ahead, as rows of (s, x, y)."""
        i = int(self.s * 2)
        lane = slice(i, i + int(reach * 2))
        s, xy, yaw = self.path.s[lane], self.path.xy[lane], self.path.yaw[lane]
        if not len(pts) or len(s) < 2:
            return np.empty((0, 3))
        ramp = 0.8 * (s - self.s)
        off = self.shift + np.clip(shift_goal - self.shift, -ramp, ramp)
        line = xy + np.c_[-off * np.sin(yaw), off * np.cos(yaw)]
        d = np.linalg.norm(pts[:, None] - line[None], axis=2)
        near = d.argmin(1)
        ok = d.min(1) < half
        return np.c_[s[near[ok]], pts[ok]]

    def step(self, t, x, y, yaw, v, pts, light='none', person=False, seen_offset=None):
        """Return (speed, steering angle, status text)."""
        path = self.path
        old = self.s
        self.s, e = path.project(x, y, self.s)
        travelled = max(0.0, self.s - old)
        if self.s > path.length - 1.0:
            return 0.0, 0.0, 'done'
        speed, status = self.v_max, 'cruise'

        def limit(value, why):
            nonlocal speed, status
            if value < speed:
                speed, status = value, why

        bend = abs(path.yaw_at(self.s + 7) - path.yaw_at(self.s))
        limit(2.5 if bend > 0.2 else self.v_max, 'turning')
        limit(max(0.6, speed_for(path.length - self.s)), 'arriving')

        at_light = False
        for stop_s, _, _ in path.lights:
            gap = stop_s - self.s
            if -0.7 < gap < 25:
                can_stop = gap > v * v / 6
                # If the light cannot be read close to the line, stop: never guess green.
                if (light == 'red' or (light == 'yellow' and can_stop) or
                        (light == 'none' and gap < 6)):
                    limit(speed_for(gap), f'{light} light')
                    at_light = gap < 3
        if person:
            limit(3.0, 'person seen')

        # Obstacle ahead, from the distance sensor
        half = 1.8 if person else 1.0
        ahead = self.hits(pts, self.goal_shift, 22, half)
        if len(ahead):
            k = ahead[:, 0].argmin()
            gap = ahead[k, 0] - self.s - NOSE
            limit(speed_for(gap - 5.0) if self.goal_shift == 0 else speed_for(gap - 1.5), 'obstacle')
            self.consider_overtaking(t, v, gap, ahead[ahead[:, 0] < ahead[k, 0] + 1, 1:].mean(0),
                                     ahead[k, 0], pts, at_light or person)
        else:
            self.block = None

        if self.passing:
            limit(2.5, 'overtaking')
            status = 'overtaking'
            self.passing = self.goal_shift != 0 or self.shift != 0 or abs(e) > 0.3
        if self.goal_shift:
            lane = self.hits_in_own_lane(pts)
            if len(lane):
                self.pass_s = max(self.pass_s, lane.max())
            if self.s > self.pass_s + 3:
                self.goal_shift = 0.0
        self.shift += np.clip(self.goal_shift - self.shift, -0.8 * travelled, 0.8 * travelled)

        # Pure pursuit: aim at a point on the lane ahead
        look = max(2.5, 1.5 + 0.6 * v)
        move = np.clip(self.goal_shift - self.shift, -0.8 * look, 0.8 * look)
        aim = self.shift + move
        if seen_offset is not None and bend < 0.05 and aim == 0:
            aim += 0.3 * np.clip(e - seen_offset, -0.5, 0.5)   # camera corrects the map position
        tx, ty = path.at(self.s + look, aim)
        angle = wrap(math.atan2(ty - y, tx - x) - yaw)
        steer = math.atan2(2 * WHEELBASE * math.sin(angle), math.hypot(tx - x, ty - y))
        return float(speed), float(np.clip(steer, -MAX_STEER, MAX_STEER)), status

    def hits_in_own_lane(self, pts):
        keep, self.shift = self.shift, 0.0
        found = self.hits(pts, 0.0, 12, 1.0)[:, 0]
        self.shift = keep
        return found

    def consider_overtaking(self, t, v, gap, point, s_obstacle, pts, forbidden):
        """Pass an obstacle that has not moved for 4 s, on a straight, if the other lane is free."""
        if self.goal_shift or forbidden or v > 0.2 or gap > 7:
            self.block = None
            return
        if self.block is None or math.dist(self.block[1], point) > 0.4:
            self.block = (t, tuple(point))
        straight = abs(self.path.yaw_at(self.s + 20) - self.path.yaw_at(self.s)) < 0.1
        if t - self.block[0] > 4 and straight and not len(self.hits(pts, OVERTAKE, 28, 1.3)):
            self.goal_shift, self.pass_s, self.block, self.passing = OVERTAKE, s_obstacle, None, True
