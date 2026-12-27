"""Shortest-route planning and the lane path. Pure Python, no ROS. The roads are in maps.py."""
import heapq
import math

import numpy as np

from city_car.maps import MAP

NODES, EDGES, START, GOALS, LIGHTS = MAP.NODES, MAP.EDGES, MAP.START, MAP.GOALS, MAP.LIGHTS
LANE = 2.0          # lane centre to road centre
STOP_BACK = 7.5     # rear axle stops this far before a junction centre
LAMP_Z = {'red': 3.4, 'yellow': 2.9, 'green': 2.4}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def unit(a, b):
    d = np.subtract(NODES[b], NODES[a]).astype(float)
    return d / np.linalg.norm(d)


def left(h):
    return np.array([-h[1], h[0]])


def light_xy(junction, heading):
    """A light stands on the far left side of its junction, so a waiting car can see it."""
    h = np.array([math.cos(heading), math.sin(heading)])
    return np.array(NODES[junction]) + 5.5 * h + 5.5 * left(h)


def shortest(prev, node, goal):
    """Dijkstra from node to goal. A U-turn (going straight back to prev) is not allowed."""
    queue, seen = [(0.0, [prev, node])], set()
    while queue:
        cost, route = heapq.heappop(queue)
        a, b = route[-2:]
        if b == goal and len(route) > 2:
            return route[1:]
        if (a, b) in seen:
            continue
        seen.add((a, b))
        for edge in EDGES:
            if b in edge:
                c = edge[1] if edge[0] == b else edge[0]
                if c != a:
                    heapq.heappush(queue, (cost + math.dist(NODES[b], NODES[c]), route + [c]))
    raise ValueError(f'no route to {goal}')


class Path:
    """A driveable lane path, sampled every 0.5 m."""

    def __init__(self, pts, lights=()):
        pts = np.asarray(pts, float)
        d = np.r_[0, np.cumsum(np.hypot(*np.diff(pts, axis=0).T))]
        self.length = d[-1]
        self.s = np.arange(0, self.length, 0.5)
        self.xy = np.c_[np.interp(self.s, d, pts[:, 0]), np.interp(self.s, d, pts[:, 1])]
        t = np.gradient(self.xy, axis=0)
        self.yaw = np.unwrap(np.arctan2(t[:, 1], t[:, 0]))
        self.lights = list(lights)   # (s where the car must stop, junction, heading)

    def project(self, x, y, near=None):
        """Return (s, e): distance along the path, and offset from it (left is positive)."""
        lo, hi = 0, len(self.s)
        if near is not None:   # a local search, because a route may cross itself
            lo = max(0, int(near * 2) - 10)
            hi = min(hi, int(near * 2) + 30)
        i = lo + int(np.argmin(np.hypot(self.xy[lo:hi, 0] - x, self.xy[lo:hi, 1] - y)))
        dx, dy = x - self.xy[i, 0], y - self.xy[i, 1]
        c, s = math.cos(self.yaw[i]), math.sin(self.yaw[i])
        return self.s[i] + dx * c + dy * s, -dx * s + dy * c

    def yaw_at(self, s):
        return float(np.interp(s, self.s, self.yaw))

    def at(self, s, offset=0.0):
        a = self.yaw_at(s)
        return (np.interp(s, self.s, self.xy[:, 0]) - offset * math.sin(a),
                np.interp(s, self.s, self.xy[:, 1]) + offset * math.cos(a))


def plan(goals, start=START):
    """Drive from the start position through each goal junction, in order."""
    a, b, along = start
    nodes = [a, b]
    for goal in goals:
        if goal not in NODES:
            raise ValueError(f'unknown junction {goal!r}, use one of {sorted(NODES)}')
        if goal != nodes[-1]:
            nodes += shortest(nodes[-2], nodes[-1], goal)[1:]
    h = unit(a, b)
    pts = [np.array(NODES[a]) + along * h + LANE * left(h)]
    lights = []
    for p, q, r in zip(nodes, nodes[1:], nodes[2:] + [None]):
        h = unit(p, q)
        heading = math.atan2(h[1], h[0])
        for junction, lh in LIGHTS:
            if junction == q and abs(wrap(lh - heading)) < 0.1:
                line = np.array(NODES[q]) - STOP_BACK * h + LANE * left(h)
                s = sum(map(math.dist, pts, pts[1:])) + math.dist(pts[-1], line)
                lights.append((s, q, lh))
        if r is None:
            pts.append(np.array(NODES[q]) - STOP_BACK * h + LANE * left(h))
            break
        k = unit(q, r)
        if h @ k > 0.9:
            continue
        corner = np.array(NODES[q]) + LANE * left(h) + LANE * left(k)
        p0, p2 = corner - 5 * h, corner + 5 * k
        for t in np.linspace(0, 1, 15):   # a smooth Bezier turn
            pts.append((1 - t) ** 2 * p0 + 2 * t * (1 - t) * corner + t ** 2 * p2)
    return Path(pts, lights)
