"""A fast 2D copy of the road for training. Needs no Webots, so it runs on a weak laptop."""
import math

import gymnasium as gym
import numpy as np

from city_car.brain import MAX_STEER, WHEELBASE, observe
from city_car.city_map import NODES, plan


class LaneEnv(gym.Env):
    observation_space = gym.spaces.Box(-2, 2, (7,), np.float32)
    action_space = gym.spaces.Box(-1, 1, (2,), np.float32)      # steering, speed

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        rng = self.np_random
        self.path = plan([str(g) for g in rng.choice(list(NODES), 3)])
        self.s = float(rng.uniform(0, max(1, self.path.length - 40)))
        self.x, self.y = self.path.at(self.s, rng.uniform(-0.8, 0.8))
        self.yaw = self.path.yaw_at(self.s) + rng.uniform(-0.3, 0.3)
        self.v, self.steer, self.last, self.n = rng.uniform(0, 5), 0.0, 0.0, 0
        return observe(self.path, self.s, self.x, self.y, self.yaw, self.v), {}

    def step(self, action):
        want, speed = float(action[0]) * MAX_STEER, (float(action[1]) + 1) * 3
        for _ in range(4):       # 0.08 s, with the real steering and acceleration limits
            self.steer += np.clip(want - self.steer, -0.04, 0.04)
            self.v += np.clip(speed - self.v, -0.1, 0.05)
            self.x += self.v * math.cos(self.yaw) * 0.02
            self.y += self.v * math.sin(self.yaw) * 0.02
            self.yaw += self.v * math.tan(self.steer) / WHEELBASE * 0.02
        before = self.s
        self.s, e = self.path.project(self.x, self.y, self.s)
        self.n += 1
        off_road = abs(e) > 1.5
        reward = (self.s - before) - 0.4 * e * e - 0.1 * abs(float(action[0]) - self.last)
        # Fast cornering is uncomfortable, and unsafe on the real tyres
        reward -= 0.05 * max(0.0, self.v ** 2 * abs(math.tan(self.steer)) / WHEELBASE - 2.0)
        self.last = float(action[0])
        if off_road:
            reward -= 20
        ended = self.n >= 400 or self.s > self.path.length - 2
        return (observe(self.path, self.s, self.x, self.y, self.yaw, self.v), float(reward),
                off_road, ended, {'error': abs(e), 'speed': self.v})
