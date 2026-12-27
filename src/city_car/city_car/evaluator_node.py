"""Measures the drive and appends one row to results/runs.csv."""
import csv
import math
import os

import numpy as np
import rclpy
from nav_msgs.msg import Odometry, Path as PathMsg
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Float32, String

from city_car.city_map import Path


class Evaluator(Node):
    def __init__(self):
        super().__init__('evaluator')
        self.declare_parameter('label', 'classic')
        self.declare_parameter('results', os.path.expanduser('~/city_car_sim/results'))
        self.path, self.s, self.last, self.t0, self.t = None, 0.0, None, None, 0.0
        self.distance, self.errors, self.lane_errors = 0.0, [], []
        self.offset, self.status, self.collisions, self.touching, self.saved = None, '', 0, False, False
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PathMsg, '/route', self.on_route, latched)
        self.create_subscription(Odometry, '/odom', self.on_odom, 5)
        self.create_subscription(Bool, '/collision', self.on_collision, 10)
        self.create_subscription(Float32, '/lane_offset', self.on_lane, 1)
        self.create_subscription(String, '/driver/status', self.on_status, 1)

    def on_route(self, msg):
        self.path = Path([(p.pose.position.x, p.pose.position.y) for p in msg.poses])

    def on_collision(self, msg):
        self.collisions += msg.data and not self.touching
        self.touching = msg.data

    def on_lane(self, msg):
        if self.errors and not math.isnan(msg.data) and self.status != 'overtaking':
            self.lane_errors.append(abs(msg.data - self.offset))

    def on_status(self, msg):
        self.status = msg.data
        if msg.data == 'done':
            self.save()

    def on_odom(self, msg):
        if self.path is None or self.saved:
            return
        p = msg.pose.pose.position
        self.t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last:
            self.distance += math.dist(self.last, (p.x, p.y))
        else:
            self.t0 = self.t
        self.last = p.x, p.y
        self.s, self.offset = self.path.project(p.x, p.y, self.s)
        if self.status != 'overtaking':      # leaving the lane is intended there
            self.errors.append(abs(self.offset))

    def save(self):
        if self.saved or not self.errors:
            return
        self.saved = True
        e, seconds = np.array(self.errors), self.t - self.t0
        row = {
            'label': self.get_parameter('label').value,
            'route_completion_%': round(100 * min(1, (self.s + 1) / self.path.length), 1),
            'collisions': self.collisions,
            'mean_lane_error_m': round(float(e.mean()), 3),
            'within_0.5m_%': round(100 * float((e < 0.5).mean()), 1),
            'camera_lane_error_m': round(float(np.mean(self.lane_errors)), 3) if self.lane_errors else '',
            'time_s': round(seconds, 1),
            'distance_m': round(self.distance, 1),
            'mean_speed_mps': round(self.distance / max(seconds, 0.1), 2),
        }
        folder = self.get_parameter('results').value
        os.makedirs(folder, exist_ok=True)
        file = os.path.join(folder, 'runs.csv')
        new = not os.path.exists(file)
        with open(file, 'a', newline='') as f:
            writer = csv.DictWriter(f, row)
            if new:
                writer.writeheader()
            writer.writerow(row)
        print('\nRESULT', *(f'  {k}: {v}' for k, v in row.items()), f'saved in {file}', sep='\n', flush=True)


def main():
    rclpy.init()
    node = Evaluator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.save()      # an unfinished drive is a result too
