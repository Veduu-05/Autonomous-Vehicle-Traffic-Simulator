"""Plans the route, makes the driving decision and sends the vehicle command."""
import json
import math
import os

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDrive
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as PathMsg
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
from std_srvs.srv import SetBool

from city_car.brain import Brain, MAX_STEER, observe
from city_car.city_map import GOALS, plan

LIDAR_X = 2.05     # rear axle to distance sensor


class Driver(Node):
    def __init__(self):
        super().__init__('driver')
        self.declare_parameter('goals', '')           # empty: the map's own lap
        self.declare_parameter('mode', 'classic')      # classic or rl
        self.declare_parameter('model', os.path.expanduser('~/city_car_sim/models/ppo_lane.zip'))
        goals = [g.strip() for g in self.get_parameter('goals').value.split(',') if g.strip()] or GOALS
        self.path = plan(goals)
        self.brain = Brain(self.path)
        self.policy = None
        if self.get_parameter('mode').value == 'rl':
            from stable_baselines3 import PPO
            self.policy = PPO.load(self.get_parameter('model').value, device='cpu')
        self.pts, self.light, self.person, self.offset = np.empty((0, 2)), 'none', False, None
        self.scan_seen, self.enabled, self.status = False, True, ''

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd = self.create_publisher(AckermannDrive, '/cmd_ackermann', 1)
        self.status_pub = self.create_publisher(String, '/driver/status', 1)
        self.route_pub = self.create_publisher(PathMsg, '/route', latched)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 1)
        self.create_subscription(String, '/traffic_light', lambda m: setattr(self, 'light', m.data), 1)
        self.create_subscription(String, '/detections', self.on_detections, 1)
        self.create_subscription(Float32, '/lane_offset', self.on_lane, 1)
        self.create_subscription(Odometry, '/odom', self.on_odom, 1)
        self.create_service(SetBool, '/enable_driving', self.on_enable)

        msg = PathMsg()
        msg.header.frame_id = 'map'
        for x, y in self.path.xy:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            msg.poses.append(pose)
        self.route_pub.publish(msg)
        self.get_logger().info(f'route {goals}, {self.path.length:.0f} m')

    def on_enable(self, request, response):
        self.enabled = request.data
        response.success, response.message = True, 'driving' if request.data else 'paused'
        return response

    def on_lane(self, msg):
        self.offset = None if math.isnan(msg.data) else msg.data

    def on_detections(self, msg):
        # Only a person who is close (tall in the image) makes the car slow down
        self.person = any(d['name'] == 'person' and d['box'][3] - d['box'][1] > 28
                          for d in json.loads(msg.data))

    def on_scan(self, msg):
        r = np.asarray(msg.ranges)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max * 0.99)
        self.pts = np.c_[LIDAR_X + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]
        self.scan_seen = True

    def on_odom(self, msg):
        if not self.scan_seen:      # do not drive blind
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        x, y, yaw, v = p.x, p.y, 2 * math.atan2(q.z, q.w), msg.twist.twist.linear.x
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        c, s = math.cos(yaw), math.sin(yaw)
        world = self.pts @ np.array([[c, s], [-s, c]]) + (x, y)
        speed, steer, status = self.brain.step(t, x, y, yaw, v, world, self.light, self.person, self.offset)
        if self.policy and status not in ('done', 'overtaking'):
            # The agent steers and picks a speed; the rules above can only slow it down.
            action, _ = self.policy.predict(observe(self.path, self.brain.s, x, y, yaw, v), deterministic=True)
            steer = float(np.clip(action[0], -1, 1)) * MAX_STEER
            speed = min(speed, (float(np.clip(action[1], -1, 1)) + 1) * 3)
        if not self.enabled:
            speed, status = 0.0, 'paused'
        self.cmd.publish(AckermannDrive(speed=speed, steering_angle=steer))
        self.status_pub.publish(String(data=status))
        if status != self.status:
            self.get_logger().info(f'{t:6.1f}s  {self.brain.s:5.0f} m  {status}')
            self.status = status


def main():
    rclpy.init()
    try:
        rclpy.spin(Driver())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
