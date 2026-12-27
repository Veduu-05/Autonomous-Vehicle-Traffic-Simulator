"""Runs inside the Webots driver: vehicle command -> motors, sensors -> /odom, /collision, TF."""
import math

import rclpy
from ackermann_msgs.msg import AckermannDrive
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster

RADIUS, WHEELBASE, TRACK = 0.3, 1.6, 1.1


class CarPlugin:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        self.dt = self.robot.getBasicTimeStep() / 1000
        step = int(self.robot.getBasicTimeStep())
        self.wheels = [self.robot.getDevice(n) for n in ('drive_left', 'drive_right')]
        for w in self.wheels:
            w.setPosition(math.inf)
            w.setVelocity(0)
        self.steer = [self.robot.getDevice(n) for n in ('steer_left', 'steer_right')]
        self.gps, self.imu = self.robot.getDevice('gps'), self.robot.getDevice('imu')
        self.bumper = self.robot.getDevice('bumper')
        for d in (self.gps, self.imu, self.bumper):
            d.enable(step)
        self.speed, self.want, self.angle, self.heard, self.count = 0.0, 0.0, 0.0, -1.0, 0

        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('car_plugin')
        self.odom = self.node.create_publisher(Odometry, '/odom', 5)
        self.hit = self.node.create_publisher(Bool, '/collision', 10)
        self.tf = TransformBroadcaster(self.node)
        self.node.create_subscription(AckermannDrive, '/cmd_ackermann', self.on_cmd, 1)

    def on_cmd(self, msg):
        self.want, self.angle, self.heard = msg.speed, msg.steering_angle, self.robot.getTime()

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        now = self.robot.getTime()
        if now - self.heard > 1.0:      # the driver node is silent: brake
            self.want = 0.0
        self.speed += max(-5 * self.dt, min(2.5 * self.dt, self.want - self.speed))
        turn = math.tan(self.angle) / WHEELBASE
        for wheel, side in zip(self.wheels, (1, -1)):
            wheel.setVelocity(self.speed * (1 - side * TRACK / 2 * turn) / RADIUS)
        for motor, side in zip(self.steer, (1, -1)):
            motor.setPosition(math.atan(WHEELBASE * turn / (1 - side * TRACK / 2 * turn)))

        self.count += 1
        if self.count % 2:
            return
        x, y, _ = self.gps.getValues()
        yaw = self.imu.getRollPitchYaw()[2]
        if math.isnan(x) or math.isnan(yaw):
            return
        vx, vy, _ = self.gps.getSpeedVector()
        msg = Odometry()
        msg.header.stamp.sec, msg.header.stamp.nanosec = int(now), int(now % 1 * 1e9)
        msg.header.frame_id, msg.child_frame_id = 'map', 'base_link'
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        v = vx * math.cos(yaw) + vy * math.sin(yaw)
        msg.twist.twist.linear.x = 0.0 if math.isnan(v) else v
        self.odom.publish(msg)
        self.hit.publish(Bool(data=self.bumper.getValue() > 0))
        msg.header.stamp = self.node.get_clock().now().to_msg()  # the clock /scan uses, for RViz
        tf = TransformStamped(header=msg.header, child_frame_id='base_link')
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation = msg.pose.pose.orientation
        self.tf.sendTransform(tf)
