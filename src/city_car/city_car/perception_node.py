"""Camera -> lane offset, traffic-light colour, YOLO detections."""
import json
import math
import os

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String

from city_car import vision

WANTED = {0: 'person', 1: 'bicycle', 2: 'car', 3: 'motorcycle', 5: 'bus', 7: 'truck', 9: 'traffic light'}


class Perception(Node):
    def __init__(self):
        super().__init__('perception')
        self.declare_parameter('yolo', True)
        self.declare_parameter('yolo_every', 5)     # run YOLO on every Nth image
        self.declare_parameter('weights', os.path.expanduser('~/city_car_sim/models/yolov8n.pt'))
        self.every = max(1, self.get_parameter('yolo_every').value)
        self.model = None
        if self.get_parameter('yolo').value:
            try:
                from ultralytics import YOLO
                self.model = YOLO(self.get_parameter('weights').value)
            except Exception as error:   # the car can still drive with the distance sensor
                self.get_logger().error(f'YOLO is off: {error}')
        self.pose, self.frame, self.boxes = None, 0, []
        self.lane_pub = self.create_publisher(Float32, '/lane_offset', 1)
        self.light_pub = self.create_publisher(String, '/traffic_light', 1)
        self.det_pub = self.create_publisher(String, '/detections', 1)
        self.view_pub = self.create_publisher(Image, '/perception/image', 1)
        self.create_subscription(Odometry, '/odom', self.on_odom, 1)
        self.create_subscription(Image, '/camera/image_color', self.on_image, 1)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = p.x, p.y, 2 * math.atan2(q.z, q.w)

    def on_image(self, msg):
        if self.pose is None:
            return
        bgr = cv2.cvtColor(np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 4),
                           cv2.COLOR_BGRA2BGR)
        offset = vision.lane_offset(bgr)
        self.lane_pub.publish(Float32(data=math.nan if offset is None else offset))
        light = vision.read_light(bgr, *self.pose)
        self.light_pub.publish(String(data=light))

        if self.model and self.frame % self.every == 0:
            result = self.model.predict(bgr, imgsz=320, conf=0.4, classes=list(WANTED), verbose=False)[0]
            self.boxes = [{'name': WANTED[int(c)], 'conf': round(float(p), 2), 'box': [int(v) for v in b]}
                          for c, p, b in zip(result.boxes.cls, result.boxes.conf, result.boxes.xyxy)]
            self.det_pub.publish(String(data=json.dumps(self.boxes)))
        self.frame += 1

        if self.view_pub.get_subscription_count():
            for d in self.boxes:
                x1, y1, x2, y2 = d['box']
                cv2.rectangle(bgr, (x1, y1), (x2, y2), (0, 255, 0), 1)
                cv2.putText(bgr, f"{d['name']} {d['conf']}", (x1, max(10, y1 - 3)), 0, 0.35, (0, 255, 0), 1)
            text = f"light {light}  lane {'?' if offset is None else format(offset, '+.2f')} m"
            cv2.putText(bgr, text, (5, 14), 0, 0.45, (255, 255, 255), 1)
            out = Image(header=msg.header, height=msg.height, width=msg.width,
                        encoding='bgr8', step=msg.width * 3)
            out.data.frombytes(bgr.tobytes())
            self.view_pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(Perception())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
