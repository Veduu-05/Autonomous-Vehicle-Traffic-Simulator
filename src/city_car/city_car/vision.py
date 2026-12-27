"""OpenCV lane detection and traffic-light reading. No ROS."""
import math

import cv2
import numpy as np

from city_car.city_map import LAMP_Z, LIGHTS, light_xy, wrap

# Camera mounting, the same values as in make_world.py
CAM_X, CAM_Z, PITCH, HFOV, WIDTH, HEIGHT = 0.5, 1.4, 0.10, 1.2, 320, 240
F = WIDTH / 2 / math.tan(HFOV / 2)
YELLOW_Y, WHITE_Y = -2.0, 1.85    # painted lines, measured from the lane centre


def to_pixel(fwd, lat, up):
    """A point relative to the camera (forward, left, up) as (u, v, depth)."""
    depth = fwd * math.cos(PITCH) - up * math.sin(PITCH)
    height = fwd * math.sin(PITCH) + up * math.cos(PITCH)
    return WIDTH / 2 - F * lat / depth, HEIGHT / 2 - F * height / depth, depth


def lane_offset(bgr):
    """How far the car is left (+) or right (-) of the lane centre in metres, or None."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    yellow = cv2.inRange(hsv, (18, 90, 90), (38, 255, 255))
    white = cv2.inRange(hsv, (0, 0, 150), (180, 60, 255))
    found = []
    for dist in np.arange(3.5, 9.5, 0.5):
        _, v, depth = to_pixel(dist, 0, -CAM_Z)
        row = int(round(v))
        if not 0 <= row < HEIGHT:
            continue
        for mask, line, side in ((yellow, YELLOW_Y, -1), (white, WHITE_Y, 1)):
            u = np.flatnonzero(mask[row])
            y = -(u + 0.5 - WIDTH / 2) / F * depth
            y = y[(y * side > 0.3) & (y * side < 3.5)]
            if len(y):
                found.append((dist, line - np.median(y)))
    if len(found) < 5:
        return None
    dist, offset = np.array(found).T
    good = np.abs(offset - np.median(offset)) < 0.6
    if good.sum() < 5 or np.ptp(dist[good]) < 1.5:
        return None
    slope, base = np.polyfit(dist[good], offset[good], 1)
    value = base - slope * CAM_X          # move from the camera back to the rear axle
    return float(value) if abs(value) < 2.0 else None


def light_ahead(x, y, yaw):
    """Position (forward, left) of the light that controls this car, or None."""
    best = None
    for junction, heading in LIGHTS:
        if abs(wrap(heading - yaw)) > 0.35:
            continue
        dx, dy = light_xy(junction, heading) - (x, y)
        fwd = dx * math.cos(yaw) + dy * math.sin(yaw) - CAM_X
        lat = -dx * math.sin(yaw) + dy * math.cos(yaw)
        if 6 < fwd < 40 and abs(lat) < 8 and (best is None or fwd < best[0]):
            best = fwd, lat
    return best


def read_light(bgr, x, y, yaw):
    """Colour of the light ahead: 'red', 'yellow', 'green' or 'none'.

    The map says where to look in the image; the colour comes only from the camera.
    """
    spot = light_ahead(x, y, yaw)
    if spot is None:
        return 'none'
    fwd, lat = spot
    u, v, depth = to_pixel(fwd, lat, LAMP_Z['yellow'] - CAM_Z)
    w, h = F * 0.6 / depth + 3, F * 1.0 / depth + 3
    roi = bgr[max(0, int(v - h)):max(0, int(v + h)), max(0, int(u - w)):max(0, int(u + w))]
    if roi.size == 0:
        return 'none'
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    count = {
        'red': cv2.countNonZero(cv2.inRange(hsv, (0, 130, 130), (10, 255, 255))) +
        cv2.countNonZero(cv2.inRange(hsv, (170, 130, 130), (180, 255, 255))),
        'yellow': cv2.countNonZero(cv2.inRange(hsv, (18, 130, 130), (38, 255, 255))),
        'green': cv2.countNonZero(cv2.inRange(hsv, (45, 130, 130), (90, 255, 255))),
    }
    colour = max(count, key=count.get)
    return colour if count[colour] >= 3 else 'none'
