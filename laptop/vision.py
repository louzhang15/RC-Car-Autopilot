"""Camera geometry, wall-marker localization and person detection."""
import math
from pathlib import Path

import cv2
import numpy as np

from nav import wrap

ARUCO = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


class Camera:
    """Pinhole model of the ESP32-CAM, fixed to the car and pitched down by pitch_deg."""

    def __init__(self, cfg, width, height):
        self.w, self.h = width, height
        self.f = (width / 2) / math.tan(math.radians(cfg["hfov_deg"]) / 2)
        self.K = np.array([[self.f, 0, width / 2], [0, self.f, height / 2], [0, 0, 1]], float)
        th = math.radians(cfg["pitch_deg"])
        # Columns: camera right, down, forward expressed in the car frame (x fwd, y left, z up).
        self.axes = np.array([[0, -1, 0], [-math.sin(th), 0, -math.cos(th)], [math.cos(th), 0, -math.sin(th)]]).T
        self.origin = np.array([cfg["forward_offset"], 0.0, cfg["height"]])

    def to_car(self, p_cam):
        return self.origin + self.axes @ np.asarray(p_cam, float)

    def to_cam(self, p_car):
        return self.axes.T @ (np.asarray(p_car, float) - self.origin)

    def floor_point(self, u, v):
        """Pixel to the floor point it shows, in the car frame, or None above the horizon."""
        ray = self.axes @ np.array([(u - self.w / 2) / self.f, (v - self.h / 2) / self.f, 1.0])
        if ray[2] >= -1e-6:
            return None
        p = self.origin + ray * (-self.origin[2] / ray[2])
        return float(p[0]), float(p[1])

    def pixel(self, p_car):
        x, y, z = self.to_cam(p_car)
        if z <= 0.05:
            return None
        return self.f * x / z + self.w / 2, self.f * y / z + self.h / 2


def car_to_world(pose, p):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + c * p[0] - s * p[1], pose[1] + s * p[0] + c * p[1]


def world_to_car(pose, p):
    dx, dy = p[0] - pose[0], p[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c * dx + s * dy, -s * dx + c * dy


def marker_corners_world(m, size):
    """Corner order ArUco reports: top-left, top-right, bottom-right, bottom-left, seen from the front."""
    n = np.array([math.cos(m["yaw"]), math.sin(m["yaw"]), 0.0])
    right = np.cross([0, 0, 1.0], n)
    up = np.array([0, 0, 1.0])
    c = np.array([m["x"], m["y"], m["z"]])
    h = size / 2
    return [c - right * h + up * h, c + right * h + up * h, c + right * h - up * h, c - right * h - up * h]


def detect_markers(gray):
    """Returns {id: 4x2 corner array}."""
    corners, ids, _ = cv2.aruco.ArucoDetector(ARUCO).detectMarkers(gray)
    return {} if ids is None else {int(i): c.reshape(4, 2) for i, c in zip(ids.flatten(), corners)}


def locate_marker(cam, corners, marker, size):
    """Where a wall marker is in the car frame, from its pixel corners.

    Returns ((x, y), car_heading). A 15 cm marker gives an accurate range and bearing, but the
    heading implied by its facing angle is noisy (about 10 degrees at 2 m).
    """
    h = size / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    ok, rvec, tvec = cv2.solvePnP(obj, np.asarray(corners, np.float32), cam.K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    R, _ = cv2.Rodrigues(rvec)
    pos = cam.to_car(tvec.ravel())
    normal = cam.axes @ R[:, 2]
    return (float(pos[0]), float(pos[1])), wrap(marker["yaw"] - math.atan2(normal[1], normal[0]))


# Weights trained on pictures of the owner's rooms. Git ignores the file, because the pictures are private.
OWN_WEIGHTS = Path(__file__).with_name("person.pt")


class PersonDetector:
    """YOLO (pip install ultralytics) when available, else OpenCV's built-in HOG people detector."""

    def __init__(self):
        try:
            from ultralytics import YOLO
            self.yolo = YOLO(str(OWN_WEIGHTS) if OWN_WEIGHTS.exists() else "yolov8n.pt")
        except ImportError:
            self.yolo = None
            self.hog = cv2.HOGDescriptor()
            self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())

    def __call__(self, bgr):
        """Returns [(x0, y0, x1, y1)] person boxes in pixels."""
        if self.yolo:
            r = self.yolo(bgr, classes=[0], conf=0.4, verbose=False)[0]
            return [tuple(map(float, b)) for b in r.boxes.xyxy.tolist()]
        rects, _ = self.hog.detectMultiScale(bgr, winStride=(8, 8))
        return [(x, y, x + w, y + h) for x, y, w, h in rects]


def people_on_floor(cam, pose, boxes, max_range=5.0):
    """Each box's bottom centre is where the person stands; returns world points."""
    out = []
    for x0, y0, x1, y1 in boxes:
        if y1 >= cam.h - 2:  # feet cut off: range unknown; the front range sensor covers this
            continue
        p = cam.floor_point((x0 + x1) / 2, y1)
        if p and 0.1 < math.hypot(*p) < max_range:
            out.append(car_to_world(pose, p))
    return out
