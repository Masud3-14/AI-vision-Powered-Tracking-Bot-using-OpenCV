"""ArUco, color, and shape target detection."""

import math
import threading
import time

import cv2
import numpy as np


ARUCO_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
ARUCO_PARAMS = cv2.aruco.DetectorParameters()
ARUCO_DETECTOR = cv2.aruco.ArucoDetector(ARUCO_DICT, ARUCO_PARAMS)


def get_aruco_poses(frame):
    """Return {marker_id: (center_x, center_y, heading_angle_degrees)}."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = ARUCO_DETECTOR.detectMarkers(gray)

    poses = {}
    if ids is None:
        return poses

    for index, marker_id in enumerate(ids.flatten()):
        marker_corners = corners[index][0]
        center_x = int(marker_corners[:, 0].mean())
        center_y = int(marker_corners[:, 1].mean())

        dx = marker_corners[1][0] - marker_corners[0][0]
        dy = marker_corners[1][1] - marker_corners[0][1]
        angle = math.degrees(math.atan2(dy, dx))
        poses[int(marker_id)] = (center_x, center_y, angle)

    return poses


def get_color_centroid(frame, lower_hsv, upper_hsv):
    """Find the center of the largest blob inside the configured HSV range."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, lower_hsv, upper_hsv)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_DILATE, np.ones((3, 3), np.uint8))

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    largest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(largest) < 500:
        return None

    moments = cv2.moments(largest)
    if moments["m00"] == 0:
        return None

    return (
        int(moments["m10"] / moments["m00"]),
        int(moments["m01"] / moments["m00"]),
    )


def get_shape_centroid(frame):
    """Find the center of the strongest roughly circular/square contour."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (9, 9), 2)
    edges = cv2.Canny(blur, 50, 150)

    contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    best_score = 0

    for contour in contours:
        area = cv2.contourArea(contour)
        if area < 1000:
            continue

        perimeter = cv2.arcLength(contour, True)
        if perimeter == 0:
            continue

        circularity = 4 * math.pi * area / (perimeter ** 2)
        if circularity > best_score:
            best_score = circularity
            best = contour

    if best is None:
        return None

    moments = cv2.moments(best)
    if moments["m00"] == 0:
        return None

    return (
        int(moments["m10"] / moments["m00"]),
        int(moments["m01"] / moments["m00"]),
    )


class DetectionPipeline:
    """Run target detection in a background thread."""

    def __init__(self, config):
        self.config = config
        self._latest_frame = None
        self._latest_result = {"bot": None, "target": None}
        self._frame_lock = threading.Lock()
        self._result_lock = threading.Lock()
        self._running = True
        self._thread = threading.Thread(target=self._detect_loop, daemon=True)
        self._thread.start()

    def push_frame(self, frame):
        with self._frame_lock:
            self._latest_frame = frame

    def get_result(self):
        with self._result_lock:
            return self._latest_result.copy()

    def _detect_loop(self):
        while self._running:
            with self._frame_lock:
                frame = self._latest_frame

            if frame is None:
                time.sleep(0.005)
                continue

            poses = get_aruco_poses(frame)
            bot_data = poses.get(self.config.bot_aruco_id)
            target_pos = self._get_target_position(frame, poses)

            with self._result_lock:
                self._latest_result = {"bot": bot_data, "target": target_pos}

    def _get_target_position(self, frame, poses):
        if self.config.target_mode == "aruco":
            target_data = poses.get(self.config.target_aruco_id)
            return (target_data[0], target_data[1]) if target_data else None

        if self.config.target_mode == "color":
            return get_color_centroid(
                frame,
                self.config.target_hsv_lower,
                self.config.target_hsv_upper,
            )

        if self.config.target_mode == "shape":
            return get_shape_centroid(frame)

        return None

    def stop(self):
        self._running = False
