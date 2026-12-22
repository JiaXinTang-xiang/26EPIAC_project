"""编号靶圆心拟合、稳定确认和图像平面误差。"""

from collections import deque
import math

import cv2
import numpy as np


def _fit_center(edges, box):
    """在 YOLO 框附近找覆盖充分的椭圆边界，优先评分靶的外圈。"""
    x0, y0, x1, y1 = box
    width, height = x1 - x0, y1 - y0
    pad = round(0.10 * max(width, height))
    left, top = max(0, x0 - pad), max(0, y0 - pad)
    right, bottom = x1 + pad + 1, y1 + pad + 1
    region = edges[top:bottom, left:right]
    contours, _ = cv2.findContours(region, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    best_area, best = 0, None
    for contour in contours:
        if len(contour) < 24:
            continue
        (u, v), (da, db), angle = cv2.fitEllipse(contour)
        if not all(math.isfinite(value) for value in (u, v, da, db, angle)):
            continue
        if (min(da, db) < min(width, height) * 0.40 or max(da, db) > 1.55 * max(width, height)
                or min(da, db) < 0.25 * max(da, db)):
            continue
        center = (u + left, v + top)
        if (abs(center[0] - (x0 + x1) / 2) > 0.22 * width
                or abs(center[1] - (y0 + y1) / 2) > 0.22 * height):
            continue
        # 只拟合覆盖多个方向的轮廓，过滤文字、小弧和拼成的假椭圆。
        theta = math.radians(angle)
        x, y = (contour[:, 0, :] - np.array((u, v))).T
        a = (math.cos(theta) * x + math.sin(theta) * y) / (da / 2)
        b = (-math.sin(theta) * x + math.cos(theta) * y) / (db / 2)
        support = np.abs(np.hypot(a, b) - 1) <= 0.08
        sectors = ((np.arctan2(b[support], a[support]) + math.pi) * (12 / math.pi)).astype(int) % 24
        if support.mean() < 0.80 or len(np.unique(sectors)) < 18:
            continue
        if da * db > best_area:
            best_area, best = da * db, center
    return best


class RingConfirmation:
    """仅接受同号、连续三张新图中抖动不超过三像素的拟合圆心。"""

    def __init__(self, max_gap_s):
        self.max_gap_s = max_gap_s
        self.reset()

    def reset(self):
        self.samples = {number: deque(maxlen=3) for number in (1, 2, 3)}
        self.timestamp = None
        self.centers = {}
        self.fitted_centers = {}

    def update(self, packet, detections):
        if packet.timestamp == self.timestamp:
            return self.centers
        if self.timestamp is not None and not 0 < packet.timestamp - self.timestamp <= self.max_gap_s:
            self.reset()
        self.timestamp = packet.timestamp
        edges = None
        height, width = packet.image.shape[:2]
        centers = {}
        fitted = {}
        for number, history in self.samples.items():
            boxes = [item["bbox"] for item in detections if item["competition_id"] == number]
            center = None
            if len(boxes) == 1:
                box = tuple(round(value) for value in boxes[0])
                x0, y0, x1, y1 = box
                if 0 < x0 < x1 < width - 1 and 0 < y0 < y1 < height - 1:
                    if edges is None:
                        gray = cv2.cvtColor(packet.image, cv2.COLOR_BGR2GRAY)
                        edges = cv2.Canny(cv2.GaussianBlur(gray, (3, 3), 0), 45, 120)
                        if packet.valid_mask is not None:
                            edges[~packet.valid_mask] = 0
                    center = _fit_center(edges, box)
            if center is None or any(math.dist(center, old) > 3.0 for old in history):
                history.clear()
            if center is not None:
                fitted[number] = center
                history.append(center)
            if len(history) == 3:
                centers[number] = tuple(float(value) for value in np.median(history, axis=0))
        self.centers = centers
        self.fitted_centers = fitted
        return centers


def station_angle(centers):
    """验证三个靶的相对位置，再拟合 1→3 方向的直线。"""
    if not all(number in centers for number in (1, 2, 3)):
        return None
    line = np.subtract(centers[3], centers[1])
    offset = np.subtract(centers[2], centers[1])
    span = math.hypot(*line)
    if span < 20:
        return None
    fraction = float(np.dot(offset, line)) / (span * span)
    distance = abs(line[0] * offset[1] - line[1] * offset[0]) / span
    if not 0.15 < fraction < 0.85 or distance > max(2, 0.04 * span):
        return None
    points = np.array([centers[number] for number in (1, 2, 3)], np.float32)
    vx, vy, _, _ = cv2.fitLine(points, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
    angle = math.degrees(math.atan2(vy, vx))
    return angle if vx * line[0] + vy * line[1] >= 0 else angle_delta(angle + 180, 0)


def angle_delta(angle, reference):
    """图像坐标 u 向右、v 向下，角差按 360° 连续回绕。"""
    return (angle - reference + 180) % 360 - 180
