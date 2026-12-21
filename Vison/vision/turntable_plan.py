"""固定观察位的转盘颜色表和转向判定。"""

from collections import deque
from itertools import combinations
from math import atan2, dist, pi

POINTS = ("下", "左", "右")
STILL_PX = 2.0
STILL_SAMPLE_INTERVAL_S = 0.05
TURN_PX = 5.0
TURNS_BETWEEN_PICKS = 2


class TurntablePlan:
    def __init__(self, anchors):
        self.anchors = anchors
        self.center = tuple(sum(point[axis] for point in anchors.values()) / 3 for axis in (0, 1))
        cx, cy = self.center
        # 画面 y 向下，极角递增是从画面上看顺时针。
        self.order = sorted(anchors, key=lambda name: atan2(anchors[name][1] - cy, anchors[name][0] - cx))
        self.match_radius = min(dist(a, b) for a, b in combinations(anchors.values(), 2)) / 3
        self.colors = {}
        self.direction = 0
        self.samples = deque(maxlen=3)
        self.last_sample_at = None
        self.origins = {}
        self.last_vote = 0

    @staticmethod
    def valid_anchors(anchors):
        if set(anchors) != set(POINTS):
            return False
        down, left, right = (anchors[name] for name in POINTS)
        area_twice = abs((left[0] - down[0]) * (right[1] - down[1]) -
                         (left[1] - down[1]) * (right[0] - down[0]))
        return area_twice >= 100 and min(dist(down, left), dist(down, right), dist(left, right)) >= 10

    def match_slots(self, centers):
        slots = {}
        for color, center in centers.items():
            name = min(self.anchors, key=lambda point: dist(center, self.anchors[point]))
            if name in slots or dist(center, self.anchors[name]) > self.match_radius:
                return {}
            slots[name] = color
        return slots

    def reset_observation(self):
        self.colors.clear()
        self.origins.clear()
        self.samples.clear()
        self.last_sample_at = None
        self.last_vote = 0
        self.direction = 0

    def observe(self, centers, colors, stamp):
        """停在标注点后才记槽位，再用后续两帧的角位移确认起转方向。"""
        if not self.colors:
            slots = self.match_slots(centers) if set(centers) == set(colors) else {}
            if not slots:
                self.reset_observation()
                return
            if any(slots != previous or any(dist(center, samples[color]) > STILL_PX
                   for color, center in centers.items()) for previous, samples in self.samples):
                self.samples.clear()
                self.last_sample_at = None
            if self.last_sample_at is not None and stamp - self.last_sample_at < STILL_SAMPLE_INTERVAL_S:
                return
            self.samples.append((slots, centers))
            self.last_sample_at = stamp
            if len(self.samples) == self.samples.maxlen:
                self.colors = slots
                self.origins = centers
            return

        if not centers:
            self.reset_observation()
            return
        cx, cy = self.center
        votes = set()
        for color, center in centers.items():
            start = self.origins.get(color)
            if start is None or dist(start, center) < TURN_PX:
                continue
            ax, ay = start[0] - cx, start[1] - cy
            bx, by = center[0] - cx, center[1] - cy
            angle = atan2(ax * by - ay * bx, ax * bx + ay * by)
            if abs(angle) >= pi / 2:
                # 错过起转过程时重新等一个停留位，避免把大角度跳变当作反转。
                self.reset_observation()
                return
            if abs(angle) >= 0.04:
                votes.add(1 if angle > 0 else -1)
        vote = votes.pop() if len(votes) == 1 else 0
        if vote and vote == self.last_vote:
            self.direction = vote
        self.last_vote = vote

    def next_point(self, color, steps=1):
        for index, point in enumerate(self.order):
            if self.colors.get(point) == color:
                return self.order[(index + steps * self.direction) % len(self.order)]
        return None

    def advance(self, picked=None, *, steps=1):
        self.colors = {self.next_point(color, steps): color for color in self.colors.values() if color != picked}
