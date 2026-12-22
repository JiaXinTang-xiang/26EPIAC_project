"""OpenCV 物料取色与定位，输入 BGR 图，输出颜色编号和顶面椭圆中心。"""

from dataclasses import dataclass, fields
import json
import math
from pathlib import Path
import tempfile

import cv2
import numpy as np

from Vison.vision.material_colors import MATERIAL_COLORS


DEFAULT_PROFILE = Path(__file__).resolve().parents[2] / "runs" / "material_hsv.json"
OPEN_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
CLOSE_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))


@dataclass(frozen=True)
class HsvRange:
    h_min: int
    h_max: int
    s_min: int
    s_max: int
    v_min: int
    v_max: int

    def __post_init__(self):
        for field, limit in zip(fields(self), (179, 179, 255, 255, 255, 255)):
            value = getattr(self, field.name)
            if type(value) is not int or not 0 <= value <= limit:
                raise ValueError(f"{field.name} 超出 HSV 范围")
        if self.s_min > self.s_max or self.v_min > self.v_max:
            raise ValueError("S 或 V 下限高于上限")

    def hue_intervals(self):
        if self.h_min <= self.h_max:
            return ((self.h_min, self.h_max),)
        return ((self.h_min, 179), (0, self.h_max))

    def overlaps(self, other):
        return (
            max(self.s_min, other.s_min) <= min(self.s_max, other.s_max)
            and max(self.v_min, other.v_min) <= min(self.v_max, other.v_max)
            and any(max(low, other_low) <= min(high, other_high)
                    for low, high in self.hue_intervals()
                    for other_low, other_high in other.hue_intervals())
        )

    def mask(self, hsv):
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for low, high in self.hue_intervals():
            selected = cv2.inRange(hsv, (low, self.s_min, self.v_min), (high, self.s_max, self.v_max))
            cv2.bitwise_or(mask, selected, dst=mask)
        return mask


@dataclass
class HsvProfile:
    width: int
    height: int
    coordinate_space: str
    colors: dict[int, HsvRange]
    roi: tuple[int, int, int, int] | None = None
    min_area: int = 1800
    max_area: int = 15000
    min_minor_axis: int = 12
    max_major_axis: int = 220
    light_percent: int | None = None

    def __post_init__(self):
        if any(type(size) is not int or size <= 0 for size in (self.width, self.height)):
            raise ValueError("阈值配置的图像尺寸须为正整数")
        if self.coordinate_space not in ("raw_image_px", "undistorted_image_px"):
            raise ValueError("阈值配置须指定原图或矫正图坐标")
        if any(type(area) is not int for area in (self.min_area, self.max_area)) or not (
            0 < self.min_area <= self.max_area
        ):
            raise ValueError("面积范围非法")
        if any(type(axis) is not int for axis in (self.min_minor_axis, self.max_major_axis)) or not (
            0 < self.min_minor_axis <= self.max_major_axis
        ):
            raise ValueError("椭圆直径范围非法")
        if self.roi is not None:
            x0, y0, x1, y1 = self.roi
            if any(type(value) is not int for value in self.roi) or not (
                0 <= x0 < x1 <= self.width and 0 <= y0 < y1 <= self.height
            ):
                raise ValueError("识别区超出图像")
        if any(type(key) is not int or key not in MATERIAL_COLORS for key in self.colors):
            raise ValueError("阈值配置包含未知颜色编号")
        if self.light_percent is not None and (
            type(self.light_percent) is not int or not 0 <= self.light_percent <= 100
        ):
            raise ValueError("补光亮度须为 0～100")

    @classmethod
    def load(cls, path):
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        if not isinstance(data, dict) or data.get("version") != 1:
            raise ValueError("无法读取 HSV 阈值配置版本")
        try:
            return cls(
                data["width"], data["height"], data["coordinate_space"],
                {int(key): HsvRange(**value) for key, value in data["colors"].items()},
                tuple(data["roi"]) if data.get("roi") is not None else None,
                data["min_area"], data["max_area"],
                data.get("min_minor_axis", data.get("min_box_side", 12)),
                data.get("max_major_axis", data.get("max_box_side", 220)),
                data.get("light_percent"),
            )
        except (AttributeError, KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"HSV 阈值配置无效：{exc}") from exc

    def save(self, path):
        if not self.colors:
            raise ValueError("请先标定至少一种颜色")
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        data = {
            "version": 1, "width": self.width, "height": self.height,
            "coordinate_space": self.coordinate_space, "roi": self.roi,
            "min_area": self.min_area, "max_area": self.max_area,
            "min_minor_axis": self.min_minor_axis, "max_major_axis": self.max_major_axis,
            "colors": {str(key): vars(bounds) for key, bounds in sorted(self.colors.items())},
        }
        if self.light_percent is not None:
            data["light_percent"] = self.light_percent
        tmp = None
        try:
            with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent,
                                             delete=False) as stream:
                tmp = Path(stream.name)
                json.dump(data, stream, ensure_ascii=False, indent=2)
                stream.write("\n")
            tmp.replace(path)
        finally:
            if tmp is not None:
                tmp.unlink(missing_ok=True)

    def check_image(self, frame, coordinate_space):
        if frame.shape[:2] != (self.height, self.width) or coordinate_space != self.coordinate_space:
            raise ValueError("当前画面的尺寸或坐标类型与 HSV 阈值配置不符")


def _hue_delta(hue, center):
    return (hue - center + 90.0) % 180.0 - 90.0


def _dominant_hue(hue):
    histogram = np.bincount(hue.astype(int), minlength=180)
    # 统计同一小段色相的票数，跨 179→0 时也能找到同一组样本。
    neighborhood = sum(np.roll(histogram, offset) for offset in range(-4, 5))
    peak = int(neighborhood.argmax())
    offsets = _hue_delta(hue, peak)
    return (peak + np.median(offsets[np.abs(offsets) <= 4])) % 180


def sample_patch(frame, region, valid_mask=None, *, color_id=None):
    """用框中心附近的颜色为种子，只采连到中心色块的像素。"""
    x0, y0, x1, y1 = region
    patch = cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
    height, width = patch.shape[:2]
    valid = (np.ones((height, width), dtype=bool) if valid_mask is None
             else valid_mask[y0:y1, x0:x1])
    if color_id is None:
        return patch[valid]

    if min(width, height) < 5:
        raise ValueError("采样区太小，请点物料内部或拖大采样框")
    cx, cy = width // 2, height // 2
    core_region = np.s_[cy - 2:cy + 3, cx - 2:cx + 3]
    hue, sat, value = patch.astype(np.int16).transpose(2, 0, 1)
    if color_id == 5:
        available = valid & (value <= 145)
    else:
        available = valid & (sat >= 30) & (value >= 25)
    core = patch[core_region][available[core_region]]
    if len(core) < 13:
        raise ValueError("采样中心颜色不明显，请点在物料内部并避开高光")
    _, s_seed, v_seed = np.median(core, axis=0)
    if color_id == 5:
        selected = available & (np.abs(value - v_seed) <= 28) & (sat <= s_seed + 45)
    else:
        h_seed = _dominant_hue(core[:, 0])
        selected = available & (np.abs(_hue_delta(hue, h_seed)) <= 8) & (
            np.abs(sat - s_seed) <= max(32, .30 * s_seed)
        )
    _, components = cv2.connectedComponents(selected.astype(np.uint8), connectivity=8)
    core_labels = components[core_region].ravel()
    labels = core_labels[core_labels != 0]
    if len(labels):
        counts = np.bincount(labels)
        connected = components == counts.argmax()
        pixels = patch[connected]
        if counts.max() >= 13 and len(pixels) >= 25:
            return pixels
    raise ValueError("采样中心混有多种颜色，请缩小框或移到物料表面中间")


def estimate_range(samples, color_id):
    """使用分位数估阈值，H 按 180 取模，黑色主要限制 V。"""
    if not samples:
        raise ValueError("请先取样")
    pixels = np.concatenate(samples).astype(float)
    if len(pixels) < 25:
        raise ValueError("有效取样太少，请点物料内部或拖大采样框")
    if color_id != 5:
        # 低饱和像素的 H 容易受反光影响，先按样本中位数滤去。
        saturation = np.median(pixels[:, 1])
        usable = (pixels[:, 1] >= max(30, 0.5 * saturation)) & (pixels[:, 2] >= 25)
        if usable.sum() < 25 or usable.mean() < 0.5:
            raise ValueError("样本颜色不明显，请取物料内部并避开强反光")
        pixels = pixels[usable]
    hue, saturation, value = pixels.T
    low, high = np.percentile(pixels[:, 1:], (10, 90), axis=0)
    upper = np.minimum(255, np.ceil(high).astype(int) + (20, 25))
    s_max, v_max = map(int, upper)
    if color_id == 5:
        if high[1] > 145:
            raise ValueError("黑色样本偏亮，请避开浅色背景和高光")
        return HsvRange(0, 179, 0, s_max, 0, v_max), (None, round(np.median(saturation)),
                                                           round(np.median(value)))

    center = _dominant_hue(hue)
    offsets = _hue_delta(hue, center)
    h_low, h_high = np.percentile(offsets, (10, 90)) + center
    if h_high - h_low > 16 or any(
        abs(_hue_delta(_dominant_hue(sample[:, 0]), center)) > 11 for sample in samples
    ):
        raise ValueError("这些样本的色相差异太大，旧阈值已保留")
    s_min, v_min = map(int, np.maximum((30, 25), np.floor(low).astype(int) - (20, 25)))
    if color_id not in (3, 6):
        # 红、黄、绿主要按 H 区分，为受光面和阴影留出 V 变化空间。
        s_max, v_max = 255, 255
        v_min = max(25, math.floor(low[1] * .6))
    bounds = HsvRange((math.floor(h_low) - 3) % 180, (math.ceil(h_high) + 3) % 180,
                      s_min, s_max, v_min, v_max)
    middle = (round(center + np.median(offsets)) % 180,
              round(np.median(saturation)), round(np.median(value)))
    return bounds, middle


@dataclass(frozen=True)
class MaterialBlob:
    name: str
    competition_id: int
    bbox: tuple[int, int, int, int]
    center: tuple[float, float]
    area: float
    contour: tuple[tuple[int, int], ...]
    ellipse: tuple[tuple[float, float], tuple[float, float], float] | None
    circularity: float
    fill_ratio: float
    edge_support: float
    shape_score: float

    def to_dict(self):
        return vars(self).copy()


class MaterialConfirmation:
    """同色轮廓中心连续对应到足够的新帧后才输出。"""

    def __init__(self, max_gap_s, frames=3):
        self.max_gap_s = max_gap_s
        self.frames = frames
        self.reset()

    def reset(self):
        self.previous = []
        self.last_frame = None
        self.confirmed = []

    def update(self, blobs, sequence, timestamp):
        frame = sequence, timestamp
        if frame == self.last_frame:
            return self.confirmed
        if self.last_frame is not None and not 0 < timestamp - self.last_frame[1] <= self.max_gap_s:
            self.reset()
        self.last_frame = frame
        pairs = []
        for index, blob in enumerate(blobs):
            for previous_index, (old, _) in enumerate(self.previous):
                if blob.competition_id != old.competition_id:
                    continue
                distance = math.dist(blob.center, old.center)
                if distance <= 30:
                    pairs.append((distance, index, previous_index))
        counts = [1] * len(blobs)
        used = set()
        for _, index, previous_index in sorted(pairs):
            if counts[index] == 1 and previous_index not in used:
                counts[index] = min(self.previous[previous_index][1] + 1, self.frames)
                used.add(previous_index)
        self.previous = list(zip(blobs, counts))
        self.confirmed = [blob for blob, count in self.previous if count == self.frames]
        return self.confirmed


ELLIPSE_ANGLES = np.linspace(0, 2 * np.pi, 36, endpoint=False)
ELLIPSE_X, ELLIPSE_Y = np.cos(ELLIPSE_ANGLES), np.sin(ELLIPSE_ANGLES)


def measure_ellipse(contour, mask, valid, area, profile):
    height, width = mask.shape
    u, v = contour[:, 0].T
    # 裁切造成的直边不参与椭圆拟合。
    arc = contour[(u > 0) & (u < width - 1) & (v > 0) & (v < height - 1)]
    if len(arc) < 5:
        return None
    try:
        ellipse = cv2.fitEllipse(arc)
    except cv2.error:
        return None
    (cx, cy), (da, db), angle = ellipse
    if not all(map(math.isfinite, (cx, cy, da, db, angle))):
        return None
    if min(da, db) < profile.min_minor_axis or max(da, db) > profile.max_major_axis:
        return None
    if cv2.pointPolygonTest(contour, (cx, cy), False) < 0:
        return None

    ca, sa = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    a, b = da / 2, db / 2
    rx, ry = math.hypot(a * ca, b * sa), math.hypot(a * sa, b * ca)
    if not (0 <= cx < width and 0 <= cy < height):
        return None
    x0, y0 = max(0, math.floor(cx - rx) - 2), max(0, math.floor(cy - ry) - 2)
    x1, y1 = min(width, math.ceil(cx + rx) + 3), min(height, math.ceil(cy + ry) + 3)
    ellipse_mask = np.zeros((y1 - y0, x1 - x0), dtype=np.uint8)
    cv2.ellipse(ellipse_mask, ((cx - x0, cy - y0), (da, db), angle), 255, cv2.FILLED)
    inside = ellipse_mask > 0
    if valid is not None and not valid[y0:y1, x0:x1][inside].all():
        return None
    fill_ratio = float(np.mean(mask[y0:y1, x0:x1][inside] > 0))
    boundary = np.zeros_like(ellipse_mask)
    cv2.drawContours(boundary, [contour], -1, 255, 5, offset=(-x0, -y0))
    u = np.rint(cx - x0 + a * ELLIPSE_X * ca - b * ELLIPSE_Y * sa).astype(int)
    v = np.rint(cy - y0 + a * ELLIPSE_X * sa + b * ELLIPSE_Y * ca).astype(int)
    visible = (u >= 0) & (u < boundary.shape[1]) & (v >= 0) & (v < boundary.shape[0])
    if np.count_nonzero(visible) < len(ELLIPSE_ANGLES) // 2:
        return None
    edge_support = float(np.mean(boundary[v[visible], u[visible]] > 0))
    if fill_ratio < .45 or edge_support < .4:
        return None
    circularity = min(1.0, 4 * math.pi * area / cv2.arcLength(contour, True)**2)
    return ellipse, circularity, fill_ratio, edge_support


def best_material_candidate(candidates):
    return max(candidates, key=lambda item: (item.shape_score, item.area), default=None)


def draw_material_shape(image, contour, ellipse, color, *, show_contour=True):
    if show_contour or ellipse is None:
        cv2.polylines(image, [np.asarray(contour, dtype=np.int32)], True, (40, 195, 255), 2)
    if ellipse is not None:
        cv2.ellipse(image, ellipse, color, 2, cv2.LINE_AA)


class HsvMaterialDetector:
    def __init__(self, profile):
        self.profile = profile

    def detect(self, frame, coordinate_space, valid_mask=None, preview_color=None, *,
               target_color=None, selected_colors=None):
        """指定目标色时只提取该色轮廓，仍用其他色掩膜排除阈值冲突。"""
        profile = self.profile
        profile.check_image(frame, coordinate_space)
        x0, y0, x1, y1 = profile.roi or (0, 0, profile.width, profile.height)
        hsv = cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
        valid = None if valid_mask is None else valid_mask[y0:y1, x0:x1]
        masks = {}
        for color_id, bounds in profile.colors.items():
            if selected_colors is not None and color_id not in selected_colors:
                continue
            mask = bounds.mask(hsv)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, OPEN_KERNEL)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, CLOSE_KERNEL)
            if valid is not None:
                mask[~valid] = 0
            masks[color_id] = mask
        blobs = []
        conflicts = 0
        for color_id, mask in masks.items():
            if target_color is not None and color_id != target_color:
                continue
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            for contour in contours:
                area = cv2.contourArea(contour)
                if not profile.min_area <= area <= profile.max_area:
                    continue
                x, y, w, h = cv2.boundingRect(contour)
                filled = np.zeros((h, w), dtype=np.uint8)
                cv2.drawContours(filled, [contour], -1, 255, cv2.FILLED, offset=(-x, -y))
                inside = filled > 0
                if valid is not None and not valid[y:y+h, x:x+w][inside].all():
                    continue
                overlap_limit = .40 * np.count_nonzero(inside)
                if any(np.count_nonzero(other[y:y+h, x:x+w][inside]) > overlap_limit
                       for key, other in masks.items() if key != color_id):
                    conflicts += 1
                    continue
                measured = measure_ellipse(contour, mask, valid, area, profile)
                if measured is None:
                    short, long = sorted(cv2.minAreaRect(contour)[1])
                    if (short < profile.min_minor_axis or long > profile.max_major_axis or
                            long > 4 * short or area < .55 * short * long or
                            area < .75 * cv2.contourArea(cv2.convexHull(contour)) or
                            np.count_nonzero(mask[y:y+h, x:x+w][inside]) < .6 * np.count_nonzero(inside)):
                        continue
                    moments = cv2.moments(contour)
                    center = (x0 + moments["m10"] / moments["m00"], y0 + moments["m01"] / moments["m00"])
                    ellipse = None
                    circularity = fill_ratio = edge_support = shape_score = 0.0
                else:
                    ((cx, cy), diameters, angle), circularity, fill_ratio, edge_support = measured
                    center = (cx + x0, cy + y0)
                    ellipse = (center, diameters, angle)
                    shape_score = .15 * circularity + .35 * fill_ratio + .50 * edge_support
                points = tuple((int(u) + x0, int(v) + y0) for u, v in contour[:, 0])
                blobs.append(MaterialBlob(
                    MATERIAL_COLORS[color_id][0], color_id,
                    (x0 + x, y0 + y, x0 + x + w - 1, y0 + y + h - 1),
                    center, area, points, ellipse,
                    circularity, fill_ratio, edge_support, shape_score,
                ))
        preview = None
        if preview_color is not None:
            preview = np.zeros(frame.shape[:2], dtype=np.uint8)
            if preview_color in masks:
                preview[y0:y1, x0:x1] = masks[preview_color]
        return sorted(blobs, key=lambda blob: blob.center), preview, conflicts
