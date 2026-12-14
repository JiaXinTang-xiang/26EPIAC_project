"""MaixCAM Pro 三圆环独立实时测试，不导入 main.py、不使用 UART/OCR。

参考 cyqm_vision_gongxun 的 code/ring_station_detector.py：
灰度/高斯/Canny -> 椭圆轮廓 -> 同心聚类/直径层 -> 三环几何组合 -> 多帧稳定。
三个圆心均来自当前图像的实际检测；缺少任意一个环时不推算其坐标。

在 MaixVision 中单独运行本文件。参数均在下方；需要三个圆环同时进入画面。
编号默认从左到右；圆环被遮挡后会清除稳定证据，不锁存旧坐标。
本测试使用原始 MIPI 图像，不套用参考工程 USB 相机的畸变/毫米标定。
采用 640x360 (16:9) 全视野采集，整幅缩到 320x180 再检测。
MaixCAM Pro 的 16:9 传感器在 320x240 (4:3) 输出时会居中裁窄视野。
像素参数/输出坐标以检测图为单位，不能直接照搬参考工程 1280x720 数值。
预览为完整 320x180 图像，底部 60 像素显示信息，不裁图、不用信息条遮图。
屏幕英文诊断对应：NO ELLIPSES 无椭圆；NEED 3 RINGS 候选不足；
NO VALID TRIPLE 三环几何不符；LOW CONF 置信度不足；UNBALANCED 间距不符；
COLLECTING 等待帧数；JITTER 圆心抖动；STABLE 稳定。
对准测试：青色虚线/十字为目标，紫色连线为检测结果；先 ROTATE 再 CENTER。
WAIT 等待可靠三环；HOLD 连续确认；ALIGNED 已在容差内连续多帧。
A 是实际连线角度减目标角度；X/Y 是 R2 减目标点，右/下为正，单位为检测图像素。
对准误差/预览使用当前帧圆心，多帧中值仅用于稳定性判定，不掩盖本帧超差。
默认目标为检测图中心 (160,90)，仅供观察，后续应标定夹爪对应点。
这些是图像误差，不是底盘运动方向；本文件不发送车身控制命令。
"""
from collections import deque
from itertools import combinations
import math
import time

import cv2
import numpy as np

# =============================================================================
# 现场调参：仅用于此独立测试，不影响主程序。
# =============================================================================
W, H, FPS = 320, 240, 30
CAPTURE_W, CAPTURE_H = 640, 360    # 关键：保持传感器 16:9，避免 4:3 横向裁剪
DETECT_WIDTH = 320                # 整幅等比例缩小；提高到 480 可保留细线但增加计算量
RING1_SIDE = "left"              # "left" 或 "right"，只决定端点编号
USE_CLAHE = False                 # 默认同参考流程，光照不均时可尝试 True
CANNY_LOW, CANNY_HIGH = 60, 160
BLUR_SIZE, BLUR_SIGMA = 3, 0.8     # 低分辨率用 3x3，减少细环边缘被抹掉
MIN_CONTOUR_POINTS = 12
MIN_MINOR_AXIS_PX = 8.0           # 椭圆直径，不是半径
MAX_MAJOR_AXIS_PX = 140.0
MIN_ELLIPSE_ASPECT = 0.25
CENTER_CLUSTER_RADIUS_PX = 5.5    # 参考 22px / 4；太大会合并邻近物体
DIAMETER_BAND_GAP_PX = 1.25       # 参考 5px / 4；区分不同直径层
MIN_CLUSTER_SUPPORT = 5          # 一个环至少有这么多条椭圆轮廓
MIN_DIAMETER_BANDS = 4            # 多条同心线；单独一条圆线通常不够
MIN_STATION_SPAN_RATIO = 0.14     # 两端圆心跨度 / 全帧宽度
MAX_COLLINEARITY_ERROR_RATIO = 0.07
SPACING_RATIO_RANGE = (0.85, 1.15)  # R1-R2 间距 / R2-R3 间距
MIN_CONFIDENCE = 0.80             # 参考为 .90；320x240 先放宽供观察
STABLE_FRAMES = 3
MAX_CENTER_JITTER_PX = 1.5        # 所有三环/所有窗口帧相对中值的最大距离
ROI_MARGIN_PX = 25
ROI_FALLBACK_AFTER_FAILURES = 2
MAX_OBSERVATIONS = 120            # 限制嵌入式聚类/组合的开销
MAX_CONTOURS = 160                # 忙乱背景下限制拟合次数
MAX_RING_CANDIDATES = 12
SHOW_EDGES = False                # True: 用全帧 Canny 作背景，叠加结果
SHOW_ALL_CANDIDATES = False        # 需要诊断时打开，平时减少绘制开销
PRINT_EVERY_N_FRAMES = 30
FRAME_TIMEOUT_MS = 1500
# 对准目标均以检测图坐标为单位，不含底部 60px 信息区。
ALIGN_TARGET_CENTER = None        # None=检测图中心；标定后可写 (x, y)，例如 (160, 90)
ALIGN_TARGET_YAW_DEG = 0.0         # 0=水平；安装存在固定偏角时可标定此值
ALIGN_YAW_TOLERANCE_DEG = 0.5
ALIGN_X_TOLERANCE_PX = 2.0
ALIGN_Y_TOLERANCE_PX = 2.0
ALIGN_CONFIRM_FRAMES = 3          # 检测稳定之后，再连续这么多帧同时满足角度/位置
# =============================================================================


def prepare_detection_frame(frame):
    """整幅等比例缩小，不裁边；返回独立像素存储，供释放相机缓冲后使用。"""
    height, width = frame.shape[:2]
    target_w = min(DETECT_WIDTH, width)
    target_h = max(1, int(round(height * target_w / float(width))))
    if (target_w, target_h) == (width, height):
        return frame.copy()
    return cv2.resize(frame, (target_w, target_h), interpolation=cv2.INTER_AREA)


def extract_observations(frame, clahe=None):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    if clahe is not None:
        gray = clahe.apply(gray)
    blur = cv2.GaussianBlur(gray, (BLUR_SIZE, BLUR_SIZE), BLUR_SIGMA)
    edges = cv2.Canny(blur, CANNY_LOW, CANNY_HIGH)
    # SIMPLE 保留轮廓转折点，避免对直线上的大量重复点做椭圆拟合。
    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    observations = []
    for contour in sorted(contours, key=len, reverse=True)[:MAX_CONTOURS]:
        if len(contour) < max(5, MIN_CONTOUR_POINTS):
            continue
        _, _, box_w, box_h = cv2.boundingRect(contour)
        if min(box_w, box_h) < 4:
            continue
        try:
            center, axes, angle = cv2.fitEllipse(contour)
        except cv2.error:
            continue
        values = np.asarray((*center, *axes, angle), dtype=np.float64)
        if not np.all(np.isfinite(values)):
            continue
        major, minor = max(axes), min(axes)
        if minor < MIN_MINOR_AXIS_PX or major > MAX_MAJOR_AXIS_PX:
            continue
        if minor / major < MIN_ELLIPSE_ASPECT:
            continue
        observations.append({"center": np.asarray(center, dtype=np.float64),
                             "axes": axes, "angle": float(angle), "major": major})
        if len(observations) >= MAX_OBSERVATIONS:
            break
    return observations, edges


def cluster_observations(observations):
    """参考工程的并查集聚类，同一环的多条同心轮廓合并成一个候选。"""
    parent = list(range(len(observations)))

    def root(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    if observations:
        centers = np.asarray([item["center"] for item in observations])
        dx = centers[:, 0, None] - centers[None, :, 0]
        dy = centers[:, 1, None] - centers[None, :, 1]
        nearby = np.tril(dx * dx + dy * dy <= CENTER_CLUSTER_RADIUS_PX ** 2, -1)
        firsts, seconds = np.nonzero(nearby)
        # 保留参考算法的并查集合并语义，只对实际近邻执行 Python 循环。
        for first, second in zip(firsts.tolist(), seconds.tolist()):
            parent[root(second)] = root(first)
    groups = {}
    for index, observation in enumerate(observations):
        groups.setdefault(root(index), []).append(observation)
    candidates = []
    for group in groups.values():
        diameters = sorted(item["major"] for item in group)
        bands = []
        for diameter in diameters:
            if not bands or diameter - bands[-1] > DIAMETER_BAND_GAP_PX:
                bands.append(diameter)
        if len(group) < MIN_CLUSTER_SUPPORT or len(bands) < MIN_DIAMETER_BANDS:
            continue
        center = np.median(np.asarray([item["center"] for item in group]), axis=0)
        effective = float(np.median(diameters[-min(4, len(diameters)):]))
        centered = [item for item in group
                    if math.hypot(float(item["center"][0] - center[0]),
                                  float(item["center"][1] - center[1])) <= max(1.5, effective * .08)]
        outer = max(centered or group, key=lambda item: item["major"])
        candidates.append({"center": center, "axes": outer["axes"],
                           "angle": outer["angle"], "diameter": effective,
                           "support": len(group), "bands": len(bands)})
    return sorted(candidates, key=lambda item: (item["support"], item["bands"]),
                  reverse=True)[:MAX_RING_CANDIDATES]


def select_triple(candidates, full_width):
    """三环跨度、共线性和尺寸/间距打分；三环均实测，不由 P2 外推。"""
    best = None
    points = [(float(item["center"][0]), float(item["center"][1])) for item in candidates]
    pair_distances = {}
    for a in range(len(points)):
        for b in range(a):
            pair_distances[a, b] = math.hypot(points[a][0] - points[b][0], points[a][1] - points[b][1])
    for indices in combinations(range(len(candidates)), 3):
        triple = tuple(candidates[i] for i in indices)
        span, first, third = max((pair_distances[indices[a], indices[b]], a, b)
                                for a in range(3) for b in range(a))
        if span < full_width * MIN_STATION_SPAN_RATIO or span < 1e-6:
            continue
        middle = 3 - first - third
        p0, p1, p2 = (points[indices[i]] for i in (first, middle, third))
        dx, dy = p2[0] - p0[0], p2[1] - p0[1]
        ox, oy = p1[0] - p0[0], p1[1] - p0[1]
        fraction = (ox * dx + oy * dy) / (span * span)
        collinearity = abs(dx * oy - dy * ox) / (span * span)
        if not .2 < fraction < .8 or collinearity > MAX_COLLINEARITY_ERROR_RATIO:
            continue
        end1, end3 = sorted((triple[first], triple[third]), key=lambda item: item["center"][0],
                            reverse=RING1_SIDE == "right")
        ordered = (end1, triple[middle], end3)
        spacing12 = math.hypot(float(ordered[1]["center"][0] - end1["center"][0]),
                               float(ordered[1]["center"][1] - end1["center"][1]))
        spacing23 = math.hypot(float(end3["center"][0] - ordered[1]["center"][0]),
                               float(end3["center"][1] - ordered[1]["center"][1]))
        ratio = spacing12 / spacing23
        balance = abs(math.log(ratio))
        penalty = 0.0
        for item, spacing in zip(ordered, (spacing12, (spacing12 + spacing23) / 2, spacing23)):
            size = item["diameter"] / spacing
            penalty += max(0.0, .25 - size) + max(0.0, size - 1.10)
        score = (8 * collinearity + .35 * balance + 2 * penalty
                 - .015 * sum(item["support"] for item in ordered))
        if best is None or score < best[0]:
            geometry = math.exp(-10 * collinearity - .5 * balance)
            confidence = (.55 * geometry + .25 * min(1.0, min(i["support"] for i in ordered) / 10.0)
                          + .20 * min(1.0, min(i["bands"] for i in ordered) / 6.0))
            best = (score, ordered, ratio, confidence, collinearity)
    return best


class ThreeRingDetector:
    def __init__(self):
        self.samples = deque(maxlen=STABLE_FRAMES)
        self.roi = None
        self.roi_failures = 0
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)) if USE_CLAHE else None

    def _search(self, frame, roi=None):
        x0, y0, x1, y1 = roi if roi is not None else (0, 0, frame.shape[1], frame.shape[0])
        started = time.perf_counter()
        observations, local_edges = extract_observations(frame[y0:y1, x0:x1], self.clahe)
        extracted = time.perf_counter()
        candidates = cluster_observations(observations)
        clustered = time.perf_counter()
        for candidate in candidates:
            candidate["center"] += np.asarray((x0, y0))
        edges = None
        if SHOW_EDGES:
            edges = np.zeros(frame.shape[:2], np.uint8)
            edges[y0:y1, x0:x1] = local_edges
        selection = select_triple(candidates, frame.shape[1])
        timings = {"extract": (extracted - started) * 1000,
                   "cluster": (clustered - extracted) * 1000,
                   "triple": (time.perf_counter() - clustered) * 1000}
        return selection, candidates, edges, len(observations), timings

    def detect(self, frame):
        started = time.perf_counter()
        selection, candidates, edges, count, timings = self._search(frame, self.roi)
        scope = "ROI" if self.roi is not None else "FULL"
        if self.roi is not None and selection is None:
            self.roi_failures += 1
            if self.roi_failures >= ROI_FALLBACK_AFTER_FAILURES:
                self.roi = None
                self.roi_failures = 0
                selection, candidates, edges, count, fallback_times = self._search(frame)
                timings = {key: value + fallback_times[key] for key, value in timings.items()}
                scope = "FULL"
        elif selection is not None:
            self.roi_failures = 0
        result = {"detected": False, "stable": False, "centers": (), "ellipses": (),
                  "raw_centers": (), "raw_yaw_deg": 0.0,
                  "confidence": 0.0, "yaw_deg": 0.0, "spacing_ratio": 0.0,
                  "jitter": 0.0, "samples": 0, "scope": scope, "roi": self.roi,
                  "candidates": candidates, "edges": edges, "observations": count,
                  "processing_ms": 0.0, "stage_ms": timings, "reason": "NO VALID TRIPLE"}
        if selection is None:
            self.samples.clear()
            if count == 0:
                result["reason"] = "NO ELLIPSES"
            elif len(candidates) < 3:
                result["reason"] = "NEED 3 RINGS"
        else:
            _, ordered, ratio, confidence, _ = selection
            raw_centers = np.asarray([item["center"] for item in ordered])
            raw_delta = raw_centers[2] - raw_centers[0]
            raw_yaw = (math.degrees(math.atan2(raw_delta[1], raw_delta[0])) + 90) % 180 - 90
            result.update(detected=True, centers=tuple(tuple(p) for p in raw_centers),
                          raw_centers=tuple(tuple(p) for p in raw_centers), raw_yaw_deg=raw_yaw,
                          ellipses=ordered, spacing_ratio=ratio, confidence=confidence)
            if confidence < MIN_CONFIDENCE or not SPACING_RATIO_RANGE[0] <= ratio <= SPACING_RATIO_RANGE[1]:
                self.samples.clear()
                result["reason"] = "LOW CONF" if confidence < MIN_CONFIDENCE else "UNBALANCED"
                # Low-quality candidates must not trap subsequent searches in their ROI.
                self.roi = None
            else:
                margin = ROI_MARGIN_PX + max(max(i["axes"]) for i in ordered) / 2.0
                self.roi = (max(0, int(math.floor(raw_centers[:, 0].min() - margin))),
                            max(0, int(math.floor(raw_centers[:, 1].min() - margin))),
                            min(frame.shape[1], int(math.ceil(raw_centers[:, 0].max() + margin))),
                            min(frame.shape[0], int(math.ceil(raw_centers[:, 1].max() + margin))))
                self.samples.append(raw_centers.copy())
                stack = np.asarray(self.samples)
                centers = np.median(stack, axis=0)
                jitter = float(np.max(np.linalg.norm(stack - centers, axis=2)))
                stable = len(self.samples) == STABLE_FRAMES and jitter <= MAX_CENTER_JITTER_PX
                result.update(centers=tuple(tuple(p) for p in centers), stable=stable,
                              jitter=jitter, samples=len(self.samples))
                result["reason"] = ("STABLE" if stable else "COLLECTING" if len(self.samples) < STABLE_FRAMES else "JITTER")
            centers = np.asarray(result["centers"])
            delta = centers[2] - centers[0]
            # Direction of the actual line, independent of left/right numbering.
            result["yaw_deg"] = (math.degrees(math.atan2(delta[1], delta[0])) + 90) % 180 - 90
        result["roi"] = self.roi
        result["processing_ms"] = (time.perf_counter() - started) * 1000.0
        return result


class RingAlignmentTracker:
    """只计算当前图像的对准状态；不锁存成功，不生成任何底盘指令。"""

    def __init__(self, target_center=ALIGN_TARGET_CENTER, target_yaw_deg=ALIGN_TARGET_YAW_DEG):
        self.target_center = target_center
        self.target_yaw_deg = float(target_yaw_deg)
        if (not math.isfinite(self.target_yaw_deg) or ALIGN_CONFIRM_FRAMES < 1 or
                not all(math.isfinite(v) and v >= 0 for v in
                        (ALIGN_YAW_TOLERANCE_DEG, ALIGN_X_TOLERANCE_PX, ALIGN_Y_TOLERANCE_PX))):
            raise ValueError("Check ALIGN target angle, tolerances and confirmation frames")
        self.count = 0
        self.frame_size = None

    def update(self, result, frame_shape):
        height, width = frame_shape[:2]
        target = ((width / 2.0, height / 2.0) if self.target_center is None
                  else tuple(float(v) for v in self.target_center))
        if (len(target) != 2 or not all(math.isfinite(v) for v in target) or
                not (0 <= target[0] < width and 0 <= target[1] < height)):
            raise ValueError("ALIGN_TARGET_CENTER must be inside the detection image")
        if self.frame_size != (width, height):
            self.count = 0
            self.frame_size = (width, height)
        alignment = {"target": target, "target_yaw_deg": self.target_yaw_deg,
                     "error_x": None, "error_y": None, "error_yaw_deg": None,
                     "angle_ok": False, "center_ok": False, "valid": False,
                     "aligned": False, "state": "WAIT", "count": 0,
                     "required": ALIGN_CONFIRM_FRAMES}
        # stable 仍需多帧检查，但容差必须看当前帧，避免中值滞后保留 ALIGNED。
        centers = np.asarray(result.get("raw_centers", result["centers"]), dtype=np.float64)
        measured_yaw = result.get("raw_yaw_deg", result["yaw_deg"])
        geometry_ok = (result["detected"] and centers.shape == (3, 2) and
                       np.all(np.isfinite(centers)) and math.isfinite(measured_yaw))
        if geometry_ok:
            ex, ey = float(centers[1, 0] - target[0]), float(centers[1, 1] - target[1])
            # 圆环连线无方向：交换 R1/R3 不改变偏差，跨 +/-90 度也取最近角度。
            angle_error = (measured_yaw - self.target_yaw_deg + 90.0) % 180.0 - 90.0
            alignment.update(error_x=ex, error_y=ey, error_yaw_deg=angle_error,
                             angle_ok=abs(angle_error) <= ALIGN_YAW_TOLERANCE_DEG,
                             center_ok=(abs(ex) <= ALIGN_X_TOLERANCE_PX and
                                        abs(ey) <= ALIGN_Y_TOLERANCE_PX))
        valid = (geometry_ok and result["stable"] and
                 math.isfinite(result["confidence"]) and result["confidence"] >= MIN_CONFIDENCE and
                 SPACING_RATIO_RANGE[0] <= result["spacing_ratio"] <= SPACING_RATIO_RANGE[1])
        alignment["valid"] = bool(valid)
        if not valid:
            self.count = 0
        elif not alignment["angle_ok"]:
            self.count = 0
            alignment["state"] = "ROTATE"
        elif not alignment["center_ok"]:
            self.count = 0
            alignment["state"] = "CENTER"
        else:
            self.count = min(self.count + 1, ALIGN_CONFIRM_FRAMES)
            alignment["aligned"] = self.count >= ALIGN_CONFIRM_FRAMES
            alignment["state"] = "ALIGNED" if alignment["aligned"] else "HOLD"
        alignment["count"] = self.count
        return alignment


def draw_alignment_reference(view, alignment):
    """参考线及目标十字只画在预览副本，不能参与下一帧检测。"""
    target = tuple(int(round(v)) for v in alignment["target"])
    color = (0, 255, 0) if alignment["aligned"] else (255, 255, 0)
    angle = math.radians(alignment["target_yaw_deg"])
    dx, dy = math.cos(angle), math.sin(angle)
    # 虚线避免完全盖住同位置的实际三环连线；OpenCV 会裁掉越界线段。
    extent = int(math.hypot(*view.shape[:2]))
    for distance in range(-extent, extent, 12):
        start = (int(round(target[0] + distance * dx)), int(round(target[1] + distance * dy)))
        end = (int(round(target[0] + (distance + 6) * dx)),
               int(round(target[1] + (distance + 6) * dy)))
        cv2.line(view, start, end, color, 1)
    tx, ty = alignment["target"]
    cv2.rectangle(view, (int(round(tx - ALIGN_X_TOLERANCE_PX)), int(round(ty - ALIGN_Y_TOLERANCE_PX))),
                  (int(round(tx + ALIGN_X_TOLERANCE_PX)), int(round(ty + ALIGN_Y_TOLERANCE_PX))), color, 1)
    cv2.drawMarker(view, target, color, cv2.MARKER_CROSS, 14, 1)
    if alignment["error_x"] is not None:
        current = (int(round(tx + alignment["error_x"])), int(round(ty + alignment["error_y"])))
        cv2.line(view, current, target, (0, 220, 255), 1)


def draw_ellipse(frame, item, color, thickness=1):
    # Maix OpenCV: use the explicit axes overload rather than RotatedRect.
    center = tuple(int(round(v)) for v in item["center"])
    radii = tuple(max(1, int(round(v / 2.0))) for v in item["axes"])
    cv2.ellipse(frame, center, radii, item["angle"], 0, 360, color, thickness)


def draw_result(frame, result, fps):
    view = cv2.cvtColor(result["edges"], cv2.COLOR_GRAY2BGR) if SHOW_EDGES else frame.copy()
    # 主循环传入有连续帧历史的结果；单独调用绘图时只作本帧评估。
    alignment = result.get("alignment")
    if alignment is None:
        alignment = RingAlignmentTracker().update(result, frame.shape)
    if SHOW_ALL_CANDIDATES:
        for candidate in result["candidates"]:
            draw_ellipse(view, candidate, (120, 120, 120))
    if result["roi"] is not None:
        x0, y0, x1, y1 = result["roi"]
        cv2.rectangle(view, (x0, y0), (x1 - 1, y1 - 1), (120, 100, 0), 1)
    if result["detected"]:
        points = [tuple(int(round(v)) for v in center)
                  for center in result.get("raw_centers", result["centers"])]
        cv2.polylines(view, [np.asarray(points, np.int32)], False, (255, 0, 255), 1)
        for index, (point, ellipse, color) in enumerate(zip(
                points, result["ellipses"], ((0, 180, 255), (0, 255, 0), (255, 160, 0))), 1):
            draw_ellipse(view, ellipse, color, 2)
            cv2.drawMarker(view, point, color, cv2.MARKER_CROSS, 10, 1)
            cv2.putText(view, "R%d" % index, (point[0] + 5, point[1] - 7),
                        cv2.FONT_HERSHEY_SIMPLEX, .40, color, 1)
    draw_alignment_reference(view, alignment)
    # 完整图像等比例放入 320x180，上下信息不覆盖传感器画面。
    canvas = np.zeros((H, W, 3), np.uint8)
    viewport_h = H - 60
    scale = min(W / float(view.shape[1]), viewport_h / float(view.shape[0]))
    vw, vh = int(round(view.shape[1] * scale)), int(round(view.shape[0] * scale))
    if (vw, vh) != (view.shape[1], view.shape[0]):
        view = cv2.resize(view, (vw, vh), interpolation=cv2.INTER_AREA)
    x0, y0 = (W - vw) // 2, (viewport_h - vh) // 2
    canvas[y0:y0 + vh, x0:x0 + vw] = view
    pipeline = result.get("pipeline_ms", {})
    error_text = "A=--- X=--- Y=---" if alignment["error_x"] is None else (
        "A=%+.2fdeg X=%+.1f Y=%+.1fpx" %
        (alignment["error_yaw_deg"], alignment["error_x"], alignment["error_y"]))
    target_text = "TO=%.1f,%.1f" % alignment["target"]
    center_text = ("R2=%.1f,%.1f " % (alignment["target"][0] + alignment["error_x"],
                                     alignment["target"][1] + alignment["error_y"])
                   if alignment["error_x"] is not None else "R2=--- ")
    lines = ("%s %d/%d %s" % (alignment["state"], alignment["count"],
                                  alignment["required"], result["reason"]),
             error_text,
             center_text + target_text,
             "C=%.2f J=%.1f F=%.1f T=%.1fms" %
             (result["confidence"], result["jitter"], fps, result["processing_ms"]),
             "E=%.1f G=%.1f P=%.1f PRE=%.1f" %
             (result["stage_ms"]["extract"], result["stage_ms"]["cluster"],
              result["stage_ms"]["triple"], pipeline.get("prepare", 0)))
    for index, text in enumerate(lines):
        cv2.putText(canvas, text, (3, viewport_h + 11 + index * 12), cv2.FONT_HERSHEY_SIMPLEX, .32,
                    (0, 255, 0) if alignment["aligned"] else (0, 220, 255), 1)
    return canvas


def main():
    from maix import app, camera, display, image as maix_image
    if RING1_SIDE not in ("left", "right") or STABLE_FRAMES < 2:
        raise ValueError("Check RING1_SIDE and STABLE_FRAMES")
    cam = disp = sensor_frame = borrowed = frame = preview = view = None
    detector = ThreeRingDetector()
    aligner = RingAlignmentTracker()
    print("三圆环全视野测试: MIPI %dx%d -> 检测宽%d，Ctrl+C 退出。" % (CAPTURE_W, CAPTURE_H, DETECT_WIDTH))
    print("编号方向=%s；像素阈值在文件顶部；不使用 OCR、UART 或参考相机标定。" % RING1_SIDE)
    print("对准测试: 先角度再 R2 中心；A/X/Y 为图像误差，右/下为正，不是底盘指令。")
    print("目标=%s 目标角=%.2f 容差=%.2fdeg/%.1fpx/%.1fpx 连续=%d帧" %
          ("检测图中心" if ALIGN_TARGET_CENTER is None else str(ALIGN_TARGET_CENTER),
           ALIGN_TARGET_YAW_DEG, ALIGN_YAW_TOLERANCE_DEG, ALIGN_X_TOLERANCE_PX,
           ALIGN_Y_TOLERANCE_PX, ALIGN_CONFIRM_FRAMES))
    try:
        disp = display.Display()
        cam = camera.Camera(CAPTURE_W, CAPTURE_H, maix_image.Format.FMT_BGR888, fps=FPS, buff_num=1)
        frames = 0
        last_reason = None
        last_alignment_state = None
        last_frame = previous = time.monotonic()
        measured_fps = 0.0
        last_show_ms = 0.0
        while not app.need_exit():
            sensor_frame = cam.read(block=False)
            if sensor_frame is None:
                if (time.monotonic() - last_frame) * 1000 >= FRAME_TIMEOUT_MS:
                    raise RuntimeError("MIPI camera frame timeout")
                time.sleep(.005)
                continue
            last_frame = time.monotonic()
            prep_started = time.perf_counter()
            # 借用采集帧，只把缩小后的检测图保存成独立内存。
            borrowed = maix_image.image2cv(sensor_frame, ensure_bgr=False, copy=False)
            frame = prepare_detection_frame(borrowed)
            borrowed = None
            sensor_frame = None
            prepare_ms = (time.perf_counter() - prep_started) * 1000
            result = detector.detect(frame)
            result["alignment"] = aligner.update(result, frame.shape)
            result["pipeline_ms"] = {"prepare": prepare_ms, "show": last_show_ms}
            now = time.monotonic()
            instant_fps = 1.0 / max(1e-6, now - previous)
            previous = now
            measured_fps = instant_fps if not frames else .2 * instant_fps + .8 * measured_fps
            view = draw_result(frame, result, measured_fps)
            show_started = time.perf_counter()
            # view 自有内存且 disp.show 返回前保持存活，避免额外全帧拷贝。
            preview = maix_image.cv2image(view, bgr=True, copy=False)
            disp.show(preview)
            preview = None
            last_show_ms = (time.perf_counter() - show_started) * 1000
            frames += 1
            alignment = result["alignment"]
            if (frames % PRINT_EVERY_N_FRAMES == 0 or result["reason"] != last_reason or
                    alignment["state"] != last_alignment_state):
                print("%s ell=%d rings=%d conf=%.3f n=%d/%d jitter=%.2f yaw=%.2f scope=%s t=%.1fms centers=%s" %
                      (result["reason"], result["observations"], len(result["candidates"]),
                       result["confidence"], result["samples"], STABLE_FRAMES, result["jitter"],
                       result["yaw_deg"], result["scope"], result["processing_ms"], result["centers"]))
                print("TIMING extract=%.1f cluster=%.1f triple=%.1f prepare=%.1f show=%.1fms" %
                      (result["stage_ms"]["extract"], result["stage_ms"]["cluster"],
                       result["stage_ms"]["triple"], prepare_ms, last_show_ms))
                print("ALIGN %s valid=%s n=%d/%d target=%s angle=%s ex=%s ey=%s" %
                      (alignment["state"], alignment["valid"], alignment["count"], alignment["required"],
                       alignment["target"], alignment["error_yaw_deg"], alignment["error_x"],
                       alignment["error_y"]))
                last_reason = result["reason"]
                last_alignment_state = alignment["state"]
    except KeyboardInterrupt:
        print("停止三圆环测试")
    finally:
        sensor_frame = borrowed = frame = preview = view = None
        if cam is not None:
            for name in ("close", "deinit", "stop"):
                close = getattr(cam, name, None)
                if close is not None:
                    close()
                    break
        cam = disp = None


if __name__ == "__main__":
    main()
