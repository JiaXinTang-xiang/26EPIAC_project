"""识别算法及结构化结果：不打开相机、不访问串口，也不控制机构。"""

from dataclasses import asdict, dataclass
import re

import cv2
import numpy as np


# 显式按名称转换；模型补类/重排后不依赖 class_id + 1。
COLOR_IDS = {
    "red": 1, "yellow": 2, "blue": 3, "green": 4, "black": 5,
    "lightblue": 6, "light_blue": 6,
}
RING_IDS = {"ring1": 1, "ring2": 2, "ring3": 3}


@dataclass(frozen=True)
class Detection:
    """单件目标；bbox/center 单位 px，原图左上角为原点，u 右、v 下。

    center 仅为检测框中心，非已标定作业点；competition_id=None 表示
    测试/未知类别，不能据此向主控发送比赛颜色或靶号。
    """

    class_id: int
    name: str
    competition_id: int | None
    confidence: float
    bbox: tuple[float, float, float, float]
    center: tuple[float, float]
    point_method: str = "bbox_center_coarse"

    def to_dict(self):
        """转为可直接打印/JSON 序列化的调试结果。"""
        return asdict(self)


def make_detections(boxes, confidences, classes, names, mode, image_shape):
    """把 YOLO 原图框转成结果，过滤非有限/退化框，不筛选目标颜色。"""
    height, width = image_shape[:2]
    mapping = COLOR_IDS if mode == "material" else RING_IDS
    detections = []
    for box, confidence, class_value in zip(boxes, confidences, classes):
        values = np.asarray([*box, confidence, class_value], dtype=float)
        if not np.isfinite(values).all():
            continue
        class_id = int(class_value)
        name = str(names[class_id])
        x1, y1, x2, y2 = map(float, box)
        x1, x2 = np.clip([x1, x2], 0, width - 1)
        y1, y2 = np.clip([y1, y2], 0, height - 1)
        if x2 <= x1 or y2 <= y1:
            continue
        detections.append(Detection(
            class_id, name, mapping.get(name.lower()), float(confidence),
            (float(x1), float(y1), float(x2), float(y2)),
            (float((x1 + x2) / 2), float((y1 + y2) / 2)),
        ))
    return sorted(detections, key=lambda item: (item.center[0], item.center[1]))


class YoloDetector:
    """按模式缓存两个权重；每帧只推理当前模型，返回全部检测实例。"""

    def __init__(self, model_configs, inference):
        """配置由 main 解析，weights 须为已解析的绝对路径。"""
        self.configs = model_configs
        self.inference = inference
        self.models = {}

    def detect(self, frame, mode):
        """输入原始 BGR 图；Ultralytics 已把缩放/补边坐标还原到原图。"""
        if mode not in self.models:
            from ultralytics import YOLO

            weights = self.configs[mode]["weights"]
            model = YOLO(str(weights))
            self.models[mode] = model
        device = self.inference["device"]
        if device == "auto":
            import torch

            device = 0 if torch.cuda.is_available() else "cpu"
        result = self.models[mode].predict(
            frame, conf=self.configs[mode]["confidence"],
            imgsz=self.inference["image_size"], iou=self.inference["iou"],
            device=device, verbose=False,
        )[0]
        boxes = result.boxes
        return make_detections(
            boxes.xyxy.cpu().numpy(), boxes.conf.cpu().numpy(),
            boxes.cls.cpu().numpy(), result.names, mode, frame.shape,
        )


def parse_task_code(text):
    """严格校验 CCC+PPP+CCC+PPP；失败抛 ValueError，不拼接多帧内容。

    两批各三色不重复、颜色集合相同；位置组为 1/2/3 排列。
    返回四个独立列表，不把位置组混作颜色，也不在此规划抓放顺序。
    """
    if not re.fullmatch(r"[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}", text):
        raise ValueError("需要 CCC+PPP+CCC+PPP；颜色 1~6，靶号 1~3")
    first_colors, first_positions, second_colors, second_positions = (
        [int(char) for char in group] for group in text.split("+")
    )
    if len(set(first_colors)) != 3 or len(set(second_colors)) != 3:
        raise ValueError("每批三种颜色不能重复")
    if set(first_colors) != set(second_colors):
        raise ValueError("两批颜色集合必须相同")
    if set(first_positions) != {1, 2, 3} or set(second_positions) != {1, 2, 3}:
        raise ValueError("每组靶号必须是 1/2/3 的排列")
    return {
        "first_colors": first_colors, "first_positions": first_positions,
        "second_colors": second_colors, "second_positions": second_positions,
    }


class QrConfirmation:
    """连续新帧读取同一合法任务码后确认；丢码/冲突/超时立即撤销。"""

    def __init__(self, required_frames=3, max_gap_s=0.5):
        """required_frames 为连续帧数，max_gap_s 为观测间隔上限，秒。"""
        if required_frames < 1 or max_gap_s <= 0:
            raise ValueError("二维码确认帧数和间隔必须为正")
        self.required_frames = required_frames
        self.max_gap_s = max_gap_s
        self.reset()

    def reset(self):
        """切换模式、读帧失败时清空历史，不把旧确认当作当前读数。"""
        self.candidate = None
        self.count = 0
        self.last_time = None

    def update(self, texts, timestamp):
        """输入当前帧所有非空码和单调时间；只允许唯一合法完整任务码。"""
        unique = set(texts)
        if len(unique) != 1:
            self.reset()
            return {
                "status": "not_found" if not unique else "ambiguous",
                "valid": False, "confirmed": False, "text": None,
                "task": None, "confirmation_count": 0,
                "detail": "未读到二维码" if not unique else "同帧存在不同二维码",
            }
        text = next(iter(unique))
        try:
            task = parse_task_code(text)
        except ValueError as exc:
            self.reset()
            return {
                "status": "invalid", "valid": False, "confirmed": False,
                "text": text, "task": None, "confirmation_count": 0,
                "detail": str(exc),
            }
        continuous = (
            text == self.candidate and self.last_time is not None
            and 0 < timestamp - self.last_time <= self.max_gap_s
        )
        self.count = min(self.count + 1, self.required_frames) if continuous else 1
        self.candidate, self.last_time = text, timestamp
        confirmed = self.count >= self.required_frames
        return {
            "status": "confirmed" if confirmed else "confirming",
            "valid": True, "confirmed": confirmed, "text": text, "task": task,
            "confirmation_count": self.count, "detail": "",
        }


class QrDetector:
    """OpenCV 二维码解码；不使用 YOLO、不要求下载额外权重。"""

    def __init__(self, config):
        """config 包含 confirmation_frames、max_gap_s。"""
        self.decoder = cv2.QRCodeDetector()
        self.confirmation = QrConfirmation(
            config["confirmation_frames"], config["max_gap_s"],
        )

    def reset(self):
        """清除连续确认历史。"""
        self.confirmation.reset()

    def detect(self, frame, timestamp):
        """返回当前帧任务状态和可绘制角点；解码异常由主流程处理。"""
        found, decoded, points, _ = self.decoder.detectAndDecodeMulti(frame)
        texts = [text for text in decoded if text] if found else []
        if not texts:
            # 单码路径对部分小尺寸二维码更有效，作为同帧兜底。
            text, single_points, _ = self.decoder.detectAndDecode(frame)
            if text:
                texts = [text]
                points = single_points
        result = self.confirmation.update(texts, timestamp)
        result["polygons"] = (
            np.asarray(points).reshape(-1, 4, 2).tolist()
            if points is not None else []
        )
        return result
