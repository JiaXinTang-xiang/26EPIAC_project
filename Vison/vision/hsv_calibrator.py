"""独立物料取色与识别工具。"""

import argparse
from collections import defaultdict, deque
from dataclasses import fields, replace
import json
import os
from pathlib import Path
from time import monotonic

import cv2
import numpy as np
from PySide6.QtCore import QLibraryInfo, QPoint, QRect, QSize, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QImage, QPainter, QPen, QPixmap
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QFormLayout, QGridLayout, QHBoxLayout,
    QLabel, QMainWindow, QPushButton, QSpinBox, QVBoxLayout, QWidget,
)

from Vison.vision.camera import CameraFrame, CameraStream
from Vison.vision.image_correction import ImageCorrection
from Vison.vision.light_controls import LightControls
from Vison.vision.material_colors import MATERIAL_COLORS
from Vison.vision.material_hsv import (
    DEFAULT_PROFILE, HsvMaterialDetector, HsvProfile, HsvRange, draw_material_shape,
    MaterialConfirmation, PICK_PROFILE_LABELS, estimate_range, pick_profile_path, sample_patch,
)
from Vison.vision.serial_link import SerialLink, VisionSession


class Preview(QWidget):
    selected = Signal(object, bool)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(400, 300)
        self.image = QImage()
        self.drag = None
        self.cursor = None
        self.region = None

    def sizeHint(self):
        return QSize(640, 480)

    def show_image(self, image):
        if image is None:
            self.image = QImage()
            self.drag = self.cursor = None
        else:
            height, width = image.shape[:2]
            format_ = QImage.Format.Format_BGR888 if image.ndim == 3 else QImage.Format.Format_Grayscale8
            self.image = QImage(image.data, width, height, image.strides[0], format_).copy()
        self.update()

    def image_rect(self):
        size = self.image.size().scaled(self.size(), Qt.AspectRatioMode.KeepAspectRatio)
        return QRect((self.width() - size.width()) // 2, (self.height() - size.height()) // 2,
                     size.width(), size.height())

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor("#15212a"))
        if self.image.isNull():
            return
        area = self.image_rect()
        painter.drawImage(area, self.image)
        painter.setPen(QPen(QColor("#43ebc9"), 2))
        if self.drag is not None:
            painter.drawRect(QRect(self.drag, self.cursor).normalized())
        elif self.region is not None:
            x0, y0, x1, y1 = self.region
            scale_x = area.width() / self.image.width()
            scale_y = area.height() / self.image.height()
            painter.drawRect(QRect(round(area.x() + x0 * scale_x), round(area.y() + y0 * scale_y),
                                   round((x1 - x0) * scale_x), round((y1 - y0) * scale_y)))

    def mousePressEvent(self, event):
        point = event.position().toPoint()
        if (event.button() == Qt.MouseButton.LeftButton and not self.image.isNull()
                and self.image_rect().contains(point)):
            self.drag = self.cursor = point
            self.update()

    def mouseMoveEvent(self, event):
        if self.drag is not None:
            point = event.position().toPoint()
            area = self.image_rect()
            self.cursor = QPoint(min(area.right(), max(area.left(), point.x())),
                                 min(area.bottom(), max(area.top(), point.y())))
            self.update()

    def mouseReleaseEvent(self, event):
        if self.drag is None or event.button() != Qt.MouseButton.LeftButton:
            return
        self.mouseMoveEvent(event)
        area = self.image_rect()
        scale_x, scale_y = self.image.width() / area.width(), self.image.height() / area.height()
        start, end = sorted((self.drag.x(), self.cursor.x()))
        top, bottom = sorted((self.drag.y(), self.cursor.y()))
        x0, x1 = (int((x - area.x()) * scale_x) for x in (start, end))
        y0, y1 = (int((y - area.y()) * scale_y) for y in (top, bottom))
        click = max(end - start, bottom - top) < 5
        if click:
            x0, y0, x1, y1 = x0 - 7, y0 - 7, x0 + 7, y0 + 7
        self.drag = self.cursor = None
        self.region = (max(0, x0), max(0, y0), min(self.image.width(), x1 + 1),
                       min(self.image.height(), y1 + 1))
        self.selected.emit(self.region, click)
        self.update()


class Calibrator(QMainWindow):
    def __init__(self, profile, path, stream, correction, picture, max_age, *, stages=None, serial_port=None):
        super().__init__()
        self.confirmation = MaterialConfirmation(max_age)
        self.setWindowTitle("物料 HSV 取色")
        self.resize(1190, 730)
        self.profile, self.path, self.stream, self.correction = profile, path, stream, correction
        self.stages = stages
        self.stage_key = "observation"
        session = VisionSession(poll_arm=False) if serial_port else None
        self.serial_link = SerialLink(serial_port, session) if session is not None else None
        self.light = LightControls(session)
        self.picture, self.max_age = picture, max_age
        self.samples = defaultdict(lambda: deque(maxlen=12))
        self.before_sampling = {}
        self.stage_samples = {}
        self.detector = HsvMaterialDetector(profile)
        self.packet = None
        self.sequence = None
        self.dirty = True
        self.editor_ready = False

        root = QWidget()
        self.setCentralWidget(root)
        layout = QHBoxLayout(root)
        images = QVBoxLayout()
        self.preview = Preview()
        self.mask = QLabel()
        self.mask.setMinimumHeight(158)
        self.mask.setAlignment(Qt.AlignmentFlag.AlignCenter)
        images.addWidget(self.preview, 3)
        images.addWidget(QLabel("所选颜色的二值掩膜"))
        images.addWidget(self.mask, 1)
        layout.addLayout(images, 3)

        side = QVBoxLayout()
        layout.addLayout(side, 1)
        if stages:
            self.stage = QComboBox()
            for key, label in PICK_PROFILE_LABELS.items():
                self.stage.addItem(label, key)
            self.stage.currentIndexChanged.connect(self.select_stage)
            side.addWidget(self.stage)
        side.addWidget(self.light)
        if profile.light_percent is not None:
            self.light.apply(profile.light_percent)
        self.color = QComboBox()
        for color_id, (_, name) in MATERIAL_COLORS.items():
            self.color.addItem(f"{color_id} · {name}", color_id)
        side.addWidget(self.color)
        self.freeze = QCheckBox("冻结画面")
        self.set_roi = QCheckBox("下一次拖框设为识别区")
        side.addWidget(self.freeze)
        side.addWidget(self.set_roi)
        instruction = QLabel("选颜色，点物料内部。拖框取样时，把物料色块放在框中央。")
        instruction.setWordWrap(True)
        side.addWidget(instruction)
        self.sample_info = QLabel()
        self.sample_info.setWordWrap(True)
        side.addWidget(self.sample_info)
        self.overlap_info = QLabel()
        self.overlap_info.setWordWrap(True)
        self.overlap_info.setStyleSheet("color: #c17424")
        side.addWidget(self.overlap_info)

        grid = QGridLayout()
        self.bounds = []
        for index, field in enumerate(fields(HsvRange)):
            control = QSpinBox()
            control.setRange(0, 179 if index < 2 else 255)
            control.setKeyboardTracking(False)
            control.valueChanged.connect(self.update_bounds)
            self.bounds.append(control)
            grid.addWidget(QLabel(field.name.upper()), index // 2, 2 * (index % 2))
            grid.addWidget(control, index // 2, 2 * (index % 2) + 1)
        side.addLayout(grid)

        form = QFormLayout()
        self.size_controls = []
        for title, number in (("最小面积 (px²)", profile.min_area), ("最大面积 (px²)", profile.max_area),
                              ("最小短轴直径 (px)", profile.min_minor_axis),
                              ("最大长轴直径 (px)", profile.max_major_axis)):
            control = QSpinBox()
            control.setRange(1, max(profile.width * profile.height, number))
            control.setValue(number)
            control.setKeyboardTracking(False)
            control.valueChanged.connect(self.update_sizes)
            form.addRow(title, control)
            self.size_controls.append(control)
        side.addLayout(form)

        for title, callback in (("撤销上次取样", self.undo_sample),
                                ("清除当前颜色", self.clear_color), ("清除识别区", self.clear_roi),
                                ("保存当前区阈值和亮度" if stages else "保存阈值", self.save)):
            button = QPushButton(title)
            button.clicked.connect(callback)
            side.addWidget(button)
        self.message = QLabel()
        self.message.setWordWrap(True)
        self.detections = QLabel()
        self.detections.setWordWrap(True)
        side.addWidget(self.message)
        side.addWidget(self.detections)
        side.addStretch()
        self.preview.selected.connect(self.sample)
        self.color.currentIndexChanged.connect(self.select_color)
        self.select_color()
        if stream is not None:
            stream.start()
        if self.serial_link is not None:
            self.serial_link.start()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(33)

    def select_stage(self, *_):
        if self.light.session is not None:
            self.profile.light_percent = self.light.percent
        self.stage_samples[self.stage_key] = self.samples, self.before_sampling
        self.stage_key = self.stage.currentData()
        self.profile, self.path = self.stages[self.stage_key]
        self.detector = HsvMaterialDetector(self.profile)
        self.samples, self.before_sampling = self.stage_samples.get(
            self.stage_key, (defaultdict(lambda: deque(maxlen=12)), {}),
        )
        self.confirmation.reset()
        self.set_roi.setChecked(False)
        self.preview.region = None
        for widget, value in zip(self.size_controls, (
            self.profile.min_area, self.profile.max_area, self.profile.min_minor_axis, self.profile.max_major_axis,
        )):
            widget.blockSignals(True)
            widget.setValue(value)
            widget.blockSignals(False)
        self.light.apply(self.profile.light_percent if self.profile.light_percent is not None else 50)
        self.freeze.setChecked(False)
        self.select_color()

    def select_color(self, *_):
        color_id = self.color.currentData()
        bounds = self.profile.colors.get(color_id)
        self.editor_ready = False
        for widget, value in zip(self.bounds, vars(bounds).values() if bounds else (0,) * 6):
            widget.setEnabled(bounds is not None)
            widget.setValue(value)
        self.editor_ready = True
        self.show_sample_info()
        self.show_overlap()
        self.dirty = True

    def show_sample_info(self, coverage=None):
        color_id = self.color.currentData()
        history = self.samples[color_id]
        if not history:
            self.sample_info.setText("已载入阈值，可重新取样" if color_id in self.profile.colors
                                     else "该颜色等待取样")
            return
        _, (h, s, v) = estimate_range(list(history), color_id)
        message = f"HSV 中位数  H={h if h is not None else '—'}  S={s}  V={v}\n已采样 {len(history)} 次"
        if coverage is not None:
            message += f" · 本次色块占采样框 {coverage:.0%}"
        self.sample_info.setText(message)

    def show_overlap(self):
        color_id = self.color.currentData()
        bounds = self.profile.colors.get(color_id)
        names = [MATERIAL_COLORS[other][1] for other, limits in self.profile.colors.items()
                 if other != color_id and bounds is not None and bounds.overlaps(limits)]
        self.overlap_info.setText(f"阈值与 {'、'.join(names)} 重叠" if names else "")

    def update_bounds(self, *_):
        if not self.editor_ready:
            return
        color_id = self.color.currentData()
        try:
            self.profile.colors[color_id] = HsvRange(*(widget.value() for widget in self.bounds))
        except ValueError as exc:
            self.message.setText(str(exc))
            return
        self.samples[color_id].clear()
        self.before_sampling.pop(color_id, None)
        self.sample_info.setText("手动阈值")
        self.show_overlap()
        self.message.clear()
        self.dirty = True

    def update_sizes(self, *_):
        low, high, short, long = (widget.value() for widget in self.size_controls)
        if low > high or short > long:
            self.message.setText("最小面积或直径不能大于对应上限")
            return
        self.profile.min_area, self.profile.max_area = low, high
        self.profile.min_minor_axis, self.profile.max_major_axis = short, long
        self.message.clear()
        self.dirty = True

    def sample(self, region, click):
        if self.set_roi.isChecked():
            if click or min(region[2] - region[0], region[3] - region[1]) < 10:
                self.message.setText("请拖框设置识别区")
                return
            self.profile.roi = region
            self.set_roi.setChecked(False)
            self.message.setText("已更新识别区")
            self.dirty = True
            return
        if self.packet is None:
            return
        color_id = self.color.currentData()
        history = self.samples[color_id]
        try:
            pixels = sample_patch(self.packet.image, region, self.packet.valid_mask, color_id=color_id)
            width, height = region[2] - region[0], region[3] - region[1]
            coverage = len(pixels) / (width * height)
            # 大小不同的框各保留至多约 600 个有效像素。
            pixels = pixels[::max(1, (len(pixels) + 599) // 600)]
            if len(pixels) < 25:
                raise ValueError("有效取样太少，请点物料内部或拖大采样框")
            bounds, _ = estimate_range([*history, pixels][-history.maxlen:], color_id)
        except ValueError as exc:
            self.message.setText(str(exc))
            return
        if not history:
            self.before_sampling[color_id] = self.profile.colors.get(color_id)
        history.append(pixels)
        self.profile.colors[color_id] = bounds
        self.select_color()
        self.show_sample_info(coverage)
        self.message.clear()

    def undo_sample(self):
        color_id = self.color.currentData()
        history = self.samples[color_id]
        if not history:
            self.message.setText("当前颜色没有可撤销的取样")
            return
        history.pop()
        if history:
            self.profile.colors[color_id], _ = estimate_range(list(history), color_id)
        else:
            original = self.before_sampling.pop(color_id, None)
            if original is None:
                self.profile.colors.pop(color_id, None)
            else:
                self.profile.colors[color_id] = original
        self.select_color()
        self.message.setText("已撤销上一次取样")

    def clear_color(self):
        color_id = self.color.currentData()
        self.samples[color_id].clear()
        self.before_sampling.pop(color_id, None)
        self.profile.colors.pop(color_id, None)
        self.select_color()

    def clear_roi(self):
        self.profile.roi = None
        self.set_roi.setChecked(False)
        self.preview.region = None
        self.dirty = True

    def save(self):
        try:
            if self.color.currentData() in self.profile.colors:
                HsvRange(*(widget.value() for widget in self.bounds))
            low, high, short, long = (widget.value() for widget in self.size_controls)
            if low > high or short > long:
                raise ValueError("最小面积或直径不能大于对应上限")
            if self.light.session is not None:
                self.profile.light_percent = self.light.percent
            self.profile.save(self.path)
        except (OSError, ValueError) as exc:
            self.message.setText(f"保存失败：{exc}")
        else:
            self.message.setText(f"已保存到 {self.path}")

    def refresh(self):
        self.light.refresh(monotonic())
        # 拖框时保留按下鼠标前显示的帧，采样位置与画面对应。
        if self.preview.drag is not None:
            return
        if self.stream is None:
            packet, error = self.picture, ""
        elif self.freeze.isChecked() and self.packet is not None:
            packet, error = None, ""
        else:
            packet, error = self.stream.snapshot()
            if packet is None or monotonic() - packet.timestamp > self.max_age:
                self.confirmation.reset()
                self.packet, self.sequence = None, None
                self.preview.show_image(None)
                self.mask.clear()
                self.detections.setText(error or "等待相机新帧")
                return
        new_frame = packet is not None and packet.sequence != self.sequence
        if new_frame:
            self.packet = self.correction.apply(packet) if self.correction else packet
            self.sequence = packet.sequence
            self.dirty = True
        if self.packet is None or not self.dirty:
            return
        self.dirty = False
        packet = self.packet
        color_id = self.color.currentData()
        blobs, mask, conflicts = self.detector.detect(packet.image, packet.coordinate_space,
                                                       packet.valid_mask, color_id)
        if self.stream is not None and not self.freeze.isChecked():
            blobs = self.confirmation.update(blobs, packet.sequence, packet.timestamp)
        else:
            self.confirmation.reset()
        display = packet.image.copy()
        if self.profile.roi is not None:
            x0, y0, x1, y1 = self.profile.roi
            cv2.rectangle(display, (x0, y0), (x1 - 1, y1 - 1), (255, 210, 40), 1)
        points = []
        for index, blob in enumerate(blobs):
            x0, y0, _, _ = blob.bbox
            point = tuple(round(value) for value in blob.center)
            ink = (105, 255, 100) if blob.competition_id == color_id else (20, 205, 255)
            draw_material_shape(display, blob.contour, blob.ellipse, ink)
            cv2.drawMarker(display, point, ink, cv2.MARKER_CROSS, 12, 2)
            if blob.ellipse is None:
                dimensions = "轮廓质心"
                axes_label = "CONTOUR"
            else:
                short, long = sorted(blob.ellipse[1])
                dimensions = f"短轴 {short:.1f} px · 长轴 {long:.1f} px"
                axes_label = f"{short:.1f}x{long:.1f} px"
            label = f"{blob.competition_id}  {blob.area:.0f} px^2  {axes_label}"
            text_width = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, .55, 1)[0][0]
            label_x = min(x0, max(0, display.shape[1] - text_width - 1))
            cv2.putText(display, label, (label_x, max(15, y0 - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, .55, ink, 1, cv2.LINE_AA)
            if index < 8:
                name = MATERIAL_COLORS[blob.competition_id][1]
                u, v = blob.center
                points.append(f"{name}  ({u:.1f}, {v:.1f}) px · 面积 {blob.area:.0f} px²\n"
                              f"{dimensions}")
        self.preview.show_image(display)
        # QLabel 展示等比缩放的二值掩膜。
        mask_image = QImage(mask.data, mask.shape[1], mask.shape[0], mask.strides[0],
                            QImage.Format.Format_Grayscale8)
        self.mask.setPixmap(QPixmap.fromImage(mask_image).scaled(
            280, 158, Qt.AspectRatioMode.KeepAspectRatio,
        ))
        summary = f"识别 {len(blobs)} 件" + (f" · 排除 {conflicts} 个颜色冲突候选" if conflicts else "")
        self.detections.setText("\n".join([summary, *points]))

    def closeEvent(self, event):
        self.timer.stop()
        if self.serial_link is not None:
            self.serial_link.close()
        if self.stream is not None:
            self.stream.close()
        event.accept()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).with_name("config.json"))
    parser.add_argument("--profile", type=Path, default=DEFAULT_PROFILE, help="HSV 阈值 JSON")
    parser.add_argument("--serial-port", help="机械臂 STM32 串口，用于控制补光灯")
    parser.add_argument("--fixed-pick", action="store_true", help="标定固定抓取的观察区和等待区，使用原图")
    parser.add_argument("--raw", action="store_true", help="使用相机原图")
    parser.add_argument("--image", type=Path, help="从本地图像标定，默认按原图处理")
    parser.add_argument("--corrected-image", action="store_true", help="指定 --image 已做过畸变矫正")
    args = parser.parse_args()
    if args.fixed_pick and args.corrected_image:
        parser.error("--fixed-pick 使用原图")
    if args.fixed_pick:
        args.raw = True
    if args.corrected_image and (args.image is None or args.raw):
        parser.error("--corrected-image 需要 --image，且和 --raw 互斥")
    try:
        cfg = json.loads(args.config.read_text(encoding="utf-8"))
        capture = cfg["capture"]
        width, height = capture["width"], capture["height"]
        space = "raw_image_px" if args.raw or (args.image and not args.corrected_image) else "undistorted_image_px"
        stream, correction, picture = None, None, None
        if args.image:
            image = cv2.imdecode(np.fromfile(args.image, dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError("无法读取图像")
            height, width = image.shape[:2]
            picture = CameraFrame(image, 0, monotonic(), space)
        else:
            device = cfg["cameras"]["work"]
            stream = CameraStream(device, width, height, capture["fps"], exposure_ms=capture.get("work_exposure_ms"))
            if not args.raw:
                path = args.config.parent / cfg["correction"]["work"]
                correction = ImageCorrection(path, width, height, device)
        stages = None
        profile_path = args.profile
        default_source = Path(__file__).with_name("material_hsv_default.json")
        source = default_source if args.fixed_pick and profile_path == DEFAULT_PROFILE and not profile_path.exists() else profile_path
        profile = HsvProfile.load(source) if source.exists() else HsvProfile(width, height, space, {})
        if args.fixed_pick:
            stages = {}
            for key in PICK_PROFILE_LABELS:
                path = pick_profile_path(args.profile, key)
                picked = HsvProfile.load(path) if path.exists() else replace(
                    profile, width=width, height=height, coordinate_space=space, colors=dict(profile.colors), roi=None,
                )
                if (picked.width, picked.height, picked.coordinate_space) != (width, height, space):
                    raise ValueError(f"{path} 的尺寸或坐标空间不匹配")
                stages[key] = picked, path
            profile, profile_path = stages["observation"]
        if (profile.width, profile.height, profile.coordinate_space) != (width, height, space):
            raise ValueError("阈值配置的分辨率或原图／矫正图类型不匹配，请指定对应的 --profile")
    except (OSError, KeyError, TypeError, ValueError, cv2.error) as exc:
        parser.exit(1, f"HSV 调试启动失败：{exc}\n")

    if "cv2" in Path(os.environ.get("QT_QPA_PLATFORM_PLUGIN_PATH", "")).parts:
        os.environ["QT_QPA_PLATFORM_PLUGIN_PATH"] = str(
            Path(QLibraryInfo.path(QLibraryInfo.LibraryPath.PluginsPath)) / "platforms",
        )
    if "cv2" in Path(os.environ.get("QT_QPA_FONTDIR", "")).parts:
        os.environ.pop("QT_QPA_FONTDIR")
    app = QApplication([])
    window = Calibrator(profile, profile_path, stream, correction, picture, capture["max_frame_age_s"],
                        stages=stages, serial_port=args.serial_port)
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
