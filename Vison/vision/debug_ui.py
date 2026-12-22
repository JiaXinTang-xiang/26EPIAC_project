"""PySide6 视觉调试台，通过可选串口调试机械臂台架跟随和抓取。"""

import argparse
from dataclasses import replace
from math import ceil, floor
import os
from pathlib import Path
from threading import Lock
from time import monotonic

from PySide6.QtCore import QEvent, QLibraryInfo, QPointF, QRectF, Qt, QThread, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QFontDatabase, QImage, QPainter, QPen
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QFrame, QHeaderView, QHBoxLayout, QLabel,
    QMainWindow, QPushButton, QScrollArea, QSizePolicy, QStackedWidget, QTabBar, QTableWidget,
    QTableWidgetItem, QVBoxLayout, QWidget,
)

import cv2

from Vison.vision.camera import CameraFrame, CameraStream
from Vison.vision.fixed_pick_debug import FixedPickPanel
from Vison.vision.hsv_calibrator import Calibrator
from Vison.vision.image_correction import ImageCorrection
from Vison.vision.light_controls import LightControls
from Vison.vision.material_colors import MATERIAL_COLORS
from Vison.vision.material_hsv import DEFAULT_PROFILE, HsvMaterialDetector, HsvProfile, MaterialConfirmation
from Vison.vision.main import (
    add_material_options, annotate_frame, empty_result, expire_result, load_config,
    load_hsv_detector, material_profile_path, process_frame,
)
from Vison.vision.recognition import QrDetector, YoloDetector
from Vison.vision.ring_alignment import RingConfirmation
from Vison.vision.ring_debug import RingDebugPanel
from Vison.vision.buf2_debug import Buf2Panel
from Vison.vision.serial_debug import HexTrace
from Vison.vision.serial_link import SerialLink, VisionSession
from Vison.vision.uart_protocol import (
    BENCH_ALIGNED, BENCH_ARMED, BENCH_AT_DEPTH, BENCH_CLAW_OPEN, BENCH_DESCENDING,
    BENCH_FOLLOW, BENCH_HAS_Z, BENCH_PICK_DONE, BENCH_PICK_PENDING, BENCH_PREPARING,
    BENCH_OFF, BENCH_QT_DIRECT, BENCH_RAISING, BENCH_READY, BENCH_RELEASING, BENCH_STOPPED,
    BENCH_MANUAL_Z_FLAG, BENCH_Z_HELD, BENCH_Z_HELD_FLAG, BENCH_Z_RESET_WAIT,
    DEBUG_PICK, DEBUG_PREPARE, DEBUG_RELEASE, DEBUG_RESET_Z, DEBUG_START, DEBUG_STOP, DEBUG_TRY_Z,
    OK, SETUP_FIXED_TRACK_GRAB, TRACK_MAX_AGE_S, track_sample,
)


PAGES = (
    ("qr", "二维码区", "Generic", "二维码任务"),
    ("material", "原料区", "HJ", "固定点位抓取调试"),
    ("ring", "加工区 / 暂存区 BUF1", "HJ", "放置与对车"),
    ("stack", "暂存区 BUF2", "HJ", "同色码垛调试"),
)
FIXED_PICK_TAB = 1
RING_MOVE_KEYS = {
    Qt.Key.Key_W: 1, Qt.Key.Key_Up: 1, Qt.Key.Key_S: 2, Qt.Key.Key_Down: 2,
    Qt.Key.Key_A: 3, Qt.Key.Key_Left: 3, Qt.Key.Key_D: 4, Qt.Key.Key_Right: 4,
    Qt.Key.Key_Q: 5, Qt.Key.Key_E: 6,
}
FOLLOW_PAGE = ("material", "动态跟随", "HJ", "物料检测")
PICK_STAGES = {"observe": "观察位", "wait": "等待位"}
STATUS = {
    "waiting": "等待新帧", "paused": "已暂停", "confirmed": "任务码已确认",
    "confirming": "正在确认任务码", "not_found": "未检测到目标",
    "ambiguous": "检测结果冲突", "invalid": "任务码无效",
    "camera_error": "相机不可用", "stale": "画面已过期",
    "detected_coarse": "检测有效", "error": "视觉处理失败",
}
TASK_FIELDS = (
    ("first_colors", "第一批 · 颜色"), ("first_positions", "第一批 · 放置位"),
    ("second_colors", "第二批 · 颜色"), ("second_positions", "第二批 · 加工位"),
)
COLORS = {number: name for number, (_, name) in MATERIAL_COLORS.items()}
BENCH_STATES = ("等待 KEY2", "已授权", "前往观察位", "观察位就绪",
                "跟随中", "所选轴已对准", "已停止 · 可重新按 KEY2", "机械臂故障",
                "Z 下降中", "Z 到达目标", "Z 回升中", "抓取动作完成 · 夹爪保持", "夹爪张开中",
                "试降到位 · 保持高度", "等待 XY 停稳后复位 Z")
BENCH_REASONS = ("", "机械臂未就绪", "等目标物料重新入镜", "已到跟随边界",
                 "运动或位置反馈异常", "跟随数据或串口心跳超时",
                 "下降量超出允许范围", "当前伸出量不足以安全下降", "请先张开夹爪",
                 "等待对准或停稳超时，请重新请求抓取")


class VisionWorker(QThread):
    """只处理最新采集帧，用单个结果缓存向界面交接。"""

    def __init__(self, config, parent=None, hsv=None):
        super().__init__(parent)
        self.config = config
        self.hsv = hsv
        self.lock = Lock()
        self.request = (0, None, False, monotonic(), None, None, None, None, None, False)
        self.latest = None

    def select(self, mode, raw, target_color=None, *, fixed_hsv=None, observation_roi=None,
               selected_colors=None, confirmation_frames=None, one_per_color=False):
        with self.lock:
            generation = self.request[0] + 1
            self.request = (
                generation, mode, raw, monotonic(), target_color, fixed_hsv, observation_roi,
                selected_colors, confirmation_frames, one_per_color,
            )
            self.latest = None
            return generation

    def snapshot(self):
        with self.lock:
            return self.latest

    def publish(self, generation, image, result, fps=0):
        with self.lock:
            if generation == self.request[0]:
                self.latest = generation, image, result, fps

    def run(self):
        capture = self.config["capture"]
        material_confirmation = None
        ring_confirmation = RingConfirmation(capture["max_frame_age_s"])
        size = capture["width"], capture["height"]
        camera = correction = None
        yolo = qr = None
        hsv = None
        active = -1
        active_view = (None, False)
        try:
            while not self.isInterruptionRequested():
                with self.lock:
                    request = self.request
                (generation, mode, raw, started, target_color, fixed_hsv, roi,
                 selected_colors, frames, one_per_color) = request
                fixed = fixed_hsv is not None
                if generation != active:
                    material_confirmation = None if fixed and frames is None else MaterialConfirmation(
                        capture["max_frame_age_s"], frames or 3,
                    )
                    ring_confirmation.reset()
                    if (mode, raw) != active_view:
                        if camera is not None and not camera.close():
                            self.publish(generation, None, empty_result(mode, "camera_error", "等待上一台相机释放"))
                            continue
                        camera = correction = yolo = qr = None
                        active_view = mode, raw
                    active = generation
                    hsv = fixed_hsv if fixed else self.hsv
                    if fixed and hsv.profile.roi != roi:
                        hsv = HsvMaterialDetector(replace(hsv.profile, roi=roi))
                    sequence, processed_at = None, None
                    failed = False
                if mode is None or failed:
                    self.msleep(20)
                    continue
                name = "qr" if mode == "qr" else "work"
                space = "raw_image_px" if raw else "undistorted_image_px"
                try:
                    if camera is None:
                        camera = CameraStream(
                            self.config["cameras"][name], *size, capture["fps"],
                            exposure_ms=capture.get("work_exposure_ms") if name == "work" else None,
                        )
                        camera.start()
                    packet, error = camera.snapshot()
                    if packet is None or monotonic() - packet.timestamp > capture["max_frame_age_s"]:
                        if material_confirmation is not None:
                            material_confirmation.reset()
                        ring_confirmation.reset()
                        if qr is not None:
                            qr.reset()
                        status = "camera_error" if packet is None else "stale"
                        self.publish(generation, None, empty_result(mode, status, error, space))
                    elif packet.sequence != sequence and packet.timestamp >= started:
                        sequence = packet.sequence
                        began = monotonic()
                        if not raw:
                            if correction is None:
                                correction = ImageCorrection(
                                    self.config["correction"][name], *size, camera.device,
                                )
                            packet = correction.apply(packet)
                        if mode == "qr" and qr is None:
                            qr = QrDetector(self.config["qr"])
                        if (mode == "ring" or (mode == "material" and hsv is None)) and yolo is None:
                            yolo = YoloDetector(self.config["models"], self.config["inference"])
                        result = process_frame(packet, mode, yolo, qr, hsv, material_confirmation,
                                               target_color=target_color, selected_colors=selected_colors,
                                               one_per_color=one_per_color)
                        if fixed:
                            result["recognition_roi"] = roi
                        if mode == "ring" and not raw:
                            result["ring_centers"] = ring_confirmation.update(packet, result["detections"])
                            result["ring_fitted_centers"] = ring_confirmation.fitted_centers
                        now = monotonic()
                        result["processing_ms"] = round((now - began) * 1000, 1)
                        _, current_error = camera.snapshot()
                        if current_error:
                            if material_confirmation is not None:
                                material_confirmation.reset()
                            ring_confirmation.reset()
                            if qr is not None:
                                qr.reset()
                            self.publish(generation, None,
                                         empty_result(mode, "camera_error", current_error, space))
                        else:
                            fps = 1 / max(now - processed_at, 1e-6) if processed_at else 0
                            self.publish(generation, packet.image, result, fps)
                            processed_at = now
                        continue
                except (OSError, ValueError, KeyError, ImportError, RuntimeError, cv2.error) as exc:
                    self.publish(generation, None, empty_result(mode, "error", str(exc), space))
                    # 切页、切换原图或重新开始时允许重试。
                    failed = True
                self.msleep(5)
        finally:
            if camera is not None:
                camera.close()


class CameraView(QWidget):
    """等比绘制画面，点选位置始终还原为原尺寸图像像素。"""

    reference_changed = Signal(object)
    observation_selected = Signal(object)
    image_clicked = Signal(object)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(410, 308)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setFocusPolicy(Qt.FocusPolicy.ClickFocus)
        self.image = QImage()
        self.default_reference = None
        self.manual_reference = None
        self.allow_reference = False
        self.observation_roi = None
        self.marking_point = False
        self.pick_markers = {}
        self.selecting_observation = False
        self.drag_start = self.drag_end = None
        self.hint = ""

    @property
    def reference(self):
        return self.manual_reference or self.default_reference

    def set_frame(self, image, result, hint, *, show_contour=True):
        if image is None:
            self.image = QImage()
        else:
            frame = annotate_frame(image, result, show_contour=show_contour)
            height, width = frame.shape[:2]
            self.image = QImage(frame.data, width, height, frame.strides[0],
                                QImage.Format.Format_BGR888).copy()
        self.hint = hint
        self.update()

    def select_observation(self, enabled):
        self.selecting_observation = enabled
        self.drag_start = self.drag_end = None
        self.setCursor(Qt.CursorShape.CrossCursor if enabled else Qt.CursorShape.ArrowCursor)
        self.update()

    def image_rect(self):
        factor = min(self.width() / self.image.width(), self.height() / self.image.height())
        width, height = self.image.width() * factor, self.image.height() * factor
        return QRectF((self.width() - width) / 2, (self.height() - height) / 2, width, height)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor("#0b1018"))
        if self.image.isNull():
            painter.setPen(QColor("#8293a9"))
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, self.hint)
            return
        area = self.image_rect()
        painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
        painter.drawImage(area, self.image)
        roi = self.observation_roi
        if self.drag_start is not None:
            box = QRectF(self.drag_start, self.drag_end).normalized()
            roi = box.left(), box.top(), box.right(), box.bottom()
        if roi is not None:
            x0, y0, x1, y1 = roi
            sx, sy = area.width() / self.image.width(), area.height() / self.image.height()
            painter.setPen(QPen(QColor("#60ddff"), 2, Qt.PenStyle.DashLine))
            painter.drawRect(QRectF(area.left() + x0 * sx, area.top() + y0 * sy,
                                    (x1 - x0) * sx, (y1 - y0) * sy))
        for label, (u, v) in self.pick_markers.items():
            sx, sy = area.width() / self.image.width(), area.height() / self.image.height()
            point = QPointF(area.left() + (u + 0.5) * sx, area.top() + (v + 0.5) * sy)
            painter.setPen(QPen(QColor("#60ddff"), 2))
            painter.drawEllipse(point, 5 * sx, 5 * sy)
            painter.drawText(point + QPointF(5 * sx + 4, 4), label)
        if self.reference is not None:
            u, v = self.reference
            point = QPointF(area.left() + (u + 0.5) * area.width() / self.image.width(),
                            area.top() + (v + 0.5) * area.height() / self.image.height())
            painter.setPen(QPen(QColor("#60ddff"), 2))
            painter.drawEllipse(point, 8, 8)
            painter.drawLine(point + QPointF(-12, 0), point + QPointF(12, 0))
            painter.drawLine(point + QPointF(0, -12), point + QPointF(0, 12))

    def mousePressEvent(self, event):
        if event.button() != Qt.MouseButton.LeftButton:
            return
        self.setFocus()
        if self.image.isNull():
            return
        area = self.image_rect()
        point = event.position()
        if not area.contains(point):
            return
        if self.marking_point:
            pixel = self.image_point(point, area)
            self.image_clicked.emit((min(self.image.width() - 1, int(pixel.x())),
                                    min(self.image.height() - 1, int(pixel.y()))))
            return
        if self.selecting_observation:
            self.drag_start = self.drag_end = self.image_point(point, area)
            self.update()
            return
        if not self.allow_reference:
            return
        self.manual_reference = (
            min(self.image.width() - 1, int((point.x() - area.left()) * self.image.width() / area.width())),
            min(self.image.height() - 1, int((point.y() - area.top()) * self.image.height() / area.height())),
        )
        self.reference_changed.emit(self.manual_reference)
        self.update()

    def image_point(self, point, area):
        x = (point.x() - area.left()) * self.image.width() / area.width()
        y = (point.y() - area.top()) * self.image.height() / area.height()
        return QPointF(min(max(0, x), self.image.width()), min(max(0, y), self.image.height()))

    def mouseMoveEvent(self, event):
        if self.drag_start is not None and not self.image.isNull():
            self.drag_end = self.image_point(event.position(), self.image_rect())
            self.update()

    def mouseReleaseEvent(self, event):
        if self.drag_start is None or event.button() != Qt.MouseButton.LeftButton:
            return
        if self.image.isNull():
            self.drag_start = self.drag_end = None
            return
        box = QRectF(self.drag_start, self.image_point(event.position(), self.image_rect())).normalized()
        self.drag_start = self.drag_end = None
        if box.width() >= 2 and box.height() >= 2:
            self.observation_selected.emit((floor(box.left()), floor(box.top()),
                                            ceil(box.right()), ceil(box.bottom())))
        self.update()

    def clear_reference(self):
        self.manual_reference = None
        self.reference_changed.emit(None)
        self.update()


class DebugWindow(QMainWindow):
    def __init__(self, config, raw=False, serial_port=None, serial_debug=False, hsv=None, hsv_path=None,
                 *, pick_profiles, follow_only=False):
        super().__init__()
        self.follow_only = follow_only
        title = "机械臂跟随调试" if follow_only else "视觉调试台"
        self.setWindowTitle(f"26EPIAC · {title}")
        self.resize(1120, 720)
        self.config = config
        self.hsv = hsv
        self.hsv_path = hsv_path
        self.pick_profiles = pick_profiles
        self.pick_stage = "observe"
        self.fixed_pick = False
        self.active_observation_roi = None
        self.active_pick_colors = None
        self.hsv_editors = {}
        self.editor_frame = None
        self.pick_light_request = None
        self.raw_before_fixed = raw
        self.observing, self.closing = True, False
        self.ring_observing = False
        self.buf2_editor = QPushButton("调观察位阈值")
        self.buf2_editor.setCheckable(True)
        self.last_render = None
        self.worker = VisionWorker(config, self, hsv)
        self.serial_session = (VisionSession(max_age_s=config["capture"]["max_frame_age_s"],
                                             poll_arm=True, track_send_hz=60)
                               if serial_port else None)
        trace = HexTrace() if serial_debug else None
        self.serial_link = SerialLink(serial_port, self.serial_session, trace=trace) if serial_port else None
        self.arm_status = None
        self.bench_token = None
        self.bench_command_until = 0.0
        self.bench_z_target = None
        root = QWidget()
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)
        layout.setContentsMargins(26, 20, 26, 20)
        layout.setSpacing(15)

        header = QHBoxLayout()
        header.addWidget(self.label(title, "title"))
        header.addStretch()
        self.light = LightControls(self.serial_session)
        header.addWidget(self.light)
        self.raw = QCheckBox("显示原图")
        self.raw.setChecked(raw)
        self.toggle = QPushButton("暂停识别")
        header.addWidget(self.raw)
        header.addSpacing(12)
        header.addWidget(self.toggle)
        layout.addLayout(header)

        self.tabs = QTabBar()
        self.tabs.setExpanding(False)
        for mode, title, _, _ in PAGES:
            index = self.tabs.addTab(title)
            self.tabs.setTabEnabled(index, mode is not None)
        layout.addWidget(self.tabs)
        if follow_only:
            # 直接进入现有物料识别和跟随页面，复用原串口协议及动作判断。
            self.tabs.hide()
            self.raw.hide()

        workspace = self.workspace = QHBoxLayout()
        workspace.setSpacing(16)
        preview_card = QFrame(objectName="card")
        preview_layout = QVBoxLayout(preview_card)
        preview_layout.setContentsMargins(13, 11, 13, 11)
        preview_head = QHBoxLayout()
        self.camera_title = self.label("", "section")
        self.frame_stats = self.label("", "muted")
        preview_head.addWidget(self.camera_title)
        preview_head.addStretch()
        preview_head.addWidget(self.frame_stats)
        self.preview = CameraView()
        preview_layout.addLayout(preview_head)
        self.observation_controls = QWidget()
        roi_row = QHBoxLayout(self.observation_controls)
        roi_row.setContentsMargins(0, 0, 0, 0)
        self.select_roi = QPushButton("框选识别区")
        self.select_roi.setCheckable(True)
        self.clear_roi = QPushButton("清除识别区")
        self.roi_status = self.label("", "muted")
        self.open_hsv_editor = QPushButton("调阈值")
        self.open_hsv_editor.setCheckable(True)
        self.hsv_stage = QComboBox()
        for stage, name in PICK_STAGES.items():
            self.hsv_stage.addItem(f"{name}阈值", stage)
        self.hsv_stage.setToolTip("切换预览使用的阈值和亮度。机械臂移动后按目标位置自动切换。")
        self.hsv_stage.setVisible(False)
        roi_row.addWidget(self.select_roi)
        roi_row.addWidget(self.clear_roi)
        roi_row.addWidget(self.roi_status, 1)
        roi_row.addWidget(self.open_hsv_editor)
        roi_row.addWidget(self.hsv_stage)
        preview_layout.addWidget(self.observation_controls)
        preview_layout.addWidget(self.buf2_editor, alignment=Qt.AlignmentFlag.AlignLeft)
        self.preview_pages = QStackedWidget()
        self.preview_pages.addWidget(self.preview)
        preview_layout.addWidget(self.preview_pages, 1)
        workspace.addWidget(preview_card, 2)

        results_card = self.results_card = QFrame(objectName="card")
        results_card.setMinimumWidth(315)
        results_card.setMaximumWidth(390)
        results = QVBoxLayout(results_card)
        results.setContentsMargins(16, 14, 16, 14)
        results.setSpacing(6)
        self.results_title = self.label("", "section")
        self.material_profile = self.label("", "muted")
        self.material_profile.setWordWrap(True)
        self.status_label = self.label("", "status")
        self.detail = self.label("", "muted")
        self.detail.setWordWrap(True)
        results.addWidget(self.results_title)
        results.addWidget(self.material_profile)
        results.addWidget(self.status_label)
        results.addWidget(self.detail)
        self.result_pages = QStackedWidget()
        self.result_pages.addWidget(self.qr_panel())
        self.result_pages.addWidget(self.detection_panel())
        results.addWidget(self.result_pages, 1)
        workspace.addWidget(results_card, 1)
        layout.addLayout(workspace, 1)

        if serial_port and not follow_only:
            self.tabs.setCurrentIndex(FIXED_PICK_TAB)
        self.tabs.currentChanged.connect(self.start_observation)
        self.raw.toggled.connect(self.start_observation)
        self.toggle.clicked.connect(self.toggle_observation)
        self.preview.reference_changed.connect(self.show_reference)
        self.preview.observation_selected.connect(self.set_observation_roi)
        self.preview.image_clicked.connect(self.fixed_panel.mark_image_point)
        self.select_roi.toggled.connect(self.toggle_roi_selection)
        self.clear_roi.clicked.connect(lambda: self.set_observation_roi(None))
        self.open_hsv_editor.toggled.connect(self.show_hsv_editor)
        self.buf2_editor.toggled.connect(self.show_buf2_editor)
        self.hsv_stage.currentIndexChanged.connect(self.preview_hsv_stage)
        self.fixed_panel.vision_stage.connect(self.apply_pick_stage)
        for stage, field in (("observe", self.fixed_panel.view_light), ("wait", self.fixed_panel.wait_light)):
            field.valueChanged.connect(lambda percent, stage=stage: self.pick_brightness_edited(stage))
        self.worker.finished.connect(self.worker_finished)
        QApplication.instance().installEventFilter(self)
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self.refresh)
        self.start_observation()
        if self.serial_link is not None:
            self.serial_link.start()
        self.worker.start()
        # 图像仍只在结果变化时重绘，加快跟随结果交给串口的速度。
        self.timer.start(10)

    @staticmethod
    def label(text, name=""):
        widget = QLabel(text, objectName=name)
        widget.setTextFormat(Qt.TextFormat.PlainText)
        return widget

    def qr_panel(self):
        panel = QWidget()
        box = QVBoxLayout(panel)
        box.setContentsMargins(0, 0, 0, 0)
        self.code = self.label("—", "code")
        self.code.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.confirmation = self.label("", "muted")
        box.addWidget(self.code)
        box.addWidget(self.confirmation)
        fields = QFormLayout()
        fields.setVerticalSpacing(14)
        self.task_values = {}
        for key, heading in TASK_FIELDS:
            value = self.label("—")
            self.task_values[key] = value
            fields.addRow(heading, value)
        box.addSpacing(14)
        box.addLayout(fields)
        box.addStretch()
        return panel

    def detection_panel(self):
        panel = QWidget()
        box = QVBoxLayout(panel)
        box.setContentsMargins(0, 0, 0, 0)
        box.setSpacing(4)
        self.count = self.label("", "muted")
        self.target_table = QTableWidget(0, 4)
        self.target_table.setHorizontalHeaderLabels(("类别", "编号", "中心 (px)", "置信度"))
        columns = self.target_table.horizontalHeader()
        columns.setSectionResizeMode(QHeaderView.ResizeMode.Fixed)
        columns.setSectionResizeMode(2, QHeaderView.ResizeMode.Stretch)
        self.target_table.setColumnWidth(0, 69)
        self.target_table.setColumnWidth(1, 50)
        self.target_table.setColumnWidth(3, 65)
        self.target_table.verticalHeader().hide()
        self.target_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.target_table.setAlternatingRowColors(True)
        self.target_table.setShowGrid(False)
        self.reference_label = self.label("", "muted")
        self.reference_label.setWordWrap(True)
        clear = QPushButton("清除参考点")
        clear.clicked.connect(self.preview.clear_reference)
        box.addWidget(self.count)
        box.addWidget(self.target_table, 1)
        box.addWidget(self.reference_label)
        box.addWidget(clear, 0, Qt.AlignmentFlag.AlignLeft)
        self.clear_reference = clear
        self.bench_panel = QWidget()
        arm = QVBoxLayout(self.bench_panel)
        arm.setContentsMargins(0, 4, 0, 0)
        arm.setSpacing(4)
        self.bench_state = self.label("等待 STM32 状态", "status")
        self.bench_state.setWordWrap(True)
        self.bench_values = self.label("", "muted")
        self.bench_values.setWordWrap(True)
        arm.addWidget(self.bench_state)
        arm.addWidget(self.bench_values)
        color_row = QHBoxLayout()
        color_row.addWidget(self.label("跟随颜色"))
        self.bench_color = QComboBox()
        colors = sorted(self.hsv.profile.colors) if self.hsv is not None else COLORS
        for number in colors:
            self.bench_color.addItem(COLORS[number], number)
        self.bench_color.currentIndexChanged.connect(self.change_bench_color)
        color_row.addWidget(self.bench_color, 1)
        arm.addLayout(color_row)
        row = QHBoxLayout()
        self.bench_axes = QComboBox()
        self.bench_axes.addItems(("XY 双轴", "只测伸缩", "只测云台"))
        self.bench_prepare = QPushButton("到观察位")
        row.addWidget(self.bench_axes)
        row.addWidget(self.bench_prepare)
        arm.addLayout(row)
        row = QHBoxLayout()
        self.bench_start = QPushButton("开始跟随")
        self.bench_stop = QPushButton("停止")
        row.addWidget(self.bench_start)
        row.addWidget(self.bench_stop)
        arm.addLayout(row)
        self.bench_z_panel = QWidget()
        z_layout = QVBoxLayout(self.bench_z_panel)
        z_layout.setContentsMargins(0, 0, 0, 0)
        depth_row = QHBoxLayout()
        self.bench_depths = {}
        for command, label in ((DEBUG_TRY_Z, "试降"), (DEBUG_PICK, "抓取")):
            depth = QDoubleSpinBox()
            depth.setRange(0.0, 171.87)
            depth.setDecimals(2)
            depth.setSingleStep(1.0)
            depth.setValue(70.0)
            depth.setSuffix(" mm")
            depth.setToolTip("从回零最高点向下量。修改用于下次点击，STM32 校验行程。")
            self.bench_depths[command] = depth
            depth_row.addWidget(self.label(label))
            depth_row.addWidget(depth, 1)
        z_layout.addLayout(depth_row)
        z_buttons = QHBoxLayout()
        self.bench_try_z = QPushButton("试降 Z")
        self.bench_pick = QPushButton("抓取")
        self.bench_release = QPushButton("张开夹爪")
        z_buttons.addWidget(self.bench_try_z)
        z_buttons.addWidget(self.bench_pick)
        z_buttons.addWidget(self.bench_release)
        z_layout.addLayout(z_buttons)
        arm.addWidget(self.bench_z_panel)
        if self.serial_session is None:
            self.bench_state.setText("串口未启用 · 启动时添加 --serial-port 和端口路径")
            self.bench_axes.setEnabled(False)
        self.bench_prepare.clicked.connect(lambda: self.command_bench(DEBUG_PREPARE))
        self.bench_start.clicked.connect(lambda: self.command_bench(DEBUG_START, self.bench_axes.currentIndex()))
        self.bench_stop.clicked.connect(lambda: self.stop_bench(force=True))
        self.bench_try_z.clicked.connect(self.try_or_reset_z)
        self.bench_pick.clicked.connect(lambda: self.command_z(DEBUG_PICK))
        self.bench_release.clicked.connect(lambda: self.command_bench(DEBUG_RELEASE))
        for widget in (self.bench_prepare, self.bench_start, self.bench_stop,
                       self.bench_try_z, self.bench_pick, self.bench_release):
            widget.setEnabled(False)
        box.addWidget(self.bench_panel)
        capture = self.config["capture"]
        self.fixed_panel = FixedPickPanel(
            self.serial_session, frame_size=(capture["width"], capture["height"]),
        )
        self.fixed_scroll = QScrollArea()
        self.fixed_scroll.setWidgetResizable(True)
        self.fixed_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self.fixed_scroll.setWidget(self.fixed_panel)
        box.addWidget(self.fixed_scroll, 4)
        self.ring_panel = RingDebugPanel(
            self.config, self.serial_session, light=self.light, tray_pose=self.fixed_panel.store_point,
            tray_pose_provider=lambda: self.fixed_panel.store_point,
        )
        self.ring_panel.changed.connect(self.redraw_ring)
        self.ring_panel.preview_required.connect(self.enable_ring_alignment_preview)
        self.buf2_panel = Buf2Panel(
            self.config, self.serial_session, self.light, self.ring_panel,
        )
        self.buf2_scroll = QScrollArea()
        self.buf2_scroll.setWidgetResizable(True)
        self.buf2_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self.buf2_scroll.setWidget(self.buf2_panel)
        self.buf2_panel.preview_requested.connect(self.enable_buf2_preview)
        box.addWidget(self.buf2_scroll, 3)
        self.ring_scroll = QScrollArea()
        self.ring_scroll.setWidgetResizable(True)
        self.ring_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self.ring_scroll.setWidget(self.ring_panel)
        box.addWidget(self.ring_scroll, 3)
        self.show_reference(None)
        return panel

    def toggle_observation(self):
        if self.mode == "stack":
            panel = self.buf2_panel
            if panel.tracking or panel.stack_after_tracking:
                panel.stop_all()
            panel.observing = not panel.observing
            if not panel.observing:
                self.buf2_editor.setChecked(False)
            self.enable_buf2_preview()
            return
        if self.mode == "ring":
            self.ring_observing = not self.ring_observing
            self.ring_panel.cancel_visual_measurement()
            self.start_ring_preview()
            return
        self.observing = not self.observing
        self.start_observation()

    def start_ring_preview(self):
        self.toggle.setText("关闭靶识别" if self.ring_observing else "开启靶识别")
        self.raw.setEnabled(self.ring_observing)
        self.count.setVisible(self.ring_observing)
        self.target_table.setVisible(self.ring_observing)
        self.status_label.setVisible(self.ring_observing)
        self.generation = self.worker.select("ring" if self.ring_observing else None, self.raw.isChecked())
        self.last_render = None
        self.ring_panel.refresh(None)
        detail = "" if self.ring_observing else "靶识别已关闭"
        result = empty_result("ring", "waiting" if self.ring_observing else "paused", detail)
        self.render_result(None, result, 0)

    def enable_buf2_preview(self):
        panel = self.buf2_panel
        if not panel.active:
            return
        panel.clear_samples()
        self.generation = self.worker.select(
            "material" if panel.observing else None, True,
            fixed_hsv=self.pick_profiles["buf2"][1],
            observation_roi=panel.observation_roi,
            selected_colors=panel.observation_colors(),
            confirmation_frames=2,
            one_per_color=True,
        )
        self.preview.default_reference = panel.values(panel.uv)
        self.preview.update()
        self.toggle.setText("关闭底料识别" if panel.observing else "开启底料识别")
        self.last_render = None
        self.render_result(None, empty_result("material", "waiting" if panel.observing else "paused"), 0)
        self.refresh_observation_roi()

    def show_buf2_editor(self, visible):
        self.buf2_editor.setText("返回识别画面" if visible else "调观察位阈值")
        if visible:
            self.select_roi.setChecked(False)
            self.buf2_panel.observing = True
            self.enable_buf2_preview()
            self.select_hsv_editor()
        else:
            self.preview_pages.setCurrentWidget(self.preview)

    def enable_ring_alignment_preview(self):
        if self.ring_observing and not self.raw.isChecked():
            return
        self.ring_observing = True
        self.raw.blockSignals(True)
        self.raw.setChecked(False)
        self.raw.blockSignals(False)
        self.start_ring_preview()

    def start_observation(self, *_):
        mode, _, device, title = FOLLOW_PAGE if self.follow_only else PAGES[self.tabs.currentIndex()]
        buf2_page = mode == "stack"
        if mode == "ring" and getattr(self, "mode", None) == "ring":
            self.ring_panel.cancel_visual_measurement()
            self.start_ring_preview()
            return
        self.stop_bench()
        self.fixed_panel.deactivate()
        self.ring_panel.clear_measurement()
        self.buf2_panel.deactivate()
        self.buf2_editor.setChecked(False)
        self.mode = mode
        ring_page = mode == "ring"
        fixed_pick = not self.follow_only and self.tabs.currentIndex() == FIXED_PICK_TAB
        self.raw.blockSignals(True)
        if fixed_pick and not self.fixed_pick:
            self.raw_before_fixed = self.raw.isChecked()
        elif self.fixed_pick and not fixed_pick:
            self.raw.setChecked(self.raw_before_fixed)
        self.fixed_pick = fixed_pick
        if not fixed_pick:
            self.open_hsv_editor.setChecked(False)
        self.pick_light_request = None
        self.fixed_panel.active = self.fixed_pick and self.observing
        self.select_roi.setChecked(False)
        self.observation_controls.setVisible(self.fixed_pick or buf2_page)
        self.open_hsv_editor.setVisible(self.fixed_pick)
        self.buf2_editor.setVisible(buf2_page)
        self.ring_panel.active = ring_page
        self.buf2_panel.active = buf2_page
        hsv = self.pick_profiles[self.pick_stage][1] if self.fixed_pick else self.hsv
        hsv_active = mode == "material" and hsv is not None
        if self.fixed_pick or hsv_active:
            self.raw.setChecked(self.fixed_pick or hsv.profile.coordinate_space == "raw_image_px")
        self.raw.blockSignals(False)
        self.raw.setEnabled(not buf2_page and not hsv_active and not self.fixed_pick)
        self.raw.setToolTip("固定抓取使用原图" if self.fixed_pick else
                            "画面类型由 HSV 阈值配置指定" if hsv_active else "")
        self.material_profile.setVisible(hsv_active)
        if hsv_active:
            self.show_material_profile()
        tracking_page = mode == "material" and not self.fixed_pick
        target_color = self.bench_color.currentData() if tracking_page else None
        self.active_observation_roi = self.fixed_panel.observation_roi if self.fixed_pick and self.observing else None
        self.active_pick_colors = frozenset(self.fixed_panel.selected_colors()) if self.fixed_pick else None
        self.last_render = None
        self.refresh_observation_roi()
        self.preview.allow_reference = tracking_page
        capture = self.config["capture"]
        self.preview.default_reference = (
            (capture["width"] // 2, capture["height"] // 2) if tracking_page else None
        )
        self.clear_reference.setText("恢复画面中心" if mode == "material" else "清除参考点")
        self.preview.clear_reference()
        self.camera_title.setText(f"{device}  /  {'原图' if buf2_page or self.raw.isChecked() else '畸变矫正'}")
        if tracking_page:
            title = "传统 HSV 物料识别" if hsv_active else "YOLO 物料识别"
            if self.serial_link is not None:
                title += " · STM32 抓取联调"
        self.results_title.setText(title)
        self.result_pages.setCurrentIndex(0 if mode == "qr" else 1)
        self.bench_panel.setVisible(tracking_page)
        self.fixed_scroll.setVisible(self.fixed_pick)
        self.ring_scroll.setVisible(ring_page)
        self.buf2_scroll.setVisible(buf2_page)
        wide_panel = ring_page or buf2_page
        self.workspace.setStretch(0, 1 if wide_panel else 2)
        self.results_card.setMinimumWidth(470 if wide_panel else 315)
        self.results_card.setMaximumWidth(640 if wide_panel else 390)
        self.reference_label.setVisible(tracking_page)
        self.clear_reference.setVisible(tracking_page)
        if ring_page:
            self.start_ring_preview()
        elif buf2_page:
            self.count.show()
            self.target_table.show()
            self.status_label.show()
            self.buf2_panel.update_mapping()
            self.enable_buf2_preview()
        else:
            self.toggle.setText("暂停识别" if self.observing else "开始识别")
            self.count.show()
            self.target_table.show()
            self.status_label.show()
            self.generation = self.worker.select(
                mode if self.observing else None, self.raw.isChecked(), target_color,
                fixed_hsv=hsv if self.fixed_pick else None,
                observation_roi=self.active_observation_roi, selected_colors=self.active_pick_colors,
            )
            self.render_result(None, empty_result(mode, "waiting" if self.observing else "paused"), 0)

    def toggle_roi_selection(self, enabled):
        if enabled:
            self.open_hsv_editor.setChecked(False)
            self.buf2_editor.setChecked(False)
        self.preview.select_observation(enabled)
        if self.fixed_pick:
            self.fixed_panel.editing_roi = enabled
            self.fixed_panel.refresh_controls()
        self.refresh_observation_roi()

    def set_observation_roi(self, roi):
        if self.select_roi.isEnabled():
            panel = self.buf2_panel if self.buf2_panel.active else self.fixed_panel
            panel.set_recognition_roi(roi)
        self.select_roi.setChecked(False)
        self.refresh_observation_roi()

    def refresh_observation_roi(self):
        panel = self.fixed_panel
        active = self.fixed_pick and self.observing
        roi = panel.observation_roi if active else None
        marking = active and panel.marking
        can_edit = (
            active and not marking and not panel.auto_marking and not panel.waiting_for_turn
            and panel.motion is None and not panel.auto_running
        )
        if self.buf2_panel.active:
            buf2 = self.buf2_panel
            active = buf2.observing
            roi = buf2.observation_roi if active else None
            can_edit = active and not (buf2.motion or buf2.tracking or buf2.steps)
        self.select_roi.setEnabled(can_edit)
        self.clear_roi.setEnabled(can_edit and roi is not None)
        self.hsv_stage.setEnabled(can_edit)
        if not can_edit:
            self.select_roi.setChecked(False)
        if marking:
            self.open_hsv_editor.setChecked(False)
        if self.preview.marking_point != marking:
            self.preview.marking_point = marking
            self.preview.setCursor(Qt.CursorShape.CrossCursor if marking else Qt.CursorShape.ArrowCursor)
        markers = {}
        if self.fixed_pick and active and panel.at_view:
            markers = panel.marked_slots if panel.marking else panel.observation_anchors
        if markers != self.preview.pick_markers:
            self.preview.pick_markers = markers.copy()
            self.preview.update()
        if self.select_roi.isChecked():
            self.roi_status.setText("按住左键拖框")
        elif active:
            self.roi_status.setText("框内识别" if roi is not None else "全图识别")
        else:
            self.roi_status.setText("开始识别后可框选")
        if self.preview.observation_roi != roi:
            self.preview.observation_roi = roi
            self.preview.update()
        if self.fixed_pick:
            colors = frozenset(panel.selected_colors())
            if (roi, colors) != (self.active_observation_roi, self.active_pick_colors):
                self.active_observation_roi, self.active_pick_colors = roi, colors
                self.select_fixed_preview()

    def apply_pick_stage(self, stage, arrived=False):
        if not self.fixed_pick:
            return
        self.pick_stage = stage
        panel = self.fixed_panel
        self.preview.default_reference = panel.track_reference if stage == "wait" else None
        brightness = (panel.view_light if stage == "observe" else panel.wait_light).value()
        # 发送动作时先切场景，到位时丢掉运动中的画面。
        light_pending = self.light.request is not None and self.light.percent == brightness
        if not arrived or (not light_pending and self.light.applied_percent != brightness):
            self.light.apply(brightness)
        self.pick_light_request = self.light.request
        self.show_material_profile()
        if self.open_hsv_editor.isChecked():
            self.select_hsv_stage()
        panel.reset_samples()
        self.select_fixed_preview()
        self.render_result(None, empty_result("material", "waiting" if self.observing else "paused"), 0)

    def pick_brightness_edited(self, stage):
        if stage == self.pick_stage:
            self.apply_pick_stage(stage)

    def preview_hsv_stage(self):
        self.apply_pick_stage(self.hsv_stage.currentData())

    def show_hsv_editor(self, visible):
        self.open_hsv_editor.setText("返回识别画面" if visible else "调阈值")
        self.hsv_stage.setVisible(visible)
        if visible:
            self.select_roi.setChecked(False)
            self.select_hsv_stage()
        else:
            self.preview_pages.setCurrentWidget(self.preview)

    def select_hsv_stage(self):
        self.hsv_stage.blockSignals(True)
        self.hsv_stage.setCurrentIndex(self.hsv_stage.findData(self.pick_stage))
        self.hsv_stage.blockSignals(False)
        self.select_hsv_editor()

    def select_hsv_editor(self):
        stage = "buf2" if self.mode == "stack" else self.hsv_stage.currentData()
        if stage not in self.hsv_editors:
            path, detector = self.pick_profiles[stage]
            profile = replace(detector.profile, colors=dict(detector.profile.colors))
            editor = Calibrator(profile, path, None, None, None, self.config["capture"]["max_frame_age_s"],
                                shared_light=self.light, single_target=stage == "buf2")
            editor.profile_saved.connect(
                lambda saved, path, stage=stage: self.apply_saved_pick_profile(stage, saved, path)
            )
            scroll = QScrollArea()
            scroll.setWidgetResizable(True)
            scroll.setFrameShape(QFrame.Shape.NoFrame)
            scroll.setWidget(editor)
            self.hsv_editors[stage] = scroll
            self.preview_pages.addWidget(scroll)
        scroll = self.hsv_editors[stage]
        self.preview_pages.setCurrentWidget(scroll)
        self.editor_frame = None
        scroll.widget().clear_frame()

    @property
    def hsv_editor(self):
        stage = "buf2" if self.mode == "stack" else self.hsv_stage.currentData()
        scroll = self.hsv_editors.get(stage)
        return scroll.widget() if scroll is not None else None

    def apply_saved_pick_profile(self, stage, profile, path):
        self.pick_profiles[stage] = path, HsvMaterialDetector(profile)
        if stage == "buf2" and self.buf2_panel.active:
            self.enable_buf2_preview()
        if self.fixed_pick and stage == self.pick_stage:
            self.show_material_profile()
            self.select_fixed_preview()

    def show_material_profile(self):
        if self.fixed_pick:
            path, detector = self.pick_profiles[self.pick_stage]
            name = f"{PICK_STAGES[self.pick_stage]}阈值"
            if not path.exists():
                name += "（初始值）"
        else:
            path, detector = self.hsv_path, self.hsv
            name = path.name if path is not None else "HSV 配置"
        colors = "、".join(COLORS[key] for key in sorted(detector.profile.colors))
        self.material_profile.setText(f"{name}\n已标定：{colors}")
        self.material_profile.setToolTip(str(path) if path is not None else "")

    def refresh_hsv_editor(self, image=None, stamp=None):
        if not (self.open_hsv_editor.isChecked() or self.buf2_editor.isChecked()):
            return
        editor = self.hsv_editor
        if editor is None or self.light.request is not None:
            return
        if image is not None and stamp != self.editor_frame:
            self.editor_frame = stamp
            editor.picture = CameraFrame(image, stamp, stamp, "raw_image_px")
        editor.refresh()

    def select_fixed_preview(self):
        self.generation = self.worker.select(
            "material" if self.observing else None, True, fixed_hsv=self.pick_profiles[self.pick_stage][1],
            observation_roi=self.active_observation_roi, selected_colors=self.active_pick_colors,
        )
        self.last_render = None

    def redraw_ring(self):
        if self.mode == "ring":
            self.last_render = None
            self.refresh()

    def eventFilter(self, watched, event):
        if (event.type() == QEvent.Type.WindowDeactivate and watched is self
                and getattr(self, "mode", None) == "ring" and self.ring_panel.drive_key is not None):
            self.ring_panel.release_base_key(self.ring_panel.drive_key)
        if (event.type() in (QEvent.Type.KeyPress, QEvent.Type.KeyRelease) and getattr(self, "mode", None) == "ring"
                and isinstance(watched, QWidget) and watched.window() is self
                and event.modifiers() in (Qt.KeyboardModifier.NoModifier, Qt.KeyboardModifier.KeypadModifier)):
            key = event.key()
            pressing = event.type() == QEvent.Type.KeyPress
            if key == Qt.Key.Key_Escape:
                if pressing and not event.isAutoRepeat():
                    self.ring_panel.stop_motion()
                return True
            direction = RING_MOVE_KEYS.get(key)
            if direction is not None:
                if not event.isAutoRepeat():
                    if pressing:
                        self.ring_panel.move_base_by_key(direction)
                    else:
                        self.ring_panel.release_base_key(direction)
                return True
        return super().eventFilter(watched, event)

    def change_bench_color(self):
        if self.mode != "material" or self.fixed_pick:
            return
        self.generation = self.worker.select(self.mode if self.observing else None, self.raw.isChecked(),
                                             self.bench_color.currentData())
        self.bench_start.setEnabled(False)
        self.last_render = None
        self.render_result(None, empty_result(self.mode, "waiting" if self.observing else "paused"), 0)

    def show_reference(self, point):
        reference = self.preview.reference
        if reference is None:
            self.reference_label.setText("点击画面设置像素参考点")
        else:
            if self.preview.default_reference is None:
                label = "参考点"
            else:
                label = "手动准心" if point is not None else "默认准心 · 画面中心"
            u, v = reference
            self.reference_label.setText(f"{label}   u={u}  v={v} px")

    def command_z(self, command):
        down_mm = self.bench_depths[command].value()
        self.bench_z_target = f"{down_mm:.2f} mm"
        self.command_bench(command, down_cmm=round(down_mm * 100))

    def try_or_reset_z(self):
        if self.arm_status and self.arm_status.aligned_frames & BENCH_Z_HELD_FLAG:
            self.command_bench(DEBUG_RESET_Z)
        else:
            self.command_z(DEBUG_TRY_Z)

    def command_bench(self, command, option=0, *, down_cmm=None):
        if self.arm_status is None or self.serial_session is None:
            return
        self.bench_token = self.arm_status.token
        if command == DEBUG_PREPARE and self.arm_status.flags & BENCH_QT_DIRECT:
            self.bench_token = 0
        self.bench_command_until = monotonic() + 0.5
        self.bench_color.setEnabled(False)
        if command == DEBUG_START:
            self.serial_session.set_reference(self.preview.reference, color_id=self.bench_color.currentData())
        self.serial_session.bench_command(command, self.bench_token, option, down_cmm=down_cmm)

    def stop_bench(self, force=False):
        if self.serial_session is None:
            return
        token = self.bench_token
        if token is None and force and self.mode == "material" and not self.fixed_pick and self.arm_status is not None:
            token = self.arm_status.token
        if token is not None:
            self.serial_session.bench_command(DEBUG_STOP, token)
            self.preview.clear_reference()
        self.bench_token = None
        self.bench_z_target = None

    def refresh_bench(self, now, current):
        if self.serial_session is None:
            return
        snapshot, request = self.serial_session.status_snapshot()
        was_connected = self.arm_status is not None
        self.arm_status = snapshot[1] if snapshot and now - snapshot[0] < 0.8 else None
        if was_connected and self.arm_status is None:
            self.stop_bench()
        status = self.arm_status
        state = status.state if status is not None else -1
        qt_direct = status is not None and bool(status.flags & BENCH_QT_DIRECT)
        if qt_direct and self.bench_token == 0 and state in (BENCH_PREPARING, BENCH_READY):
            self.bench_token = status.token
        tracking = state in (BENCH_FOLLOW, BENCH_ALIGNED)
        if self.fixed_pick:
            motion = self.fixed_panel.motion
            if request.mode == "track":
                active = (self.observing and tracking and motion is not None and motion[1] == SETUP_FIXED_TRACK_GRAB
                          and self.fixed_panel.motion_accepted and self.pick_light_request is None)
                stamp = current.get("read_time_monotonic_s") if current else None
                fresh = active and stamp is not None and stamp >= motion[4]
                result = dict(current, mode="track") if fresh else empty_result("track", "waiting")
                self.serial_session.publish(request.generation, result)
            return
        moving_z = state in (BENCH_DESCENDING, BENCH_AT_DEPTH, BENCH_RAISING, BENCH_RELEASING, BENCH_Z_RESET_WAIT)
        z_held = status is not None and bool(status.aligned_frames & BENCH_Z_HELD_FLAG)
        has_z = status is not None and bool(status.flags & BENCH_HAS_Z)
        manual_z = has_z and bool(status.aligned_frames & BENCH_MANUAL_Z_FLAG)
        pick_pending = has_z and bool(status.flags & BENCH_PICK_PENDING)
        claw_open = has_z and bool(status.flags & BENCH_CLAW_OPEN)
        enabled = self.observing and not self.raw.isChecked() and self.mode == "material"
        color_id = self.bench_color.currentData()
        color = COLORS.get(color_id, "目标")
        sample = track_sample(current or {}, self.preview.reference, now,
                              min(self.serial_session.max_age_s, TRACK_MAX_AGE_S), color_id=color_id)
        available = enabled and now >= self.bench_command_until
        reference_locked = tracking or moving_z or (enabled and not available)
        self.preview.allow_reference = self.mode == "material" and not self.fixed_pick and not reference_locked
        self.clear_reference.setEnabled(not reference_locked)
        can_prepare = (state in (BENCH_OFF, BENCH_ARMED, BENCH_STOPPED) and bool(status.flags & 1)
                       if qt_direct else state == BENCH_ARMED)
        self.bench_prepare.setEnabled(available and can_prepare)
        self.bench_start.setEnabled(available and state in (BENCH_READY, BENCH_Z_HELD) and sample[0] == OK and
                                    (not has_z or claw_open))
        self.bench_stop.setEnabled(self.bench_token == 0 or BENCH_ARMED <= state <= BENCH_ALIGNED or
                                   moving_z or z_held or state == BENCH_PICK_DONE)
        self.bench_axes.setEnabled(not tracking and not moving_z and state != BENCH_PREPARING and
                                   now >= self.bench_command_until)
        self.bench_color.setEnabled(not reference_locked and state != BENCH_PREPARING)
        if self.follow_only:
            self.bench_z_panel.hide()
        z_ready = available and has_z and status.token != 0 and bool(status.flags & 1)
        manual_pick = manual_z and state in (BENCH_READY, BENCH_Z_HELD)
        tracked_pick = (tracking and self.bench_axes.currentIndex() == 0 and sample[0] == OK and
                        self.bench_token == status.token)
        self.bench_try_z.setText("Z 复位" if z_held else "试降 Z")
        self.bench_try_z.setEnabled(z_ready and (not moving_z if z_held else state == BENCH_READY and claw_open))
        self.bench_pick.setEnabled(z_ready and claw_open and not pick_pending and
                                   (manual_pick or tracked_pick))
        self.bench_pick.setText("手动抓取" if manual_pick else "抓取")
        self.bench_release.setEnabled(z_ready and not claw_open and
                                      state in (BENCH_PICK_DONE, BENCH_READY, BENCH_Z_HELD))
        if status is None:
            self.bench_state.setText("等待 STM32 应答")
            self.bench_state.setToolTip(self.serial_link.port)
            self.bench_values.clear()
        else:
            message = BENCH_STATES[state] if 0 <= state < len(BENCH_STATES) else "未知状态"
            if qt_direct and state in (BENCH_OFF, BENCH_ARMED, BENCH_STOPPED):
                message = "点击「到观察位」" if status.flags & 1 else "等待回零和位置反馈"
            reason = BENCH_REASONS[status.reason] if status.reason < len(BENCH_REASONS) else ""
            if status.command_error:
                reason = (BENCH_REASONS[status.command_error]
                          if status.command_error < len(BENCH_REASONS) else "指令未接受")
            elif pick_pending and status.track_status == OK:
                message = "已请求抓取 · 等待对准和停稳"
            self.bench_state.setText(f"{message} · {reason}" if reason else message)
            pose = (f"云台 {status.yaw_cdeg / 100:+.2f}°   伸出 {status.out_cmm / 100:.2f} mm\n"
                    f"下降 {status.down_cmm / 100:.2f} mm") if status.flags & 1 else "等待电机位置反馈"
            if sample[0] == OK:
                pose += f"\n{color}色目标偏差 Δu {sample[3]:+d}   Δv {sample[4]:+d} px"
            elif state == BENCH_READY:
                pose += f"\n将一块{color}色物料移入画面后可开始跟随。"
            if tracking and status.track_status == OK:
                pose += f"\n32 收到帧 {status.frame_id}   ({status.du:+d}, {status.dv:+d}) px"
            if self.bench_z_target and (moving_z or pick_pending or state == BENCH_PICK_DONE):
                pose += f"\nZ 目标 {self.bench_z_target}"
            if z_held and not moving_z:
                pose += "\n低位调试中 · 点「Z 复位」抬回"
            if not has_z:
                pose += "\nSTM32 未报告 Z 轴支持，请检查固件版本。"
            elif not manual_z:
                pose += "\n当前固件仅支持 XY 跟随抓取，手动抓取和试降保持需烧录新版。"
            elif state == BENCH_READY and claw_open:
                pose += "\n可试降或手动抓取，也可先开启 XY 跟随。"
            elif tracking and self.bench_axes.currentIndex() != 0:
                pose += "\n单轴调试中，抓取需要 XY 双轴跟随。"
            elif tracking and sample[0] != OK and not pick_pending:
                pose += f"\n等待稳定识别{color}色物料。"
            self.bench_values.setText(pose)
        if request.mode == "track":
            active = enabled and tracking and self.bench_token == status.token
            result = dict(current, mode="track") if active and current else empty_result("track", "waiting")
            self.serial_session.publish(request.generation, result)

    def refresh(self):
        if self.fixed_pick:
            self.refresh_observation_roi()
        snapshot = self.worker.snapshot()
        now = monotonic()
        self.light.refresh(now)
        if self.pick_light_request is not None and self.light.request is None:
            self.pick_light_request = None
            if self.fixed_pick:
                self.select_fixed_preview()
        if snapshot is None or snapshot[0] != self.generation:
            self.refresh_bench(now, None)
            if self.fixed_pick:
                self.fixed_panel.refresh(now, None, self.arm_status)
                self.refresh_observation_roi()
            if self.mode == "ring":
                self.ring_panel.refresh(None)
            if self.buf2_panel.active:
                self.buf2_panel.refresh(None, self.arm_status)
                self.refresh_observation_roi()
            self.refresh_hsv_editor()
            return
        _, image, result, fps = snapshot
        current = expire_result(result.copy(), now, self.config["capture"]["max_frame_age_s"])
        self.refresh_bench(now, current)
        if self.fixed_pick:
            self.fixed_panel.refresh(now, current if self.pick_light_request is None else None, self.arm_status)
            self.refresh_observation_roi()
            if snapshot[0] != self.generation:
                return
        if self.mode == "ring":
            self.ring_panel.refresh(current)
        if self.buf2_panel.active:
            self.buf2_panel.refresh(current, self.arm_status)
            self.refresh_observation_roi()
            self.preview.default_reference = self.buf2_panel.values(self.buf2_panel.uv)
            self.buf2_editor.setEnabled(not self.buf2_panel.tracking and not self.buf2_panel.steps
                                        and self.buf2_panel.motion is None)
            if snapshot[0] != self.generation:
                return
        if self.fixed_pick or self.buf2_panel.active:
            stamp = current.get("read_time_monotonic_s")
            if current["status"] in ("stale", "camera_error"):
                if self.hsv_editor is not None and not self.hsv_editor.freeze.isChecked():
                    self.editor_frame = None
                    self.hsv_editor.clear_frame()
            elif stamp is not None:
                self.refresh_hsv_editor(image, stamp)
            else:
                self.refresh_hsv_editor()
        key = current["frame_id"], current["status"], current["detail"]
        if key != self.last_render:
            self.last_render = key
            self.render_result(image if current["status"] != "stale" else None, current, fps)

    def render_result(self, image, result, fps):
        status = STATUS[result["status"]]
        self.status_label.setText(status)
        self.detail.setText(result.get("detail", ""))
        self.detail.setVisible(bool(result.get("detail")))
        if image is not None and self.mode == "ring":
            image = self.ring_panel.draw(image)
            centers = result.get("ring_centers", {})
            result = dict(result, detections=[
                dict(item, center=centers.get(item["competition_id"], item["center"]))
                for item in result["detections"]
            ])
        elif image is not None and self.mode == "stack":
            image = self.buf2_panel.draw(image, result)
        self.preview.set_frame(image, result, status, show_contour=self.mode != "stack")
        if image is None:
            self.frame_stats.setText("—")
        else:
            timing = f"{result['processing_ms']:.0f} ms"
            self.frame_stats.setText(f"{fps:.1f} FPS   ·   {timing}" if fps else timing)
        if self.mode == "qr":
            text = result.get("text") if result.get("task") else None
            self.code.setText(text or "—")
            required = self.config["qr"]["confirmation_frames"]
            self.confirmation.setText(f"连续确认   {result.get('confirmation_count', 0)} / {required} 帧")
            task = result.get("task") or {}
            if result.get("valid") and task:
                self.buf2_panel.qr_task = task
            for key, value in self.task_values.items():
                numbers = task.get(key, [])
                value.setText(" → ".join(
                    COLORS[number] if key.endswith("colors") else str(number) for number in numbers
                ) or "—")
            return
        detections = result["detections"]
        hsv = self.mode == "stack" or (self.mode == "material" and (self.fixed_pick or self.hsv is not None))
        if hsv:
            detections = sorted(detections, key=lambda item: (item["competition_id"], -item["shape_score"]))
        elif self.mode == "material":
            # 调试表按权重类别顺序展示，不改变识别结果里的目标顺序。
            detections = sorted(detections, key=lambda item: item["class_id"])
        center_label = "HSV 定位像素" if hsv else "框中心像素"
        if self.mode == "ring":
            center_label = f"{len(result.get('ring_centers', {}))} 个圆心已确认"
        self.count.setText(f"{len(detections)} 个目标   ·   {center_label}")
        self.target_table.horizontalHeaderItem(3).setText("形状指标" if hsv else "置信度")
        self.target_table.setColumnWidth(0, 52 if hsv else 69)
        self.target_table.setColumnWidth(1, 38 if hsv else 50)
        self.target_table.setColumnWidth(3, 126 if hsv else 65)
        self.target_table.setRowCount(len(detections))
        for row, item in enumerate(detections):
            identity = item["competition_id"]
            u, v = item["center"]
            label = COLORS.get(identity, item["name"]) if self.mode in ("material", "stack") else item["name"]
            if hsv and item["ellipse"] is None:
                measure = f'{item["area"]:.0f} px²\n轮廓质心'
            elif hsv:
                short, long = sorted(item["ellipse"][1])
                measure = (f"{short:.0f}×{long:.0f} px · {item['area']:.0f} px²\n"
                           f"圆 {item['circularity']:.2f}  填 {item['fill_ratio']:.2f}\n"
                           f"贴 {item['edge_support']:.2f}  分 {item['shape_score']:.2f}")
            else:
                measure = f"{item['confidence']:.2f}"
            self.target_table.setRowHeight(row, 62 if hsv else self.target_table.verticalHeader().defaultSectionSize())
            values = (label, str(identity or "—"), f"{u:.1f}, {v:.1f}", measure)
            for col, value in enumerate(values):
                cell = QTableWidgetItem(value)
                cell.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                cell.setToolTip(f"{value}（短轴 × 长轴）" if hsv and col == 3 else value)
                self.target_table.setItem(row, col, cell)

    def closeEvent(self, event):
        if not self.closing:
            self.closing = True
            QApplication.instance().removeEventFilter(self)
            self.ring_panel.clear_measurement()
            self.buf2_panel.deactivate()
            self.fixed_panel.deactivate()
            self.stop_bench(force=True)
            self.timer.stop()
            self.centralWidget().setEnabled(False)
            self.status_label.setText("正在释放相机")
            self.worker.requestInterruption()
        if self.worker.isRunning():
            event.ignore()
            return
        if self.serial_link is not None:
            self.serial_link.close()
        event.accept()

    def worker_finished(self):
        if self.closing:
            self.close()


STYLES = """
QWidget { background: #121923; color: #e7edf5; }
QLabel, QCheckBox { background: transparent; }
QLabel#title { font-size: 29px; font-weight: bold; }
QLabel#section { font-size: 17px; font-weight: bold; }
QLabel#muted { color: #a4b4c9; }
QLabel#code { font-size: 23px; font-weight: bold; padding: 13px 7px; color: #8cddfb; }
QLabel#status { color: #8cddfb; padding: 8px; background: #203446; border-radius: 5px; }
QFrame#card { background: #192331; border: 1px solid #2b3a4d; border-radius: 9px; }
QFrame#card QStackedWidget, QFrame#card QStackedWidget > QWidget { background: transparent; }
QTabBar::tab { background: #1a2534; color: #b2c2d6; padding: 11px 24px; margin-right: 5px; }
QTabBar::tab:selected { color: #b9ecff; background: #233f54; border-bottom: 2px solid #64d8ff; }
QTabBar::tab:hover, QPushButton:hover { background: #2a4358; }
QPushButton { border: 1px solid #466079; border-radius: 5px; padding: 7px 14px; background: #233346; }
QPushButton:checked { border-color: #64d8ff; background: #294658; }
QPushButton:disabled, QDoubleSpinBox:disabled, QCheckBox:disabled, QComboBox:disabled { color: #8999ac; background: #1b2634; }
QTableWidget { background: #141d29; alternate-background-color: #202d3d; border: 1px solid #2d3a4c; }
QHeaderView::section { background: #233346; color: #d0deee; border: 0; padding: 7px 1px; }
QCheckBox::indicator { width: 14px; height: 14px; border: 1px solid #6d889f; border-radius: 3px; background: #172230; }
QCheckBox::indicator:checked { background: #64d8ff; border: 1px solid #b9ecff; }
"""


def load_pick_profiles(base_path, seed, capture):
    profiles = {}
    for stage in PICK_STAGES:
        path = base_path.with_name(f"{base_path.stem}_{stage}.json")
        profile = load_hsv_detector(path, capture, "raw_image_px").profile if path.exists() else seed
        profiles[stage] = path, HsvMaterialDetector(
            replace(profile, coordinate_space="raw_image_px", colors=dict(profile.colors), roi=None, light_percent=None)
        )
    path = base_path.with_name(f"{base_path.stem}_buf2.json")
    if path.exists():
        profiles["buf2"] = path, load_hsv_detector(path, capture, "raw_image_px")
    else:
        profile = profiles["observe"][1].profile
        profiles["buf2"] = path, HsvMaterialDetector(
            replace(profile, coordinate_space="raw_image_px", roi=None,
                    light_percent=None, colors=dict(profile.colors))
        )
    return profiles


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).with_name("config.json"))
    parser.add_argument("--raw", action="store_true", help="从原图模式启动")
    parser.add_argument("--device", help="覆盖推理设备，例如 cpu 或 0")
    add_material_options(parser)
    parser.add_argument("--serial-port", help="机械臂 STM32 的 Type-C 串口，例如 /dev/serial/by-id/…")
    parser.add_argument("--serial-debug", action="store_true", help="输出串口十六进制收发记录")
    parser.add_argument("--follow-only", action="store_true", help="直接进入红块 XY 跟随专用调试界面")
    args = parser.parse_args()
    if args.serial_debug and not args.serial_port:
        parser.error("--serial-debug 需要 --serial-port")
    if args.follow_only and (not args.serial_port or args.raw):
        parser.error("--follow-only 需要 --serial-port，并使用畸变矫正图像")
    try:
        hsv_path = material_profile_path(args)
        config = load_config(args.config, material_hsv=hsv_path is not None)
        space = "raw_image_px" if args.raw else "undistorted_image_px"
        hsv = None
        if hsv_path is not None:
            profile = HsvProfile.load(hsv_path)
            hsv = load_hsv_detector(hsv_path, config["capture"], space if args.follow_only else profile.coordinate_space)
            if args.raw and profile.coordinate_space != space:
                raise ValueError("原图模式需要原图 HSV 阈值配置")
        seed = hsv
        if seed is None:
            seed_path = material_profile_path(argparse.Namespace())
            profile = HsvProfile.load(seed_path)
            seed = load_hsv_detector(seed_path, config["capture"], profile.coordinate_space)
        pick_profiles = {} if args.follow_only else load_pick_profiles(
            hsv_path if args.material_hsv else DEFAULT_PROFILE, seed.profile, config["capture"],
        )
    except (OSError, AttributeError, TypeError, ValueError, KeyError) as exc:
        parser.exit(1, f"无法读取视觉配置：{exc}\n")
    if args.device is not None:
        config["inference"]["device"] = args.device

    # pip OpenCV 可能设置自己的 Qt 平台插件目录，PySide6 使用自身的 Qt6 插件。
    plugin_path = os.environ.get("QT_QPA_PLATFORM_PLUGIN_PATH", "")
    if "cv2" in Path(plugin_path).parts:
        plugins = QLibraryInfo.path(QLibraryInfo.LibraryPath.PluginsPath)
        os.environ["QT_QPA_PLATFORM_PLUGIN_PATH"] = str(Path(plugins) / "platforms")
    font_path = os.environ.get("QT_QPA_FONTDIR", "")
    if "cv2" in Path(font_path).parts:
        os.environ.pop("QT_QPA_FONTDIR")
    app = QApplication([])
    if "Noto Sans CJK SC" in QFontDatabase.families():
        app.setFont(QFont("Noto Sans CJK SC", 10))
    app.setStyleSheet(STYLES)
    window = DebugWindow(config, raw=args.raw, serial_port=args.serial_port,
                         serial_debug=args.serial_debug, hsv=hsv, hsv_path=hsv_path,
                         pick_profiles=pick_profiles,
                         follow_only=args.follow_only)
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
