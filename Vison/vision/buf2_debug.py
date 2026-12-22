"""BUF2 台架：空爪跟踪中间底料，停车后按示教点码垛。"""

from collections import deque
import json
from math import atan2, degrees, hypot
from pathlib import Path
from time import monotonic

import cv2
from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit,
    QPushButton, QSpinBox, QVBoxLayout, QWidget,
)

from Vison.vision.fixed_pick_debug import MOTION_ERRORS, SETUP_FAILURE_REASONS
from Vison.vision.material_colors import MATERIAL_COLORS
from Vison.vision.parking_control import ParkingPID
from Vison.vision.ring_debug import TABLE_ABOVE_Z_MM
from Vison.vision.task_code import parse_task_code
from Vison.vision.uart_protocol import (
    BASE_DRIVE_MAX_AGE_S, BENCH_CLAW_OPEN, SETUP_ARM_READY, SETUP_BASE_READY, SETUP_BUSY,
    SETUP_DONE, SETUP_FAULT,
    SETUP_FIXED_STORE_PREVIEW, SETUP_PARK_VIEW,
    SETUP_PLACE, SETUP_STOP, SETUP_TRAY_PICK,
)

CONFIG_PATH = Path(__file__).resolve().parents[2] / "runs" / "buf2_debug.json"
COLORS = {number: name for number, (_, name) in MATERIAL_COLORS.items()}


class Buf2Panel(QWidget):
    preview_requested = Signal()

    def __init__(self, config, session, light, ring_panel):
        super().__init__()
        self.session, self.light = session, light
        self.ring_panel = ring_panel
        self.path = CONFIG_PATH
        self.width, self.height = (config["capture"][key] for key in ("width", "height"))
        self.camera = config["cameras"]["work"]
        self.max_age = config["capture"]["max_frame_age_s"]
        self.qr_task = None
        self.active = self.observing = self.at_view = self.tracking = False
        self.motion = None
        self.steps = deque()
        self.stack_after_tracking = False
        self.measurement = None
        self.after = self.last_stamp = 0.0
        self.parking = ParkingPID()
        self.drive_request = None
        self.drive_started_at = None
        self.drive_finished_at = None
        self.arrival_frames = 0
        self.drive_acknowledged = False
        self.center = None
        self.points = {}
        self.tray_pose = None

        layout = QVBoxLayout(self)
        flow_box = QGroupBox("BUF2 流程测试")
        flow = QFormLayout(flow_box)
        self.view = QPushButton("到观察位")
        self.view.setToolTip("空爪到位后可追踪底料，夹着物料也可回观察位")
        self.track = QPushButton("追踪 2 号底料")
        self.stop = QPushButton("停止")
        self.take = QPushButton("取仓")
        self.take.setToolTip("托盘转到选中仓，夹取后带料回 BUF2 观察位")
        self.place = QPushButton("堆叠放置")
        self.single = QPushButton("堆叠 1 件")
        self.batch = QPushButton("连续堆叠 3 件")
        for buttons in ((self.view, self.track, self.stop), (self.take, self.place),
                        (self.single, self.batch)):
            row = QHBoxLayout()
            for button in buttons:
                row.addWidget(button)
            flow.addRow(row)
        self.slot = QComboBox()
        self.target = QComboBox()
        for number in (1, 2, 3):
            self.slot.addItem(f"{number} 号仓", number)
            self.target.addItem(f"{number} 号位", number)
        row = QHBoxLayout()
        row.addWidget(self.slot)
        row.addWidget(self.target)
        flow.addRow("单件仓／堆叠位", row)
        self.task_input = QLineEdit()
        self.task_input.setPlaceholderText("留空用已扫码任务 · 可填测试任务码")
        flow.addRow("任务码", self.task_input)
        self.mapping = QLabel()
        self.mapping.setWordWrap(True)
        flow.addRow(self.mapping)
        self.message = QLabel()
        self.message.setWordWrap(True)
        flow.addRow(self.message)
        self.link = QLabel()
        self.link.setWordWrap(True)
        flow.addRow(self.link)
        layout.addWidget(flow_box)

        self.observation_panel = QGroupBox("观察位")
        observation = QFormLayout(self.observation_panel)
        self.view_fields = self.pose_fields(
            observation, [field.value() for field in ring_panel.view_fields], "下降 Z (mm)",
        )
        self.brightness = QSpinBox()
        self.brightness.setRange(0, 100)
        self.brightness.setValue(ring_panel.view_light.value())
        self.brightness.setSuffix("%")
        self.brightness.setKeyboardTracking(False)
        observation.addRow("观察亮度", self.brightness)
        self.save_view = QPushButton("保存观察位和追踪参数")
        observation.addRow(self.save_view)
        layout.addWidget(self.observation_panel)

        self.tracking_panel = QGroupBox("2 号底料")
        tracking = QFormLayout(self.tracking_panel)
        self.color = QComboBox()
        self.color.addItem("自动 · 第一批 2 号位", None)
        for number, name in COLORS.items():
            self.color.addItem(name, number)
        tracking.addRow("锚定颜色", self.color)
        self.uv = [self.spin(0, size - 1, size / 2) for size in (self.width, self.height)]
        for label, field in zip(("目标 U (px)", "目标 V (px)"), self.uv):
            tracking.addRow(label, field)
        self.tolerance = self.spin(0.1, 99, ring_panel.parking_tolerance[0].value())
        self.tolerance.setSuffix(" px")
        tracking.addRow("位置容差", self.tolerance)
        self.frame_count = QSpinBox()
        self.frame_count.setRange(2, 10)
        self.frame_count.setValue(3)
        self.frame_count.setKeyboardTracking(False)
        tracking.addRow("稳定帧数", self.frame_count)
        self.align_heading = QCheckBox("同时对齐车身")
        self.align_heading.setToolTip("用 1、3 号底料中心的连线修角度，同步追踪 2 号底料")
        tracking.addRow(self.align_heading)
        self.yaw_tolerance = self.spin(0, 45, ring_panel.parking_tolerance[1].value())
        self.yaw_tolerance.setSuffix("°")
        tracking.addRow("车身角度容差", self.yaw_tolerance)
        self.capture_uv = QPushButton("读取底料中心为目标")
        tracking.addRow(self.capture_uv)
        self.readout = QLabel()
        self.readout.setWordWrap(True)
        tracking.addRow(self.readout)
        layout.addWidget(self.tracking_panel)

        self.point_panel = QGroupBox("堆叠点位")
        points = QFormLayout(self.point_panel)
        self.point_fields = self.pose_fields(points, (90, 32, 0), "堆叠 Z (mm)")
        self.preview_depth = QPushButton("到堆叠高度")
        self.preview_depth.setToolTip("走到选定点位并保持夹爪状态。Z 为 0 时到最高位。")
        self.save_point = QPushButton("保存当前点位")
        row = QHBoxLayout()
        row.addWidget(self.preview_depth)
        row.addWidget(self.save_point)
        points.addRow(row)
        layout.addWidget(self.point_panel)

        self.tray_panel = QGroupBox("仓口设置")
        tray = QFormLayout(self.tray_panel)
        self.tray_fields = self.pose_fields(
            tray, self.values(ring_panel.tray_fields[:3]), "出仓抓取 Z (mm)",
        )
        self.sync_tray = QPushButton("读取加工区仓口")
        self.save_tray = QPushButton("保存仓口")
        row = QHBoxLayout()
        row.addWidget(self.sync_tray)
        row.addWidget(self.save_tray)
        tray.addRow(row)
        layout.addWidget(self.tray_panel)

        self.load()
        self.select_point()
        self.update_mapping()
        self.view.clicked.connect(self.go_view)
        self.track.clicked.connect(self.start_tracking)
        self.stop.clicked.connect(self.stop_all)
        self.take.clicked.connect(self.take_piece)
        self.place.clicked.connect(self.place_piece)
        self.single.clicked.connect(self.single_cycle)
        self.batch.clicked.connect(self.batch_cycle)
        self.preview_depth.clicked.connect(self.try_depth)
        self.save_view.clicked.connect(self.save)
        self.save_point.clicked.connect(self.save_stack_point)
        self.sync_tray.clicked.connect(self.load_tray_from_ring)
        self.save_tray.clicked.connect(self.save_tray_pose)
        self.target.currentIndexChanged.connect(self.select_point)
        self.task_input.editingFinished.connect(self.settings_changed)
        self.color.currentIndexChanged.connect(self.settings_changed)
        self.align_heading.toggled.connect(self.settings_changed)
        self.capture_uv.clicked.connect(self.capture_center)
        self.brightness.valueChanged.connect(self.apply_light)
        for field in (*self.uv, self.tolerance, self.frame_count):
            field.valueChanged.connect(self.clear_samples)
        for field in self.view_fields:
            field.valueChanged.connect(self.pose_changed)
        self.refresh(None, None)

    @staticmethod
    def spin(low, high, value):
        field = QDoubleSpinBox()
        field.setRange(low, high)
        field.setValue(value)
        field.setKeyboardTracking(False)
        return field

    def pose_fields(self, form, pose, z_label):
        fields = []
        for label, low, high, value in zip(
            ("云台 (°)", "伸出 (mm)", z_label), (-180, 0, 0), (180, 200, 171.87), pose,
        ):
            field = self.spin(low, high, value)
            form.addRow(label, field)
            fields.append(field)
        return fields

    @staticmethod
    def values(fields):
        return tuple(field.value() for field in fields)

    def load(self):
        try:
            saved = json.loads(self.path.read_text(encoding="utf-8"))
            for field, value in zip(self.view_fields, saved.get("view_pose", ())):
                field.setValue(value)
            if saved.get("image") == [self.camera, self.width, self.height]:
                for field, value in zip(self.uv, saved.get("target_uv", ())):
                    field.setValue(value)
            self.color.setCurrentIndex(max(0, self.color.findData(saved.get("color"))))
            self.task_input.setText(saved.get("test_task", ""))
            self.brightness.setValue(saved.get("light", self.brightness.value()))
            self.tolerance.setValue(saved.get("tolerance", self.tolerance.value()))
            self.frame_count.setValue(saved.get("frames", 3))
            self.align_heading.setChecked(saved.get("align_heading", False) is True)
            self.yaw_tolerance.setValue(saved.get("yaw_tolerance", self.yaw_tolerance.value()))
            for key, pose in saved.get("points", {}).items():
                if key in ("1", "2", "3") and self.valid_pose(pose):
                    self.points[int(key)] = tuple(pose)
            tray = saved.get("tray")
            if self.valid_pose(tray):
                self.tray_pose = tuple(tray)
                for field, value in zip(self.tray_fields, tray):
                    field.setValue(value)
        except FileNotFoundError:
            pass
        except (OSError, AttributeError, TypeError, ValueError) as exc:
            self.message.setText(f"读取 BUF2 参数失败 · {exc}")

    @staticmethod
    def valid_pose(pose):
        return (isinstance(pose, (tuple, list)) and len(pose) == 3
                and all(isinstance(value, (int, float)) and low <= value <= high
                        for value, low, high in zip(pose, (-180, 0, 0), (180, 200, 171.87))))

    def save(self, *, points=None, tray=None):
        points = self.points if points is None else points
        tray = self.tray_pose if tray is None else tray
        data = {
            "image": [self.camera, self.width, self.height],
            "view_pose": self.values(self.view_fields), "target_uv": self.values(self.uv),
            "color": self.color.currentData(), "test_task": self.task_input.text().strip(),
            "light": self.brightness.value(), "tolerance": self.tolerance.value(),
            "align_heading": self.align_heading.isChecked(), "yaw_tolerance": self.yaw_tolerance.value(),
            "frames": self.frame_count.value(),
            "points": points, "tray": tray,
        }
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            pending = self.path.with_suffix(".tmp")
            pending.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            pending.replace(self.path)
        except OSError as exc:
            self.message.setText(f"保存失败 · {exc}")
            return False
        self.points, self.tray_pose = points, tray
        self.message.setText("BUF2 参数已保存")
        return True

    def save_stack_point(self):
        points = self.points.copy()
        points[self.target.currentData()] = self.values(self.point_fields)
        self.save(points=points)

    def save_tray_pose(self):
        self.save(tray=self.values(self.tray_fields))

    def load_tray_from_ring(self):
        for field, source in zip(self.tray_fields, self.ring_panel.tray_fields):
            field.setValue(source.value())
        self.message.setText("已读取加工区的出仓点")

    def select_point(self):
        number = self.target.currentData()
        self.point_panel.setTitle(f"堆叠点位 · {number} 号")
        pose = self.points.get(number, (*self.ring_panel.point_pose(number)[:2], 0))
        for field, value in zip(self.point_fields, pose):
            field.setValue(value)

    def task(self):
        text = self.task_input.text().strip()
        return parse_task_code(text) if text else self.qr_task

    def target_color(self):
        if (manual := self.color.currentData()) is not None:
            return manual
        try:
            task = self.task()
        except ValueError:
            return None
        return task["first_colors"][task["first_positions"].index(2)] if task else None

    def observation_colors(self):
        if self.align_heading.isChecked():
            try:
                task = self.task()
            except ValueError:
                task = None
            if task:
                return frozenset(task["first_colors"])
            return frozenset(COLORS)
        color = self.target_color()
        return frozenset() if color is None else frozenset((color,))

    def bottom_centers(self, result):
        by_color = {}
        for item in (result or {}).get("detections", ()):
            by_color.setdefault(item["competition_id"], []).append(tuple(item["center"]))
        unique = {color: points[0] for color, points in by_color.items() if len(points) == 1}
        anchor = unique.get(self.target_color())
        centers = {} if anchor is None else {2: anchor}
        if not self.align_heading.isChecked() or anchor is None:
            return centers
        try:
            task = self.task()
        except ValueError:
            task = None
        if task:
            colors = dict(zip(task["first_positions"], task["first_colors"]))
            if colors[2] != self.target_color():
                return centers
            centers.update({number: unique[colors[number]] for number in (1, 3)
                            if colors[number] in unique})
        elif len(by_color) == len(unique) == 3:
            ends = sorted(point for color, point in unique.items() if color != self.target_color())
            if ends[0][0] < anchor[0] < ends[1][0]:
                centers.update({1: ends[0], 3: ends[1]})
        return centers

    @staticmethod
    def bottom_angle(centers):
        if 1 not in centers or 3 not in centers:
            return None
        (u1, v1), (u3, v3) = centers[1], centers[3]
        if hypot(u3 - u1, v3 - v1) < 20:
            return None
        return (degrees(atan2(v3 - v1, u3 - u1)) + 90) % 180 - 90

    def draw(self, image, result):
        if not self.align_heading.isChecked():
            return image
        centers = self.bottom_centers(result)
        if not centers:
            return image
        annotated = image.copy()
        for number, center in centers.items():
            u, v = map(round, center)
            cv2.putText(annotated, str(number), (u + 8, v - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (80, 240, 80), 2)
        if self.bottom_angle(centers) is not None:
            cv2.line(annotated, tuple(map(round, centers[1])), tuple(map(round, centers[3])),
                     (80, 240, 80), 2, cv2.LINE_AA)
        return annotated

    def update_mapping(self):
        try:
            task = self.task()
        except ValueError as exc:
            self.mapping.setText(str(exc))
            return
        if task is None:
            self.mapping.setText("连续三件需扫码或输入测试任务码")
            return
        targets = dict(zip(task["first_colors"], task["first_positions"]))
        bottom = "、".join(f"{number} 号{COLORS[color]}" for color, number in
                           sorted(targets.items(), key=lambda item: item[1]))
        order = " → ".join(f"{slot} 仓{COLORS[color]}叠 {targets[color]} 号"
                           for slot, color in enumerate(task["second_colors"], 1))
        self.mapping.setText(f"BUF1 底料计划 · {bottom}\n{order}")

    def settings_changed(self):
        self.update_mapping()
        self.clear_samples()
        self.preview_requested.emit()

    def clear_samples(self):
        self.measurement = None
        self.center = None
        self.last_stamp = 0.0
        self.after = monotonic()

    def apply_light(self):
        if self.active:
            self.light.apply(self.brightness.value())
            self.clear_samples()

    def pose_changed(self):
        self.at_view = False
        self.clear_samples()

    def capture_center(self):
        if self.center is not None:
            center = self.center
            for field, value in zip(self.uv, center):
                field.setValue(value)
            self.message.setText("已读取底料中心 · 保存观察位和追踪参数可保留")

    def command(self, action, pose, label, *, slot=None):
        sent = monotonic()
        encoded = tuple(round(value * 100) for value in pose)
        request = self.session.setup_command(action, *encoded, slot=slot)
        self.motion = request, sent, action, label
        self.at_view = False
        self.clear_samples()
        self.message.setText(f"{label} · 等待 32")
        self.controls(None, None)

    def go_view(self):
        self.apply_light()
        self.observing = True
        self.preview_requested.emit()
        pose = self.values(self.view_fields)
        snapshot, _ = self.session.status_snapshot()
        if snapshot and not snapshot[1].flags & BENCH_CLAW_OPEN:
            self.command(SETUP_FIXED_STORE_PREVIEW, pose, "带料回 BUF2 观察位")
        else:
            self.command(SETUP_PARK_VIEW, pose, "到 BUF2 观察位")

    def start_tracking(self):
        if self.target_color() is None:
            self.message.setText("先设置 2 号位颜色或读取任务码")
            return
        now = monotonic()
        if self.session is None or not self.session.supports_base_drive(now, combined=self.align_heading.isChecked()):
            detail = ("两板未报告平移与转向联合控制，可关闭「同时对齐车身」单测平移"
                      if self.align_heading.isChecked() else "两板未报告连续速度能力")
            self.cancel(detail, keep_view=True)
            return
        if self.align_heading.isChecked():
            try:
                task = self.task()
            except ValueError:
                task = None
            if task and self.target_color() != task["first_colors"][task["first_positions"].index(2)]:
                self.cancel("锚定颜色与任务码的 2 号底料不同，请选自动或修正测试任务码", keep_view=True)
                return
        self.observing = True
        self.preview_requested.emit()
        self.tracking = True
        self.parking.reset()
        self.arrival_frames = 0
        self.drive_acknowledged = False
        self.clear_samples()
        self.message.setText("追踪 2 号底料中心 · 等待画面")
        self.controls(None, None)

    def cancel(self, message, *, send_stop=False, keep_view=False):
        if self.session is not None:
            self.session.clear_base_drive()
            if send_stop:
                self.session.setup_command(SETUP_STOP)
        self.drive_request = self.drive_started_at = self.drive_finished_at = None
        self.arrival_frames = 0
        self.drive_acknowledged = False
        self.motion = None
        self.steps.clear()
        self.stack_after_tracking = self.tracking = False
        if not keep_view:
            self.at_view = False
        self.clear_samples()
        self.message.setText(message)
        self.controls(None, None)

    def stop_all(self):
        self.cancel("已停止 BUF2 调试", send_stop=True, keep_view=self.motion is None)

    def deactivate(self):
        self.active = False
        if self.motion or self.tracking or self.steps:
            self.stop_all()
        self.at_view = False
        self.clear_samples()

    def stack_step(self, number, pose):
        if pose[2] <= TABLE_ABOVE_Z_MM:
            raise ValueError(f"{number} 号堆叠 Z 须大于固件放后抬升位 {TABLE_ABOVE_Z_MM:g} mm")
        return SETUP_PLACE, pose, None, f"堆叠到 {number} 号位"

    def take_step(self, slot):
        pose = self.values(self.tray_fields)
        if pose[2] <= 0:
            raise ValueError("请填写出仓抓取 Z")
        return SETUP_TRAY_PICK, pose, slot, f"从 {slot} 号仓取料 · 出仓 Z {pose[2]:g} mm"

    def take_piece(self):
        try:
            take = self.take_step(self.slot.currentData())
        except ValueError as exc:
            self.message.setText(str(exc))
            return
        # 使用可带料移动的指令，普通观察位指令要求空爪。
        self.steps.extend((
            take,
            (SETUP_FIXED_STORE_PREVIEW, self.values(self.view_fields), None, "带料回 BUF2 观察位"),
        ))
        self.apply_light()
        self.observing = True
        self.preview_requested.emit()
        self.advance()

    def try_depth(self):
        pose = self.values(self.point_fields)
        self.command(SETUP_FIXED_STORE_PREVIEW, pose,
                     f"到 {self.target.currentData()} 号堆叠高度 · Z {pose[2]:g} mm")

    def place_piece(self):
        self.run_stack()

    def single_cycle(self):
        self.run_stack(take=True, follow=True)

    def batch_cycle(self):
        self.run_stack(take=True, batch=True)

    def run_stack(self, *, take=False, batch=False, follow=False):
        try:
            if (batch or follow) and self.target_color() is None:
                raise ValueError("先设置 2 号位颜色或读取任务码")
            if (batch or follow) and not self.session.supports_base_drive(
                    monotonic(), combined=self.align_heading.isChecked()):
                raise ValueError("两板未就绪，无法开始 BUF2 连续视觉对位")
            if batch:
                task = self.task()
                if task is None:
                    raise ValueError("先扫码或输入测试任务码")
                targets = dict(zip(task["first_colors"], task["first_positions"]))
                if self.target_color() != next(color for color, number in targets.items() if number == 2):
                    raise ValueError("锚定颜色与任务码的 2 号底料不同，请选自动或修正测试任务码")
                plan = [(slot, targets[color]) for slot, color in enumerate(task["second_colors"], 1)]
                if any(number not in self.points for _, number in plan):
                    raise ValueError("先示教并保存 1～3 号堆叠点")
            else:
                plan = [(self.slot.currentData(), self.target.currentData())]
            steps = []
            for slot, number in plan:
                if take:
                    steps.append(self.take_step(slot))
                pose = self.points[number] if batch else self.values(self.point_fields)
                steps.append(self.stack_step(number, pose))
        except ValueError as exc:
            self.message.setText(str(exc))
            return
        self.steps.extend(steps)
        if batch or follow:
            self.stack_after_tracking = True
            if self.at_view:
                self.start_tracking()
            else:
                self.go_view()
        else:
            self.advance()

    def advance(self):
        if self.steps:
            action, pose, slot, label = self.steps.popleft()
            self.command(action, pose, label, slot=slot)
        else:
            self.message.setText("堆叠动作完成")

    def refresh(self, result, arm):
        now = monotonic()
        snapshot = self.session.setup_snapshot() if self.session else None
        setup = snapshot[1] if snapshot and now - snapshot[0] < 0.8 else None
        if self.motion:
            request, sent, action, label = self.motion
            finished = setup and snapshot[0] >= sent and setup[0] == request and setup[1] != SETUP_BUSY
            if finished and action == SETUP_TRAY_PICK and setup[1] == SETUP_DONE:
                feedback, _ = self.session.status_snapshot()
                # 状态查询先回动作结果，再回夹爪状态。等待本次完成后的夹爪反馈。
                finished = feedback is not None and feedback[0] >= snapshot[0]
                if finished and feedback[1].flags & BENCH_CLAW_OPEN:
                    self.cancel(f"{label} · 32 仍报告张爪，后续动作已取消")
                    self.controls(setup, feedback[1])
                    return
            if finished:
                self.motion = None
                if setup[1] != SETUP_DONE:
                    reason = (MOTION_ERRORS.get(setup[2] >> 4, "运动故障")
                              if setup[1] == SETUP_FAULT else "32 未完成，请检查夹爪和点位")
                    self.cancel(f"{label} · {reason}")
                elif action == SETUP_PARK_VIEW:
                    self.at_view = True
                    self.clear_samples()
                    if self.stack_after_tracking:
                        self.start_tracking()
                    else:
                        self.message.setText("观察位已到达")
                elif self.steps:
                    self.advance()
                else:
                    self.message.setText(f"{label} · 32 动作完成")
            elif snapshot is None:
                self.cancel(f"{label} · 串口断开，请核对实际料位")
            else:
                detail = "等待串口状态更新" if setup is None else "等待 32 完成"
                self.message.setText(f"{label} · {detail}")
        if self.at_view and self.motion is None:
            self.observe_center(result, now)
            if self.tracking:
                self.update_drive(now, snapshot, setup, arm)
        self.controls(setup, arm)

    def observe_center(self, result, now):
        self.measurement = None
        if self.light.request is not None:
            self.clear_samples()
            return
        result = result or {}
        stamp = result.get("read_time_monotonic_s")
        centers = self.bottom_centers(result) if (
            result.get("valid") and result.get("coordinate_space") == "raw_image_px"
            and stamp is not None and self.after < stamp <= now
            and now - stamp <= min(self.max_age, BASE_DRIVE_MAX_AGE_S)
        ) else {}
        self.center = centers.get(2)
        if self.center is None:
            self.readout.setText("等待 2 号底料")
            return
        angle = self.bottom_angle(centers)
        target_u, target_v = self.values(self.uv)
        du, dv = self.center[0] - target_u, self.center[1] - target_v
        self.measurement = stamp, (du, dv, angle)
        angle_text = ""
        if self.align_heading.isChecked():
            angle_text = " · 等待 1、3 号底料" if angle is None else f" · 连线 {angle:+.2f}°"
        self.readout.setText(f"{COLORS[self.target_color()]} · ΔU {du:+.1f}，ΔV {dv:+.1f} px{angle_text}")

    def update_drive(self, now, snapshot, setup, arm):
        if setup is None:
            self.cancel("连续追踪已停止 · 等待两板状态", send_stop=snapshot is not None)
            return
        if arm is None and self.drive_request is None:
            self.message.setText("等待机械臂状态")
            return
        if arm is None:
            self.cancel("连续追踪已停止 · 机械臂状态丢失", send_stop=True)
            return
        if not arm.flags & BENCH_CLAW_OPEN:
            self.cancel("连续追踪已停止 · 夹爪已合", send_stop=True)
            return
        if not self.session.supports_base_drive(now, combined=self.align_heading.isChecked()):
            self.cancel("连续追踪已停止 · 两板连续速度状态丢失", send_stop=True)
            return
        if self.drive_request is not None and snapshot[0] >= self.drive_started_at and setup[0] == self.drive_request:
            if setup[1] == SETUP_BUSY:
                self.drive_acknowledged = True
            elif setup[1] == SETUP_DONE and self.drive_finished_at is not None:
                self.finish_tracking()
                return
            elif self.drive_acknowledged or setup[1] != SETUP_DONE:
                self.cancel("连续追踪已停止 · 底盘回报未完成", send_stop=True, keep_view=True)
                return
        if self.drive_finished_at is not None:
            if now - self.drive_finished_at > 2.0:
                self.cancel("未收到底盘停轮回执", send_stop=True)
            return
        if self.drive_request is not None and not self.drive_acknowledged and now - self.drive_started_at > 1.0:
            self.cancel("未收到底盘速度指令回执", send_stop=True)
            return
        if self.measurement is None:
            self.arrival_frames = 0
            self.parking.discard_measurement()
            if self.drive_request is not None:
                self.session.drive_base(self.drive_request, now, (0, 0, 0))
            self.message.setText("等待 2 号底料 · 底盘零速")
            return
        if self.drive_request is None and not setup[2] & SETUP_BASE_READY:
            self.message.setText("等待底盘就绪")
            return
        stamp, error = self.measurement
        if stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        gains = self.values(self.ring_panel.parking_gains)
        directions = tuple(field.currentData() for field in self.ring_panel.parking_directions)
        directions = self.ring_panel.parking.effective_directions(directions)
        if (directions[0] <= 2) == (directions[1] <= 2):
            self.cancel("检查 BUF1 的 X/Y 方向设置", send_stop=True, keep_view=True)
            return
        align = self.align_heading.isChecked()
        position_tolerance, yaw_tolerance = self.tolerance.value(), self.yaw_tolerance.value()
        velocity = self.parking.velocity(
            error, stamp, (gains[:3], gains[3:6], gains[6:]), directions, align_heading=align,
            position_tolerance=position_tolerance, yaw_tolerance=yaw_tolerance, combined=align,
        )
        if velocity is None:
            self.arrival_frames = 0
            if self.drive_request is not None:
                self.session.drive_base(self.drive_request, stamp, (0, 0, 0))
            self.message.setText("等待 1、3 号底料 · 底盘零速")
            return
        at_target = hypot(*error[:2]) <= position_tolerance and (not align or abs(error[2]) <= yaw_tolerance)
        if not at_target and not any(velocity):
            self.cancel("视觉 PID 输出为零，请检查 BUF1 的 PID 参数", send_stop=True, keep_view=True)
            return
        self.arrival_frames = self.arrival_frames + 1 if at_target and not any(velocity) else 0
        if self.arrival_frames >= self.frame_count.value():
            if self.drive_request is None:
                self.finish_tracking()
            elif not self.session.finish_base_drive(self.drive_request, stamp):
                self.finish_tracking()
            else:
                self.drive_finished_at = now
                self.message.setText("视觉已到位 · 等待底盘停轮")
            return
        if any(velocity) and self.drive_request is None:
            self.drive_request = self.session.begin_base_drive()
            self.drive_started_at = now
        if self.drive_request is not None:
            self.session.drive_base(self.drive_request, stamp, velocity)
        self.message.setText(f"连续 PID · 前后 {velocity[0]:+d}% · 横移 {velocity[1]:+d}% · 转向 {velocity[2]:+d}%")

    def finish_tracking(self):
        self.session.clear_base_drive()
        self.drive_request = self.drive_started_at = self.drive_finished_at = None
        self.tracking = False
        self.message.setText("2 号底料和车身已对准" if self.align_heading.isChecked() else "2 号底料已对准")
        if self.stack_after_tracking:
            self.stack_after_tracking = False
            self.advance()

    def controls(self, setup, arm):
        idle = not (self.motion or self.tracking or self.steps)
        ready = bool(self.active and idle and arm and setup and setup[2] & SETUP_ARM_READY)
        claw_open = bool(arm and arm.flags & BENCH_CLAW_OPEN)
        for widget in (self.observation_panel, self.tracking_panel, self.point_panel, self.tray_panel,
                       self.target, self.slot, self.task_input):
            widget.setEnabled(idle)
        self.view.setEnabled(ready)
        self.track.setEnabled(ready and claw_open and self.at_view and self.target_color() is not None)
        self.stop.setEnabled(bool(self.session and (not idle or (setup and setup[1] == SETUP_BUSY))))
        self.capture_uv.setEnabled(idle and self.at_view and self.center is not None)
        self.take.setEnabled(ready and claw_open)
        self.place.setEnabled(ready and not claw_open)
        self.preview_depth.setEnabled(ready)
        self.single.setEnabled(ready and claw_open)
        self.batch.setEnabled(ready and claw_open)
        if self.session is None:
            text = "机械臂串口未启用"
        elif not idle:
            text = "正在执行 BUF2 测试"
        elif (setup and setup[1] == SETUP_FAULT and arm and setup[2] >> 4 in (0, 11)
              and arm.reason in SETUP_FAILURE_REASONS):
            text = f"机械臂 32 · {SETUP_FAILURE_REASONS[arm.reason]}"
        elif ready:
            text = "机械臂 32 已就绪"
        else:
            text = "等待机械臂 32 点位就绪"
        self.link.setText(text)
