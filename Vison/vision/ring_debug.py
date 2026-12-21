"""放置调试的对车姿态、车身对齐和固定落点。"""

from collections import deque
import csv
from datetime import datetime
import json
from math import cos, radians, sin
from pathlib import Path
from time import monotonic

import cv2
from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QComboBox, QDoubleSpinBox, QFormLayout, QGroupBox, QHBoxLayout, QLabel, QPushButton, QSpinBox, QVBoxLayout, QWidget,
)

from Vison.vision.parking_control import ParkingControl
from Vison.vision.ring_alignment import angle_delta, station_angle
from Vison.vision.fixed_pick_debug import DEFAULT_STORE_POSE
from Vison.vision.uart_protocol import (
    ARM_HAS_RING_MEASURE, BENCH_CLAW_OPEN, RING_PARKING, RING_PLACEMENT, SETUP_ABOVE, SETUP_ARM_READY,
    SETUP_BASE_READY, SETUP_BUSY, SETUP_CLAW, SETUP_DONE, SETUP_FAULT, SETUP_JOG, SETUP_NUDGE,
    SETUP_PARK_VIEW, SETUP_PICK, SETUP_PLACE, SETUP_REJECTED, SETUP_STOP, SETUP_STOPPED, SETUP_TRY,
    SETUP_TRAY_PICK, SETUP_TRAY_SELECT, SETUP_TRAY_STORE,
)

DIRECTORY = Path(__file__).resolve().parents[2] / "runs"
DEFAULT_PARKING_POSE = (90.0, 32.0, 20.0)
TRAY_ANGLES = (-180, 0, -90)
TABLE_ABOVE_Z_MM = 20.0  # ARM_PICK_PLACE_OBSERVE_DOWN_MM
TRANSFER_LABELS = {
    SETUP_TRAY_SELECT: "转到 {slot} 仓",
    SETUP_TRAY_PICK: "从 {slot} 仓取料",
    SETUP_PLACE: "放到 {target} 号靶",
    SETUP_PICK: "从 {target} 号靶抓回",
    SETUP_TRAY_STORE: "存回 {slot} 仓",
}
TRAY_ACTIONS = (SETUP_TRAY_SELECT, SETUP_TRAY_PICK, SETUP_TRAY_STORE)


class RingDebugPanel(QWidget):
    changed = Signal()

    def __init__(self, config, session, *, light=None, tray_pose=DEFAULT_STORE_POSE):
        super().__init__()
        self.session = session
        self.light = light
        self.width, self.height = (config["capture"][key] for key in ("width", "height"))
        self.max_age = config["capture"]["max_frame_age_s"]
        self.camera = config["cameras"]["work"]
        self.path = DIRECTORY / "ring_debug.json"
        self.result = None
        self.waiting = None
        self.parking = ParkingControl()
        self.parking_phase = None
        self.at_parking_view = False
        self.positioned = False
        self.base_ready = False
        self.pending_place_depth = None
        self.motion = None
        self.motion_label = None
        self.batch_steps = deque()
        self.batch_name = None
        self.after = 0.0
        self.parking_frame = None
        self.parking_samples = 0
        self.aligned = False
        self.active = False
        self.points = {}
        self.pose_text = QLabel()
        self.pose_text.setWordWrap(True)

        self.mode = QComboBox()
        self.mode.addItem("车身对齐测量", RING_PARKING)
        self.mode.addItem("放置落点测量", RING_PLACEMENT)
        self.target = QComboBox()
        for number in (2, 1, 3):
            self.target.addItem(f"{number} 号靶", number)
        self.readout = QLabel()
        self.readout.setWordWrap(True)
        self.message = QLabel()
        self.message.setWordWrap(True)
        self.record = QPushButton("记录测量")
        self.send = QPushButton("发给 STM32")
        self.position = QPushButton("到 2 号目标位置")
        self.position.setToolTip("按 2 号靶心的像素偏差平移底盘")
        self.align = QPushButton("对齐车身")
        self.align.setToolTip("按三靶拟合线修航向，并继续修正 2 号靶心位置")
        self.stop = QPushButton("停止")
        self.view = QPushButton("到对车观察位")
        self.claw = QPushButton("开合夹爪")
        self.place = QPushButton("放到选中靶")
        self.pick = QPushButton("从选中靶抓回")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 4, 0, 0)
        layout.setSpacing(4)
        layout.addWidget(self.mode)
        row = QHBoxLayout()
        row.addWidget(self.view)
        row.addWidget(self.claw)
        row.addWidget(self.stop)
        layout.addLayout(row)
        row = QHBoxLayout()
        row.addWidget(self.position)
        row.addWidget(self.align)
        layout.addLayout(row)
        self.key_hint = QLabel("点画面后按 W/S 前后、A/D 左右、Q/E 逆／顺时针，Esc 停止")
        self.key_hint.setWordWrap(True)
        layout.addWidget(self.key_hint)
        layout.addWidget(self.message)
        layout.addWidget(self.readout)
        layout.addWidget(self.pose_text)
        row = QHBoxLayout()
        row.addWidget(self.record)
        row.addWidget(self.send)
        layout.addLayout(row)
        self.parking_panel = QWidget()
        settings = QFormLayout(self.parking_panel)
        settings.setContentsMargins(0, 0, 0, 0)
        self.view_fields = []
        axes = (("云台 °", -180, 180), ("伸出 mm", 0, 200), ("下降 mm", 0, 171.87))
        for (label, minimum, maximum), value in zip(axes, DEFAULT_PARKING_POSE):
            field = QDoubleSpinBox()
            field.setRange(minimum, maximum)
            field.setValue(value)
            field.setKeyboardTracking(False)
            settings.addRow(f"观察位{label}", field)
            self.view_fields.append(field)
        self.parking_uv = []
        for label, limit in (("2 号目标 U", self.width), ("2 号目标 V", self.height)):
            field = QDoubleSpinBox()
            field.setRange(0, limit - 1)
            field.setValue(limit / 2)
            field.setSuffix(" px")
            field.setKeyboardTracking(False)
            settings.addRow(label, field)
            self.parking_uv.append(field)
        self.view_light = QSpinBox()
        self.view_light.setRange(0, 100)
        self.view_light.setValue(50)
        self.view_light.setSuffix("%")
        self.view_light.setKeyboardTracking(False)
        settings.addRow("对车亮度", self.view_light)
        self.capture_uv = QPushButton("读取 2 号靶心")
        self.store_parking = QPushButton("保存对车参数")
        row = QHBoxLayout()
        row.addWidget(self.capture_uv)
        row.addWidget(self.store_parking)
        settings.addRow(row)
        layout.addWidget(self.parking_panel)
        self.point_panel = QWidget()
        points = QVBoxLayout(self.point_panel)
        points.setContentsMargins(0, 0, 0, 0)
        points.setSpacing(4)
        self.point_fields = []
        form = QFormLayout()
        form.addRow("目标", self.target)
        for label, minimum, maximum in (("云台 °", -180, 180), ("伸出 mm", 0, 200),
                                        ("放置下降 mm", 0, 171.87), ("抓取下降 mm", 0, 171.87)):
            field = QDoubleSpinBox()
            field.setRange(minimum, maximum)
            form.addRow(label, field)
            self.point_fields.append(field)
        points.addLayout(form)
        self.tray_panel = QGroupBox("车载仓与批次")
        tray = QFormLayout(self.tray_panel)
        self.slot = QComboBox()
        for slot, angle in enumerate(TRAY_ANGLES, start=1):
            self.slot.addItem(f"{slot} 仓  ({angle}°)", slot)
        tray.addRow("当前仓位", self.slot)
        self.tray_fields = []
        yaw, out, down = tray_pose
        for label, low, high, value in (
            ("仓口云台 °", -180, 180, yaw), ("仓口伸出 mm", 0, 200, out),
            ("出仓抓取 Z mm", 0, 171.87, down), ("回仓放置 Z mm", 0, 171.87, down),
        ):
            field = QDoubleSpinBox()
            field.setRange(low, high)
            field.setValue(value)
            field.setKeyboardTracking(False)
            self.tray_fields.append(field)
            tray.addRow(label, field)
        self.select_slot = QPushButton("转到选中仓")
        self.tray_pick = QPushButton("从选中仓取料")
        self.tray_store = QPushButton("存回选中仓")
        self.save_tray = QPushButton("保存仓口参数")
        self.batch_place = QPushButton("全流程放置")
        self.batch_pick = QPushButton("全流程抓回")
        self.batch_targets = []
        row = QHBoxLayout()
        for target in (1, 2, 3):
            choice = QComboBox()
            for number in (1, 2, 3):
                choice.addItem(str(number), number)
            choice.setCurrentIndex(target - 1)
            self.batch_targets.append(choice)
            row.addWidget(choice)
        tray.addRow("1／2／3 仓 → 靶号", row)
        for pair in ((self.select_slot, self.save_tray), (self.tray_pick, self.place),
                     (self.pick, self.tray_store), (self.batch_place, self.batch_pick)):
            row = QHBoxLayout()
            for button in pair:
                row.addWidget(button)
            tray.addRow(row)
        points.addWidget(self.tray_panel)
        self.capture_point = QPushButton("读取当前 XYZ")
        self.capture_point.setToolTip("实测 Z 填入下拉框所选的放置或抓取高度")
        self.store_point = QPushButton("保存点位")
        self.above = QPushButton("到靶上方")
        self.above.setToolTip("到所选靶的云台角和伸出量，Z 使用固件上方位")
        self.to_place_depth = QPushButton("到放置高度")
        self.to_place_depth.setToolTip("先到所选靶上方，再降到放置 Z 并保持当前夹爪状态")
        self.try_down = QPushButton("试降")
        self.try_kind = QComboBox()
        self.try_kind.addItems(("试降到放置高度", "试降到抓取高度"))
        self.jog_axis = QComboBox()
        self.jog_axis.addItems(("云台 1°", "伸出 1 mm", "下降 1 mm"))
        self.jog_minus, self.jog_plus = QPushButton("−"), QPushButton("+")
        row = QHBoxLayout()
        for control in (self.jog_axis, self.jog_minus, self.jog_plus):
            row.addWidget(control)
        points.addLayout(row)
        points.addWidget(self.try_kind)
        for pair in ((self.capture_point, self.store_point), (self.above, self.to_place_depth), (self.try_down,)):
            row = QHBoxLayout()
            for control in pair:
                row.addWidget(control)
            points.addLayout(row)
        layout.addWidget(self.point_panel)
        try:
            if self.path.exists():
                saved = json.loads(self.path.read_text(encoding="utf-8"))
                if saved["camera"] != self.camera or saved["size"] != [self.width, self.height]:
                    raise ValueError("相机或分辨率已变，请重新保存基准")
                self.view_light.setValue(saved.get("view_light", 50))
                for key, fields in (("parking_pose", self.view_fields), ("parking_uv", self.parking_uv),
                                    ("tray_pose", self.tray_fields)):
                    values = saved.get(key, ())
                    if len(values) == len(fields) and all(
                        field.minimum() <= value <= field.maximum() for field, value in zip(fields, values)
                    ):
                        for field, value in zip(fields, values):
                            field.setValue(value)
                targets = saved.get("batch_targets", (1, 2, 3))
                if sorted(targets) == [1, 2, 3]:
                    for choice, number in zip(self.batch_targets, targets):
                        choice.setCurrentIndex(choice.findData(number))
                for key, values in saved.get("points", {}).items():
                    if key in ("place1", "place2", "place3") and len(values) == 4 and all(
                        field.minimum() <= value <= field.maximum()
                        for field, value in zip(self.point_fields, values)
                    ):
                        self.points[key] = values
                if "parking_pose" not in saved and (pose := self.points.get("place2")):
                    for field, value in zip(self.view_fields[:2], pose[:2]):
                        field.setValue(value)
        except (OSError, ValueError, AttributeError, KeyError, TypeError) as exc:
            self.message.setText(f"读取放置参数失败 · {exc}")

        self.mode.currentIndexChanged.connect(self.select)
        self.target.currentIndexChanged.connect(self.select)
        self.record.clicked.connect(self.record_sample)
        self.send.clicked.connect(self.send_sample)
        self.position.clicked.connect(lambda: self.start_parking(align_heading=False))
        self.align.clicked.connect(lambda: self.start_parking(align_heading=True))
        self.stop.clicked.connect(self.stop_motion)
        self.view.clicked.connect(self.go_to_view)
        self.claw.clicked.connect(lambda: self.command(SETUP_CLAW))
        self.above.clicked.connect(lambda: self.start_setup(SETUP_ABOVE))
        self.to_place_depth.clicked.connect(self.go_to_place_depth)
        self.try_down.clicked.connect(lambda: self.start_setup(SETUP_TRY))
        self.place.clicked.connect(lambda: self.move_piece(SETUP_PLACE))
        self.pick.clicked.connect(lambda: self.move_piece(SETUP_PICK))
        self.select_slot.clicked.connect(lambda: self.move_piece(SETUP_TRAY_SELECT))
        self.tray_pick.clicked.connect(lambda: self.move_piece(SETUP_TRAY_PICK))
        self.tray_store.clicked.connect(lambda: self.move_piece(SETUP_TRAY_STORE))
        self.batch_place.clicked.connect(lambda: self.start_batch(retrieve=False))
        self.batch_pick.clicked.connect(lambda: self.start_batch(retrieve=True))
        self.save_tray.clicked.connect(self.save_tray_config)
        self.capture_point.clicked.connect(self.capture_xyz)
        self.store_point.clicked.connect(self.save_point)
        self.jog_minus.clicked.connect(lambda: self.jog(-1))
        self.jog_plus.clicked.connect(lambda: self.jog(1))
        self.view_light.valueChanged.connect(self.apply_view_light)
        self.capture_uv.clicked.connect(self.capture_target_pixel)
        self.store_parking.clicked.connect(self.save_parking)
        for field in self.view_fields:
            field.valueChanged.connect(self.view_edited)
        for field in self.parking_uv:
            field.valueChanged.connect(self.target_edited)
        self.select()

    def select(self):
        if self.parking_phase is not None or self.motion or self.batch_name:
            self.stop_motion()
        if self.waiting is not None:
            self.session.cancel_ring_measurement()
            self.waiting = None
            self.message.clear()
        parking = self.mode.currentData() == RING_PARKING
        number = self.target.currentData()
        self.parking_panel.setVisible(parking)
        self.point_panel.setVisible(not parking)
        values = self.points.get(f"place{number}", (-90, 32, 0, 0))
        center_target = number == 2
        if center_target:
            yaw, out = (field.value() for field in self.view_fields[:2])
            values = (yaw, out, *values[2:])
            self.jog_axis.setCurrentIndex(2)
        for index, (field, value) in enumerate(zip(self.point_fields, values)):
            field.setReadOnly(center_target and index < 2)
            field.setValue(value)
        self.jog_axis.setEnabled(not center_target)
        self.capture_point.setText("读取当前 Z" if center_target else "读取当前 XYZ")
        self.refresh(self.result)
        self.changed.emit()

    def start_parking(self, *, align_heading):
        button = self.align if align_heading else self.position
        if not button.isEnabled():
            return
        self.aligned = False
        self.positioned = False
        self.parking_phase = "heading" if align_heading else "position"
        self.parking.reset_attempts()
        self.after = monotonic()
        self.parking_frame = None
        self.parking_samples = 0
        self.message.setText("对齐车身 · 等待新帧" if align_heading else "前往 2 号目标位置 · 等待新帧")
        self.refresh(self.result)

    def apply_view_light(self, *_):
        if self.light is not None:
            self.light.apply(self.view_light.value())

    def view_edited(self, *_):
        self.at_parking_view = self.positioned = self.aligned = False
        self.base_ready = False
        self.parking = ParkingControl()
        self.message.setText("观察姿态已调整 · 点「到对车观察位」执行")

    def target_edited(self, *_):
        self.positioned = self.aligned = False
        self.changed.emit()

    def capture_target_pixel(self):
        centers, _, _ = self.sample()
        if self.capture_uv.isEnabled() and 2 in centers:
            for field, value in zip(self.parking_uv, centers[2]):
                field.setValue(value)
            self.message.setText("已读取 2 号靶心为目标坐标")

    def save_parking(self):
        if self.save_config(self.points):
            self.message.setText("已保存对车观察姿态、目标坐标和亮度")

    def go_to_view(self):
        self.at_parking_view = self.positioned = self.aligned = False
        self.parking = ParkingControl()
        self.apply_view_light()
        self.command(SETUP_PARK_VIEW, *(round(field.value() * 100) for field in self.view_fields))

    def stop_motion(self):
        if self.parking_phase is not None or (self.motion and self.motion[2] == SETUP_NUDGE):
            self.positioned = self.aligned = False
        self.parking_phase = None
        self.pending_place_depth = None
        self.motion = None
        label, self.motion_label = self.motion_label, None
        self.batch_steps.clear()
        self.batch_name = None
        self.base_ready = False
        if self.session is not None:
            self.session.setup_command(SETUP_STOP)
        self.message.setText(f"已请求停止 · 核对{label}时的实际料位" if label
                             else "已请求停止底盘和机械臂测试")

    def move_base_by_key(self, direction):
        if not self.active or self.mode.currentData() != RING_PARKING:
            return
        if self.motion is not None or self.parking_phase is not None:
            return
        if not self.base_ready or not self.at_parking_view:
            self.message.setText("底盘未就绪 · 请到对车观察位并检查两板状态")
            return
        self.positioned = self.aligned = False
        self.parking.reset_attempts()
        self.command(SETUP_NUDGE, direction, 4)

    def command(self, action, yaw=0, out=0, down=0, *, slot=None, label=None):
        if self.session is None or self.motion is not None:
            return
        sent_at = monotonic()
        args = {} if slot is None else {"slot": slot}
        request = self.session.setup_command(action, yaw, out, down, **args)
        if action != SETUP_NUDGE:
            self.at_parking_view = False
        self.motion = request, sent_at, action
        self.motion_label = label
        self.message.setText(f"{label} · 等待 32 完成" if label else "等待 STM32 执行")
        self.update_controls(self.mode.currentData() == RING_PARKING, None, 0, None, None)

    @staticmethod
    def transfer_command(action, slot, target, point, tray):
        if action == SETUP_TRAY_SELECT:
            pose = (0, 0, 0)
        elif action in (SETUP_TRAY_PICK, SETUP_TRAY_STORE):
            yaw, out, pick, store = tray
            depth = pick if action == SETUP_TRAY_PICK else store
            if depth <= 0:
                raise ValueError("先填写仓口的出仓／回仓 Z")
            pose = yaw, out, depth
        else:
            yaw, out, place, pick = point
            depth = place if action == SETUP_PLACE else pick
            if depth <= TABLE_ABOVE_Z_MM:
                raise ValueError(f"{target} 号靶的目标 Z 须大于固件上方位 {TABLE_ABOVE_Z_MM:g} mm")
            pose = yaw, out, depth
        label = TRANSFER_LABELS[action].format(slot=slot, target=target)
        return tuple(round(value * 100) for value in pose), label

    def move_piece(self, action):
        slot = self.slot.currentData()
        target = self.target.currentData()
        point = [field.value() for field in self.point_fields]
        tray = [field.value() for field in self.tray_fields]
        try:
            pose, label = self.transfer_command(action, slot, target, point, tray)
        except ValueError as exc:
            self.message.setText(str(exc))
            return
        self.command(action, *pose, slot=slot if action in TRAY_ACTIONS else None, label=label)

    def start_batch(self, *, retrieve):
        targets = [choice.currentData() for choice in self.batch_targets]
        if sorted(targets) != [1, 2, 3]:
            self.message.setText("三个仓分别选 1、2、3 号靶，每个靶选一次")
            return
        tray = [field.value() for field in self.tray_fields]
        if any(f"place{target}" not in self.points for target in targets):
            self.message.setText("先保存 1、2、3 号靶的固定点位")
            return
        steps = deque()
        actions = (SETUP_PICK, SETUP_TRAY_STORE) if retrieve else (SETUP_TRAY_PICK, SETUP_PLACE)
        for slot, target in enumerate(targets, start=1):
            yaw, out, place, pick = self.points[f"place{target}"]
            if target == 2:
                yaw, out = (field.value() for field in self.view_fields[:2])
            point = yaw, out, place, pick
            try:
                for action in actions:
                    pose, label = self.transfer_command(action, slot, target, point, tray)
                    steps.append((action, pose, slot, f"第 {slot}/3 件 · {label}"))
            except ValueError as exc:
                self.message.setText(str(exc))
                return
        self.batch_name = "抓回入仓" if retrieve else "放置"
        self.batch_steps = steps
        self.advance_batch()

    def advance_batch(self):
        if not self.batch_steps:
            self.message.setText(f"全流程{self.batch_name}完成 · 3/3 件")
            self.batch_name = None
            return
        action, pose, slot, label = self.batch_steps.popleft()
        self.command(action, *pose, slot=slot if action in TRAY_ACTIONS else None, label=label)

    def start_setup(self, action):
        yaw, out, place, pick = (field.value() for field in self.point_fields)
        use_pick = action == SETUP_PICK or (action == SETUP_TRY and self.try_kind.currentIndex() == 1)
        down = 0 if action == SETUP_ABOVE else pick if use_pick else place
        self.command(action, round(yaw * 100), round(out * 100), round(down * 100))

    def go_to_place_depth(self):
        yaw, out, depth, _ = (field.value() for field in self.point_fields)
        self.pending_place_depth = tuple(round(value * 100) for value in (yaw, out, depth))
        self.start_setup(SETUP_ABOVE)

    def capture_xyz(self):
        pose = self.arm_pose(self.link_status()[1])
        if pose:
            if self.target.currentData() != 2:
                for field, value in zip(self.point_fields, pose[:2]):
                    field.setValue(value)
            self.point_fields[2 + self.try_kind.currentIndex()].setValue(pose[2])

    def jog(self, sign):
        pose = self.arm_pose(self.link_status()[1])
        if pose is None:
            return
        values = list(pose)
        axis = self.jog_axis.currentIndex()
        if self.target.currentData() == 2 and axis < 2:
            return
        values[axis] += sign
        values[0] = angle_delta(values[0], 0)
        values[1] = max(0, min(200, values[1]))
        values[2] = max(0, min(171.87, values[2]))
        self.command(SETUP_JOG, *(round(value * 100) for value in values))

    def save_point(self):
        key = f"place{self.target.currentData()}"
        points = dict(self.points, **{key: [field.value() for field in self.point_fields]})
        if self.save_config(points):
            self.points = points
            self.message.setText("点位已保存")

    def save_tray_config(self):
        if self.save_config(self.points):
            self.message.setText("已保存仓口参数和批次靶号")

    def sample(self):
        now = monotonic()
        result = self.result or {}
        stamp = result.get("read_time_monotonic_s")
        if (result.get("coordinate_space") != "undistorted_image_px" or stamp is None
                or not 0 <= now - stamp <= self.max_age):
            return {}, None, None
        centers = result.get("ring_centers", {})
        angle = station_angle(centers)
        point = centers.get(2)
        if point is None or self.mode.currentData() != RING_PARKING:
            return centers, angle, None
        u, v = point
        u0, v0 = (field.value() for field in self.parking_uv)
        delta = None if angle is None else (angle + 90) % 180 - 90
        return centers, angle, (u - u0, v - v0, delta)

    def refresh(self, result):
        self.result = result
        parking = self.mode.currentData() == RING_PARKING
        centers, angle, error = self.sample()
        lines = ["  ·  ".join(
            f"{target} 号 ({centers[target][0]:.1f}, {centers[target][1]:.1f})" if target in centers
            else f"{target} 号待识别" for target in (1, 2, 3))]
        if parking:
            u, v = (field.value() for field in self.parking_uv)
            lines.append(f"2 号目标 ({u:.1f}, {v:.1f}) px · 三靶水平")
        elif self.target.currentData() == 2:
            lines.append("2 号云台角和伸出量在「车身对齐测量」设置")
        if error is not None:
            du, dv, _ = error
            lines.append(f"Δu {du:+.1f}  Δv {dv:+.1f} px")
        if angle is not None:
            lines.append(f"三靶拟合角 {(angle + 90) % 180 - 90:+.2f}°")
        elif parking:
            lines.append("等待三个稳定靶心拟合直线")
        if result and result.get("coordinate_space") == "raw_image_px" and result.get("frame_id") is not None:
            lines = ["切回畸变矫正画面后开始测量"]
        self.readout.setText("\n".join(lines))
        self.view.setVisible(parking)
        self.position.setVisible(parking)
        self.align.setVisible(parking)
        self.key_hint.setVisible(parking)
        self.send.setVisible(parking)
        self.record.setVisible(parking)
        online, arm = self.link_status()
        current_pose = self.arm_pose(arm)
        self.pose_text.setText("实测 · 云台 {:.2f}°  伸出 {:.2f} mm  下降 {:.2f} mm".format(*current_pose)
                               if current_pose else "等待机械臂位置反馈")
        self.send.setToolTip("发送当前像素偏差，等待 32 回执" if online else
                             "需要连接支持放置测量接口的机械臂 STM32")
        if self.waiting is not None:
            request, deadline = self.waiting
            ack = self.session.ring_measurement_ack()
            if ack is not None and ack[0] == request:
                text = {0: "STM32 已接收测量", 1: "STM32 拒绝：字段无效",
                        2: "STM32 拒绝：测量过期", 3: "STM32 拒绝：当前正在执行动作"}
                self.message.setText(text.get(ack[1], f"STM32 返回 {ack[1]}"))
                self.waiting = None
            elif monotonic() >= deadline or arm is None:
                self.session.cancel_ring_measurement()
                self.message.setText("未收到 STM32 测量回执")
                self.waiting = None
        self.refresh_motion(parking, error, arm)
        idle = self.motion is None and self.parking_phase is None and self.batch_name is None
        self.record.setEnabled(idle and error is not None)
        self.send.setEnabled(idle and error is not None and online and self.waiting is None)

    def refresh_motion(self, parking, error, arm):
        now = monotonic()
        snapshot = self.session.setup_snapshot() if self.session else None
        setup = snapshot[1] if snapshot is not None and now - snapshot[0] < 0.8 else None
        flags = setup[2] if setup else 0
        if setup is None:
            self.at_parking_view = self.positioned = self.aligned = False
        if self.motion:
            request, sent_at, action = self.motion
            if setup and snapshot[0] >= sent_at and setup[0] == request and setup[1] != SETUP_BUSY:
                self.motion = None
                label, self.motion_label = self.motion_label, None
                if setup[1] == SETUP_DONE:
                    self.after = snapshot[0]
                    self.parking_frame = None
                    self.parking_samples = 0
                    if self.batch_name:
                        self.advance_batch()
                    elif label:
                        self.message.setText(f"{label} · 32 动作完成")
                    elif action == SETUP_PARK_VIEW:
                        self.at_parking_view = True
                        self.message.setText("对车观察位就绪 · 识别 2 号后可到目标位置")
                    elif action == SETUP_ABOVE and self.pending_place_depth is not None:
                        pose = self.pending_place_depth
                        self.pending_place_depth = None
                        self.command(SETUP_JOG, *pose)
                        self.message.setText("到放置高度 · 夹爪保持原状态")
                    elif action == SETUP_NUDGE:
                        self.message.setText("底盘停稳 · 等待新画面")
                    elif action == SETUP_ABOVE and self.aligned:
                        self.message.setText(f"车身已对齐 · 已到 {self.target.currentData()} 号靶上方")
                    else:
                        self.message.setText("STM32 动作完成")
                else:
                    self.parking_phase = None
                    self.pending_place_depth = None
                    self.batch_steps.clear()
                    self.batch_name = None
                    rejection = ("32 拒绝观察位 · 检查夹爪、坐标和固件是否更新" if action == SETUP_PARK_VIEW
                                 else "32 拒绝 · 检查姿态、深度和夹爪")
                    reason = {
                        SETUP_REJECTED: rejection, SETUP_FAULT: "32 反馈运动故障", SETUP_STOPPED: "32 已停止",
                    }.get(setup[1], "32 动作异常")
                    self.message.setText(f"{label} · {reason}，请核对实际料位" if label else reason)
            elif now - sent_at >= (2 if action == SETUP_NUDGE else 18) or setup is None:
                label = self.motion_label
                self.stop_motion()
                self.message.setText(f"{label} · 未收到完成回执，请核对实际料位" if label else "动作回执超时")
        if self.parking_phase is not None and self.motion is None:
            self.continue_parking(now, setup, flags, error)
        self.update_controls(parking, error, flags, setup, arm)

    def continue_parking(self, now, setup, flags, error):
        if setup is None or now - self.after > 3:
            self.stop_motion()
            self.message.setText("等不到新靶心或底盘就绪，已停止对车")
            return
        if self.light is not None and self.light.request is not None:
            self.after = now
            self.parking_samples = 0
            return
        stamp = (self.result or {}).get("read_time_monotonic_s")
        if stamp is None or error is None:
            self.parking_samples = 0
            return
        if (not flags & SETUP_BASE_READY or stamp <= self.after
                or (self.parking_frame is not None and stamp <= self.parking_frame)):
            return
        self.parking_frame = stamp
        self.parking_samples += 1
        if self.parking_samples < 3:
            return
        align_heading = self.parking_phase == "heading"
        try:
            direction, ticks = self.parking.next_move(error, align_heading=align_heading)
        except ValueError as exc:
            self.stop_motion()
            self.message.setText(f"对车停止 · {exc}")
            return
        if direction is None:
            self.parking_phase = None
            self.positioned = True
            self.aligned = align_heading
            self.message.setText("2 号位置和车身角度已对齐" if align_heading else
                                 "已到 2 号目标位置 · 请点「对齐车身」")
        elif direction == "angle":
            self.message.setText("等待三个稳定靶心，确认车身角度")
        else:
            self.command(SETUP_NUDGE, direction, ticks)

    def update_controls(self, parking, error, flags, setup, arm):
        idle = self.motion is None and self.parking_phase is None and self.batch_name is None
        ready = self.active and idle and bool(flags & SETUP_ARM_READY)
        self.base_ready = ready and parking and self.at_parking_view and bool(flags & SETUP_BASE_READY)
        self.mode.setEnabled(idle)
        self.target.setEnabled(idle and not parking)
        self.view.setEnabled(ready and parking)
        self.parking_panel.setEnabled(idle)
        self.point_panel.setEnabled(idle)
        self.claw.setEnabled(ready)
        fresh_sample = error is not None and self.result["read_time_monotonic_s"] > self.after
        self.capture_uv.setEnabled(idle and parking and self.at_parking_view and fresh_sample)
        self.store_parking.setEnabled(idle and parking)
        self.position.setEnabled(self.base_ready and fresh_sample)
        self.align.setEnabled(self.base_ready and self.positioned and fresh_sample)
        self.position.setToolTip("按 2 号靶心的像素偏差平移底盘" if self.base_ready else
                                 "需两块 32 就绪，机械臂空爪到对车观察位")
        self.stop.setEnabled(self.session is not None and (not idle or bool(setup and setup[1] == SETUP_BUSY)))
        self.above.setEnabled(ready)
        pose = self.arm_pose(arm)
        self.capture_point.setEnabled(ready and pose is not None)
        fine_adjust = ready and pose is not None
        self.jog_minus.setEnabled(fine_adjust)
        self.jog_plus.setEnabled(fine_adjust)
        self.to_place_depth.setEnabled(ready and self.aligned and self.point_fields[2].value() > 0)
        claw_open = arm is not None and bool(arm.flags & BENCH_CLAW_OPEN)
        claw_closed = arm is not None and not claw_open
        board_ready = ready and not parking
        aligned_ready = board_ready and self.aligned
        self.try_down.setEnabled(ready and self.point_fields[2 + self.try_kind.currentIndex()].value() > 0)
        self.place.setEnabled(aligned_ready and claw_closed)
        self.pick.setEnabled(aligned_ready and claw_open)
        self.select_slot.setEnabled(board_ready and claw_open)
        self.tray_pick.setEnabled(board_ready and claw_open)
        self.tray_store.setEnabled(board_ready and claw_closed)
        self.batch_place.setEnabled(aligned_ready and claw_open)
        self.batch_pick.setEnabled(aligned_ready and claw_open)
        if not parking:
            hint = "" if self.aligned else "先在「车身对齐测量」完成对车"
            self.place.setToolTip(hint)
            self.pick.setToolTip(hint)

    def link_status(self):
        snapshot, _ = self.session.status_snapshot() if self.session is not None else (None, None)
        arm = snapshot[1] if snapshot and monotonic() - snapshot[0] < 0.8 else None
        return arm is not None and bool(arm.flags & ARM_HAS_RING_MEASURE), arm

    @staticmethod
    def arm_pose(arm):
        if arm is not None and arm.flags & 1:
            return arm.yaw_cdeg / 100, arm.out_cmm / 100, arm.down_cmm / 100
        return None

    def clear_measurement(self):
        self.at_parking_view = self.positioned = self.aligned = False
        snapshot = self.session.setup_snapshot() if self.session is not None else None
        if self.motion or self.parking_phase is not None or self.batch_name or (snapshot and snapshot[1][1] == SETUP_BUSY):
            self.stop_motion()
        if self.session is not None:
            self.session.cancel_ring_measurement()
        if self.waiting is not None:
            self.message.setText("测量发送已结束")
        self.waiting = None
        self.refresh(None)

    def save_config(self, points):
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            pending = self.path.with_suffix(".tmp")
            pending.write_text(json.dumps({
                "camera": self.camera, "size": [self.width, self.height],
                "points": points,
                "view_light": self.view_light.value(),
                "parking_pose": [field.value() for field in self.view_fields],
                "parking_uv": [field.value() for field in self.parking_uv],
                "tray_pose": [field.value() for field in self.tray_fields],
                "batch_targets": [choice.currentData() for choice in self.batch_targets],
            }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            pending.replace(self.path)
        except OSError as exc:
            self.message.setText(f"保存失败 · {exc}")
            return False
        return True

    def record_sample(self):
        centers, _, error = self.sample()
        if error is None:
            return
        path = self.path.with_suffix(".csv")
        pose = self.arm_pose(self.link_status()[1]) or ("", "", "")
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("a", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                if stream.tell() == 0:
                    writer.writerow(("time", "mode", "target", "frame", "u_px", "v_px", "du_px", "dv_px",
                                     "image_angle_error_deg", "yaw_deg", "out_mm", "observe_down_mm", "place_down_mm"))
                writer.writerow((datetime.now().isoformat(timespec="seconds"), RING_PARKING, 2,
                                 self.result["frame_id"], *centers[2], *error, *pose, ""))
        except OSError as exc:
            self.message.setText(f"记录失败 · {exc}")
        else:
            self.message.setText(f"已记录到 {path.name}")

    def send_sample(self):
        _, _, error = self.sample()
        if error is None or self.waiting is not None or not self.link_status()[0]:
            return
        request = self.session.send_ring_measurement(
            self.result["read_time_monotonic_s"], self.result["frame_id"], RING_PARKING, 2, *error,
        )
        self.waiting = request, monotonic() + 1
        self.message.setText("等待 STM32 确认测量")
        self.refresh(self.result)

    def draw(self, image):
        if (self.result or {}).get("coordinate_space") != "undistorted_image_px":
            return image
        centers, angle, _ = self.sample()
        frame = image.copy()
        if self.mode.currentData() == RING_PARKING:
            u0, v0 = (round(field.value()) for field in self.parking_uv)
            cv2.drawMarker(frame, (u0, v0), (255, 200, 60), cv2.MARKER_CROSS, 24, 2)
            cv2.line(frame, (0, v0), (self.width - 1, v0), (255, 200, 60), 1)
        if (center := centers.get(2)) is not None:
            cv2.circle(frame, tuple(map(round, center)), 9, (0, 215, 255), 2, cv2.LINE_AA)
        if angle is not None:
            u, v = (sum(centers[number][axis] for number in (1, 2, 3)) / 3 for axis in (0, 1))
            dx, dy = cos(radians(angle)), sin(radians(angle))
            endpoints = []
            for number in (1, 3):
                x, y = centers[number]
                distance = (x - u) * dx + (y - v) * dy
                endpoints.append((round(u + distance * dx), round(v + distance * dy)))
            cv2.line(frame, *endpoints, (80, 240, 80), 2, cv2.LINE_AA)
        return frame
