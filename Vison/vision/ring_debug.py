"""放置调试的车身对齐、固定点位放置和抓回。"""

from collections import deque
import json
from math import cos, hypot, radians, sin
from pathlib import Path
from time import monotonic

import cv2
from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QComboBox, QDoubleSpinBox, QFormLayout, QGroupBox, QHBoxLayout, QLabel, QPushButton, QSpinBox, QVBoxLayout, QWidget,
)

from Vison.vision.parking_control import ParkingPID
from Vison.vision.ring_alignment import station_angle
from Vison.vision.fixed_pick_debug import DEFAULT_STORE_POSE, MOTION_ERRORS, SETUP_FAILURE_REASONS
from Vison.vision.uart_protocol import (
    BASE_DRIVE_MAX_AGE_S, BENCH_CLAW_OPEN, SETUP_ARM_READY,
    SETUP_BASE_READY, SETUP_BUSY, SETUP_CLAW, SETUP_DONE, SETUP_FAULT, SETUP_FIXED, SETUP_FIXED_STORE_PREVIEW, SETUP_NUDGE,
    SETUP_PARK_VIEW, SETUP_PICK, SETUP_PLACE, SETUP_REJECTED, SETUP_STOP, SETUP_STOPPED,
    SETUP_TRAY_PICK, SETUP_TRAY_SELECT, SETUP_TRAY_STORE,
)

DIRECTORY = Path(__file__).resolve().parents[2] / "runs"
DEFAULT_PARKING_POSE = (90.0, 32.0, 20.0)
TABLE_ABOVE_Z_MM = 20.0  # ARM_PICK_PLACE_OBSERVE_DOWN_MM
DEFAULT_PLACE_Z_MM = 50.0  # ARM_PICK_PLACE_PLACE_DOWN_MM
BASE_DIRECTIONS = ("前进 W", "后退 S", "左移 A", "右移 D", "左转 Q", "右转 E")
SIDE_VIEW_DIRECTIONS = (2, 3, 5)  # 正 U 向 3 号，正 V 远离靶。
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
    preview_required = Signal()

    def __init__(self, config, session, *, light=None, tray_pose=DEFAULT_STORE_POSE,
                 tray_pose_provider=None):
        super().__init__()
        self.session = session
        self.light = light
        self.width, self.height = (config["capture"][key] for key in ("width", "height"))
        self.max_age = config["capture"]["max_frame_age_s"]
        self.camera = config["cameras"]["work"]
        self.path = DIRECTORY / "ring_debug.json"
        self.result = None
        self.parking = ParkingPID()
        self.parking_phase = None
        self.at_parking_view = False
        self.positioned = False
        self.base_ready = False
        self.motion = None
        self.motion_label = None
        self.batch_steps = deque()
        self.batch_name = None
        self.after = 0.0
        self.parking_frame = None
        self.parking_samples = 0
        self.parking_supported = False
        self.drive_request = None
        self.drive_finished_at = None
        self.drive_key = None
        self.drive_sent_at = None
        self.drive_started = False
        self.active = False
        self.points = {}
        self.tray_pose_provider = tray_pose_provider
        self.link_text = QLabel()
        self.link_text.setWordWrap(True)
        self.target = QComboBox()
        for number in (1, 2, 3):
            self.target.addItem("2 号靶（对齐中心）" if number == 2 else f"{number} 号靶", number)
        self.target.setCurrentIndex(1)
        self.readout = QLabel()
        self.readout.setWordWrap(True)
        self.message = QLabel()
        self.message.setWordWrap(True)
        self.full_cycle = QPushButton("整车全流程")
        self.full_cycle.setToolTip("到观察位 → 到 2 号靶 → 对齐车身 → 放完 3 件 → 抓回 3 件并入仓")
        self.position = QPushButton("到 2 号目标位置")
        self.test_x = QPushButton("只测 X")
        self.test_y = QPushButton("只测 Y")
        self.align = QPushButton("对齐车身")
        self.align.setToolTip("按三靶拟合线连续修航向，并同步修正 2 号靶心位置")
        self.stop = QPushButton("停止")
        self.view = QPushButton("到对车观察位")
        self.view.setToolTip("空爪到位后可对车，夹着物料也可回观察位")
        self.claw = QPushButton("开合夹爪")
        self.tray_pick = QPushButton("取仓")
        self.tray_pick.setToolTip("托盘转到选中仓，取料后保持夹紧")
        self.place = QPushButton("放置")
        self.place.setToolTip("按当前靶点的云台角、伸出量和放置 Z 放下夹爪里的物块")
        self.pick = QPushButton("从选中靶抓回")
        self.pick.setToolTip("默认沿用当前靶的放置点，夹紧物块后抬升")
        self.tray_store = QPushButton("存回选中仓")
        self.tray_store.setToolTip("托盘转到选中仓，机械臂将夹爪里的物块放回仓内")
        self.batch_place = QPushButton("连续放 3 件")
        self.batch_place.setToolTip("按 1、2、3 仓顺序取料，各自放到映射的靶")
        self.single_pick = QPushButton("抓回入仓 1 件")
        self.single_pick.setToolTip("从选中的靶抓起，再存回选中的仓")
        self.batch_pick = QPushButton("连续抓回 3 件")
        self.batch_pick.setToolTip("按 1、2、3 仓顺序从映射的靶抓回并入仓")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 4, 0, 0)
        layout.setSpacing(4)
        actions_box = QGroupBox("流程测试")
        actions = QFormLayout(actions_box)
        for buttons in ((self.full_cycle, self.stop), (self.view, self.position, self.align),
                        (self.test_x, self.test_y),
                        (self.tray_pick, self.place, self.batch_place),
                        (self.single_pick, self.batch_pick)):
            row = QHBoxLayout()
            for button in buttons:
                row.addWidget(button)
            actions.addRow(row)
        self.slot = QComboBox()
        for slot in range(1, 4):
            self.slot.addItem(f"{slot} 号仓", slot)
        row = QHBoxLayout()
        row.addWidget(self.slot)
        actions.addRow("当前仓", row)
        self.batch_targets = []
        row = QHBoxLayout()
        for target in (1, 2, 3):
            choice = QComboBox()
            for number in (1, 2, 3):
                choice.addItem(str(number), number)
            choice.setCurrentIndex(target - 1)
            self.batch_targets.append(choice)
            row.addWidget(choice)
        actions.addRow("1／2／3 仓 → 靶", row)
        layout.addWidget(actions_box)
        layout.addWidget(self.link_text)
        layout.addWidget(self.message)
        self.observation_panel = QGroupBox("观察位")
        observation = QFormLayout(self.observation_panel)
        self.view_fields = []
        axes = (("云台 °", -180, 180), ("伸出 mm", 0, 200), ("下降 mm", 0, 171.87))
        for (label, minimum, maximum), value in zip(axes, DEFAULT_PARKING_POSE):
            field = QDoubleSpinBox()
            field.setRange(minimum, maximum)
            field.setValue(value)
            field.setKeyboardTracking(False)
            observation.addRow(label, field)
            self.view_fields.append(field)
        self.view_light = QSpinBox()
        self.view_light.setRange(0, 100)
        self.view_light.setValue(50)
        self.view_light.setSuffix("%")
        self.view_light.setKeyboardTracking(False)
        observation.addRow("亮度", self.view_light)
        self.store_view = QPushButton("保存观察位")
        observation.addRow(self.store_view)
        layout.addWidget(self.observation_panel)

        self.parking_panel = QGroupBox("2 号靶定位与车身对齐")
        settings = QFormLayout(self.parking_panel)
        settings.addRow(QLabel("W 向 1 号 · S 向 3 号 · D 靠近靶 · A 远离靶"))
        self.parking_uv = []
        for label, limit in (("2 号目标 U", self.width), ("2 号目标 V", self.height)):
            field = QDoubleSpinBox()
            field.setRange(0, limit - 1)
            field.setValue(limit / 2)
            field.setSuffix(" px")
            field.setKeyboardTracking(False)
            settings.addRow(label, field)
            self.parking_uv.append(field)
        self.parking_tolerance = []
        for label, value, unit, minimum, maximum in (
            ("2 号位置容差", 3.0, " px", 0.1, 99.0),
            ("车身角度容差", 1.0, "°", 0.0, 45.0),
        ):
            field = QDoubleSpinBox()
            field.setRange(minimum, maximum)
            field.setValue(value)
            field.setSuffix(unit)
            field.setKeyboardTracking(False)
            settings.addRow(label, field)
            self.parking_tolerance.append(field)
        self.parking_gains = []
        for label, kp in (("X（ΔU）PID", 0.12), ("Y（ΔV）PID", 0.12), ("转角 PID", 1.0)):
            row = QHBoxLayout()
            for name, default in zip(("P", "I", "D"), (kp, 0.0, 0.0)):
                field = QDoubleSpinBox()
                field.setRange(0, 20)
                field.setDecimals(3)
                field.setSingleStep(0.01)
                field.setKeyboardTracking(False)
                field.setValue(default)
                row.addWidget(QLabel(name))
                row.addWidget(field)
                self.parking_gains.append(field)
            settings.addRow(label, row)
        self.parking_directions = []
        for (label, choices), initial in zip((
            ("X（ΔU）为正", (3, 4, 1, 2)),
            ("Y（ΔV）为正", (1, 2, 3, 4)),
            ("拟合角为正", (5, 6)),
        ), SIDE_VIEW_DIRECTIONS):
            field = QComboBox()
            for direction in choices:
                field.addItem(BASE_DIRECTIONS[direction - 1], direction)
            field.setCurrentIndex(field.findData(initial))
            settings.addRow(label, field)
            self.parking_directions.append(field)
        self.capture_uv = QPushButton("读取 2 号靶心")
        self.store_parking = QPushButton("保存对车参数")
        self.store_directions = QPushButton("保存 PID 方向")
        self.store_directions.setToolTip("保存当前手选方向或试走修正后的方向，并保留 PID 参数")
        row = QHBoxLayout()
        row.addWidget(self.capture_uv)
        row.addWidget(self.store_parking)
        row.addWidget(self.store_directions)
        settings.addRow(row)
        settings.addRow(self.readout)
        layout.addWidget(self.parking_panel)

        self.point_panel = QGroupBox("1～3 号靶取放点位")
        points = QVBoxLayout(self.point_panel)
        points.setContentsMargins(0, 0, 0, 0)
        points.setSpacing(4)
        self.point_fields = []
        form = QFormLayout()
        self.point_overview = QLabel()
        self.point_overview.setWordWrap(True)
        points.addWidget(self.point_overview)
        points.addWidget(QLabel("当前靶号"))
        points.addWidget(self.target)
        for label, minimum, maximum in (("云台 °", -180, 180), ("伸出 mm", 0, 200),
                                        ("放置下降 mm", 0, 171.87), ("抓回下降 mm（可选）", 0, 171.87)):
            field = QDoubleSpinBox()
            field.setRange(minimum, maximum)
            field.setKeyboardTracking(False)
            form.addRow(label, field)
            self.point_fields.append(field)
        self.point_fields[3].setSpecialValueText("同放置 Z")
        self.point_fields[3].setToolTip("填 0 沿用放置 Z。实测需要不同深度时可单独填写抓回 Z。")
        points.addLayout(form)
        self.store_point = QPushButton("保存点位")
        self.to_place_depth = QPushButton("到放置高度")
        self.to_pick_depth = QPushButton("到抓回高度")
        for button in (self.to_place_depth, self.to_pick_depth):
            button.setToolTip("走到所选靶的设定点位，保持夹爪状态。Z 为 0 时到最高位。")
        for buttons in ((self.to_place_depth, self.to_pick_depth), (self.store_point, self.claw),
                        (self.pick, self.tray_store)):
            row = QHBoxLayout()
            for button in buttons:
                row.addWidget(button)
            points.addLayout(row)
        layout.addWidget(self.point_panel)

        self.tray_panel = QGroupBox("仓口调试")
        tray = QFormLayout(self.tray_panel)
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
        self.sync_tray = QPushButton("读取固定抓取存储位")
        self.sync_tray.setToolTip("把固定抓取页的“存”点复制到仓口参数，复制后仍可单独修改")
        self.save_tray = QPushButton("保存仓口参数")
        row = QHBoxLayout()
        row.addWidget(self.select_slot)
        row.addWidget(self.sync_tray)
        tray.addRow(row)
        tray.addRow(self.save_tray)
        layout.addWidget(self.tray_panel)
        try:
            if self.path.exists():
                saved = json.loads(self.path.read_text(encoding="utf-8"))
                same_camera = saved.get("camera") == self.camera and saved.get("size") == [self.width, self.height]
                self.view_light.setValue(saved.get("view_light", 50))
                for key, fields in (("parking_pose", self.view_fields), ("parking_uv", self.parking_uv),
                                    ("parking_tolerance", self.parking_tolerance),
                                    ("parking_gains", self.parking_gains),
                                    ("tray_pose", self.tray_fields)):
                    if key == "parking_uv" and not same_camera:
                        continue
                    values = saved.get(key, ())
                    if key == "parking_gains" and len(values) == 6:
                        values = values[:3] + values  # 原共用平移参数沿用到 X 和 Y。
                    if len(values) == len(fields) and all(
                        field.minimum() <= value <= field.maximum() for field, value in zip(fields, values)
                    ):
                        for field, value in zip(fields, values):
                            field.setValue(value)
                verified = saved.get("parking_directions_verified")
                directions = saved.get("parking_directions", ())
                if (isinstance(directions, list) and len(directions) == 3 and directions[:2] == [4, 1]
                        and (verified is None or isinstance(verified, list) and verified[:2] == [False, False])):
                    directions = [*SIDE_VIEW_DIRECTIONS[:2], directions[2]]
                for field, direction in zip(self.parking_directions, directions):
                    index = field.findData(direction)
                    if index >= 0:
                        field.setCurrentIndex(index)
                if same_camera and isinstance(verified, list) and len(verified) == 3 and all(
                    isinstance(value, bool) for value in verified
                ):
                    self.parking.set_verified_directions(verified)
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
                if not same_camera:
                    self.message.setText("相机或分辨率已变，请重新保存 2 号靶心基准")
        except (OSError, ValueError, AttributeError, KeyError, TypeError) as exc:
            self.message.setText(f"读取放置参数失败 · {exc}")

        self.target.currentIndexChanged.connect(self.select)
        self.full_cycle.clicked.connect(lambda: self.start_batch(retrieve=False, align_first=True))
        self.position.clicked.connect(lambda: self.start_parking("position"))
        self.test_x.clicked.connect(lambda: self.start_parking("x"))
        self.test_y.clicked.connect(lambda: self.start_parking("y"))
        self.align.clicked.connect(lambda: self.start_parking("heading"))
        self.stop.clicked.connect(self.stop_motion)
        self.view.clicked.connect(self.go_to_view)
        self.claw.clicked.connect(lambda: self.command(SETUP_CLAW))
        self.store_view.clicked.connect(self.save_parking)
        self.to_place_depth.clicked.connect(lambda: self.go_to_depth(False))
        self.to_pick_depth.clicked.connect(lambda: self.go_to_depth(True))
        self.place.clicked.connect(lambda: self.move_piece(SETUP_PLACE))
        self.pick.clicked.connect(lambda: self.move_piece(SETUP_PICK))
        self.select_slot.clicked.connect(lambda: self.move_piece(SETUP_TRAY_SELECT))
        self.tray_pick.clicked.connect(lambda: self.move_piece(SETUP_TRAY_PICK))
        self.tray_store.clicked.connect(lambda: self.move_piece(SETUP_TRAY_STORE))
        self.single_pick.clicked.connect(lambda: self.start_batch(retrieve=True, single=True))
        self.batch_place.clicked.connect(lambda: self.start_batch(retrieve=False))
        self.batch_pick.clicked.connect(lambda: self.start_batch(retrieve=True))
        self.save_tray.clicked.connect(self.save_tray_config)
        self.sync_tray.clicked.connect(self.sync_tray_pose)
        self.store_point.clicked.connect(self.save_point)
        self.view_light.valueChanged.connect(self.apply_view_light)
        self.capture_uv.clicked.connect(self.capture_target_pixel)
        self.store_parking.clicked.connect(self.save_parking)
        self.store_directions.clicked.connect(self.save_pid_directions)
        for field in self.view_fields:
            field.valueChanged.connect(self.view_edited)
        for field in (*self.parking_uv, *self.parking_tolerance):
            field.valueChanged.connect(self.target_edited)
        for field in self.parking_directions:
            field.currentIndexChanged.connect(self.parking_direction_edited)
        self.select()

    def sync_tray_pose(self):
        if self.tray_pose_provider is None:
            self.message.setText("没有可读取的固定抓取存储位")
            return
        pose = tuple(float(value) for value in self.tray_pose_provider())
        if len(pose) != 3:
            self.message.setText("固定抓取存储位数据无效")
            return
        for field, value in zip(self.tray_fields, (pose[0], pose[1], pose[2], pose[2])):
            field.setValue(value)
        self.message.setText("已读取固定抓取页“存”点，可继续单独修改仓口参数")

    def point_pose(self, number):
        saved = self.points.get(f"place{number}", (-90, 32, 0, 0))
        if number == 2:
            yaw, out = (field.value() for field in self.view_fields[:2])
            return yaw, out, saved[2] or DEFAULT_PLACE_Z_MM, saved[3]
        return saved

    def show_points(self):
        lines = []
        for number in (1, 2, 3):
            if number != 2 and f"place{number}" not in self.points:
                lines.append(f"{number} 号 · 未保存")
            else:
                yaw, out, place, _ = self.point_pose(number)
                label = "2 号对齐中心" if number == 2 else f"{number} 号"
                lines.append(f"{label} · {yaw:g}° / {out:g} mm / Z {place:g} mm")
        self.point_overview.setText("\n".join(lines))

    def select(self):
        if self.parking_phase is not None or self.motion or self.batch_name:
            self.stop_motion()
        number = self.target.currentData()
        self.point_panel.setTitle(f"1～3 号靶取放点位 · 当前 {number} 号")
        for field, value in zip(self.point_fields, self.point_pose(number)):
            field.setValue(value)
        self.point_fields[0].setReadOnly(number == 2)
        self.point_fields[1].setReadOnly(number == 2)
        self.show_points()
        self.refresh(self.result)

    def start_parking(self, phase):
        button = {"heading": self.align, "position": self.position, "x": self.test_x, "y": self.test_y}[phase]
        if not button.isEnabled():
            return
        self.begin_parking(phase)
        self.refresh(self.result)

    def begin_parking(self, phase):
        self.positioned = False
        self.parking_phase = phase
        self.parking.reset()
        self.after = monotonic()
        self.parking_frame = None
        self.parking_samples = 0
        label = {"heading": "对齐车身", "position": "前往 2 号目标位置",
                 "x": "只测 X（ΔU）", "y": "只测 Y（ΔV）"}[phase]
        self.message.setText(f"{label} · 等待新帧")

    def apply_view_light(self, *_):
        if self.light is not None:
            self.light.apply(self.view_light.value())

    def view_edited(self, *_):
        self.at_parking_view = self.positioned = False
        self.base_ready = False
        self.parking = ParkingPID()
        if self.target.currentData() == 2:
            for field, observation in zip(self.point_fields[:2], self.view_fields[:2]):
                field.setValue(observation.value())
        self.show_points()
        self.message.setText("观察姿态已调整 · 点「到对车观察位」执行")

    def target_edited(self, *_):
        self.positioned = False
        self.changed.emit()

    def parking_direction_edited(self, *_):
        self.parking = ParkingPID()

    def capture_target_pixel(self):
        centers, _, _ = self.sample()
        if self.capture_uv.isEnabled() and 2 in centers:
            for field, value in zip(self.parking_uv, centers[2]):
                field.setValue(value)
            self.message.setText("已读取 2 号靶心为目标坐标")

    def save_parking(self):
        if self.save_config(self.points):
            self.message.setText("已保存观察位、亮度和对车参数")

    def save_pid_directions(self):
        directions = self.parking.effective_directions(tuple(field.currentData() for field in self.parking_directions))
        if (directions[0] <= 2) == (directions[1] <= 2):
            self.message.setText("X 和 Y 请分别选前后方向和横移方向")
            return
        verified = [True, True, True]
        if self.save_config(self.points, directions=directions, verified=verified):
            for field, direction in zip(self.parking_directions, directions):
                field.setCurrentIndex(field.findData(direction))
            self.parking.set_verified_directions(verified)
            names = " / ".join(BASE_DIRECTIONS[direction - 1] for direction in directions)
            self.message.setText(f"已保存 X / Y / 转角方向 · {names}")

    def go_to_view(self):
        self.at_parking_view = self.positioned = False
        self.parking.reset()
        self.apply_view_light()
        pose = tuple(round(field.value() * 100) for field in self.view_fields)
        snapshot, _ = self.session.status_snapshot()
        if snapshot and not snapshot[1].flags & BENCH_CLAW_OPEN:
            self.command(SETUP_FIXED_STORE_PREVIEW, *pose, label="带料到对车观察位")
        else:
            self.command(SETUP_PARK_VIEW, *pose)

    def stop_motion(self, *, send_stop=True):
        if self.parking_phase is not None or (self.motion and self.motion[2] == SETUP_NUDGE):
            self.positioned = False
        self.parking_phase = None
        self.motion = None
        label, self.motion_label = self.motion_label, None
        self.batch_steps.clear()
        self.batch_name = None
        self.base_ready = False
        self.drive_request = self.drive_finished_at = self.drive_key = self.drive_sent_at = None
        self.drive_started = False
        if self.session is not None:
            self.session.clear_base_drive()
        if send_stop and self.session is not None:
            self.session.setup_command(SETUP_STOP)
        self.message.setText(f"已请求停止 · 核对{label}时的实际料位" if label
                             else "已请求停止底盘和机械臂测试")

    def move_base_by_key(self, direction):
        if not self.active:
            return
        label = BASE_DIRECTIONS[direction - 1]
        if self.parking_phase is not None or self.batch_name is not None:
            self.message.setText(f"{label} · 正在自动执行，按 Esc 停止后可手动")
            return
        if self.motion is not None:
            return
        snapshot = self.session.setup_snapshot() if self.session is not None else None
        if snapshot is None or monotonic() - snapshot[0] >= 0.8:
            self.message.setText(f"{label} · 未收到机械臂串口状态")
            return
        _, status, flags = snapshot[1]
        if status == SETUP_BUSY or not flags & SETUP_ARM_READY:
            self.message.setText(f"{label} · 机械臂尚未就绪")
            return
        if not flags & SETUP_BASE_READY:
            detail = "请空爪到对车观察位" if not self.at_parking_view else "底盘未就绪 · 检查两板串口和底盘固件"
            self.message.setText(f"{label} · {detail}")
            return
        self.positioned = False
        if self.parking_supported:
            self.parking_phase = "keyboard"
            self.drive_key = direction
            self.drive_request = self.session.begin_base_drive()
            self.drive_started = False
            self.drive_sent_at = monotonic()
            self.send_keyboard_speed(self.drive_sent_at)
            self.message.setText(f"{label} · 松键停止")
        else:
            self.command(SETUP_NUDGE, direction, 4, label=label)

    def send_keyboard_speed(self, now):
        speed = [0, 0, 0]
        direction = self.drive_key - 1
        speed[direction // 2] = 100 if direction % 2 == 0 else -100
        self.session.drive_base(self.drive_request, now, tuple(speed))

    def release_base_key(self, direction):
        if self.drive_key == direction:
            self.drive_key = None
            now = monotonic()
            if not self.session.finish_base_drive(self.drive_request, now):
                self.drive_request = self.drive_sent_at = None
                self.complete_parking()
                return
            self.drive_finished_at = now
            self.message.setText("等待底盘停轮")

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
        self.update_controls(None, 0, None, None)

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
            depth = (pick or place) if action == SETUP_PICK else place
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

    def start_batch(self, *, retrieve, single=False, align_first=False):
        tray = [field.value() for field in self.tray_fields]
        if single:
            point = tuple(field.value() for field in self.point_fields)
            transfers = [(self.slot.currentData(), self.target.currentData(), point)]
        else:
            targets = [choice.currentData() for choice in self.batch_targets]
            if sorted(targets) != [1, 2, 3]:
                self.message.setText("三个仓分别选 1、2、3 号靶，每个靶选一次")
                return
            if any(f"place{target}" not in self.points for target in (1, 3)):
                self.message.setText("先保存 1、3 号靶的点位 · 2 号使用对齐中心")
                return
            transfers = [(slot, target, self.point_pose(target)) for slot, target in enumerate(targets, start=1)]
        steps = deque()
        phases = (
            ("放置", (SETUP_TRAY_PICK, SETUP_PLACE)),
            ("抓回", (SETUP_PICK, SETUP_TRAY_STORE)),
        )
        if not align_first:
            phases = (phases[int(retrieve)],)
        try:
            for phase, actions in phases:
                for index, (slot, target, point) in enumerate(transfers, start=1):
                    for action in actions:
                        pose, label = self.transfer_command(action, slot, target, point, tray)
                        steps.append((action, pose, slot, f"{phase} {index}/{len(transfers)} · {label}"))
        except ValueError as exc:
            self.message.setText(str(exc))
            return
        self.batch_name = "对车放取全流程" if align_first else "抓回入仓" if retrieve else "放置"
        self.batch_count = len(transfers)
        self.batch_steps = steps
        if align_first:
            self.parking_phase = "view"
            self.preview_required.emit()
            self.go_to_view()
        else:
            self.advance_batch()

    def advance_batch(self):
        if not self.batch_steps:
            self.message.setText(f"{self.batch_name}完成 · {self.batch_count}/{self.batch_count} 件")
            self.batch_name = None
            return
        action, pose, slot, label = self.batch_steps.popleft()
        self.command(action, *pose, slot=slot if action in TRAY_ACTIONS else None, label=label)

    def go_to_depth(self, use_pick):
        yaw, out, place, pick = (field.value() for field in self.point_fields)
        depth = (pick or place) if use_pick else place
        pose = tuple(round(value * 100) for value in (yaw, out, depth))
        label = "抓回" if use_pick else "放置"
        self.command(SETUP_FIXED_STORE_PREVIEW, *pose,
                     label=f"到 {self.target.currentData()} 号靶{label}高度 · Z {depth:g} mm")

    def save_point(self):
        key = f"place{self.target.currentData()}"
        points = dict(self.points, **{key: [field.value() for field in self.point_fields]})
        if self.save_config(points):
            self.points = points
            self.show_points()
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
        if self.parking_supported or self.drive_request is not None:
            centers = result.get("ring_fitted_centers", centers)
        angle = station_angle(centers)
        if (self.parking_supported or self.drive_request is not None) and 2 not in centers:
            # 圆边短暂模糊时，当前帧唯一的 2 号框仍可用于平移。
            candidates = [item["center"] for item in result.get("detections", ())
                          if item.get("competition_id") == 2]
            if len(candidates) == 1:
                centers = {**centers, 2: tuple(candidates[0])}
        point = centers.get(2)
        if point is None:
            return centers, angle, None
        u, v = point
        u0, v0 = (field.value() for field in self.parking_uv)
        delta = None if angle is None else (angle + 90) % 180 - 90
        return centers, angle, (u - u0, v - v0, delta)

    def refresh(self, result):
        self.result = result
        self.parking_supported = bool(self.session and self.session.supports_base_drive(monotonic()))
        centers, angle, error = self.sample()
        lines = ["  ·  ".join(
            f"{target} 号 ({centers[target][0]:.1f}, {centers[target][1]:.1f})" if target in centers
            else f"{target} 号待识别" for target in (1, 2, 3))]
        u, v = (field.value() for field in self.parking_uv)
        lines.append(f"2 号目标 ({u:.1f}, {v:.1f}) px · 三靶水平")
        if error is not None:
            du, dv, _ = error
            lines.append(f"Δu {du:+.1f}  Δv {dv:+.1f} px")
        if angle is not None:
            lines.append(f"三靶拟合角 {(angle + 90) % 180 - 90:+.2f}°")
        else:
            lines.append("等待三个靶心拟合直线")
        if result and result.get("coordinate_space") == "raw_image_px" and result.get("frame_id") is not None:
            lines = ["切回畸变矫正画面后开始测量"]
        self.readout.setText("\n".join(lines))
        self.readout.setVisible(result is not None)
        snapshot, _ = self.session.status_snapshot() if self.session is not None else (None, None)
        arm = snapshot[1] if snapshot and monotonic() - snapshot[0] < 0.8 else None
        self.refresh_motion(error, arm)

    def refresh_motion(self, error, arm):
        now = monotonic()
        snapshot = self.session.setup_snapshot() if self.session else None
        setup = snapshot[1] if snapshot is not None and now - snapshot[0] < 0.8 else None
        flags = setup[2] if setup else 0
        if setup is None:
            self.at_parking_view = self.positioned = False
        if self.motion:
            request, sent_at, action = self.motion
            if setup and snapshot[0] >= sent_at and setup[0] == request and setup[1] != SETUP_BUSY:
                self.motion = None
                label, self.motion_label = self.motion_label, None
                if setup[1] == SETUP_DONE:
                    self.after = snapshot[0]
                    self.parking_frame = None
                    self.parking_samples = 0
                    if action == SETUP_PARK_VIEW:
                        self.at_parking_view = True
                        if self.parking_phase == "view":
                            self.begin_parking("position")
                        else:
                            self.message.setText("对车观察位就绪 · 识别 2 号后可到目标位置")
                    elif action == SETUP_NUDGE:
                        self.message.setText(f"{label} · 底盘已停" if self.parking_phase is None else
                                             f"{label} · 等待新画面")
                    elif self.batch_name:
                        self.advance_batch()
                    elif label:
                        self.message.setText(f"{label} · 32 动作完成")
                    else:
                        self.message.setText("STM32 动作完成")
                else:
                    self.parking_phase = None
                    self.batch_steps.clear()
                    self.batch_name = None
                    rejection = ("32 拒绝观察位 · 检查夹爪、坐标和固件是否更新" if action == SETUP_PARK_VIEW
                                 else "32 拒绝 · 检查姿态、深度和夹爪")
                    reason = {
                        SETUP_REJECTED: rejection,
                        SETUP_FAULT: f"32 · {MOTION_ERRORS.get(flags >> 4, '运动或位置反馈故障')}",
                        SETUP_STOPPED: "32 已停止",
                    }.get(setup[1], "32 动作异常")
                    if action == SETUP_NUDGE:
                        detail = {
                            SETUP_REJECTED: "底盘拒绝短步 · 检查两板连接和观察位",
                            SETUP_FAULT: "底盘短步故障 · 检查两板和电机反馈",
                            SETUP_STOPPED: "底盘已停止",
                        }.get(setup[1], "底盘短步异常")
                        self.message.setText(f"{label} · {detail}" if label else detail)
                    else:
                        self.message.setText(f"{label} · {reason}，请核对实际料位" if label else reason)
            elif snapshot is None:
                label = self.motion_label or "当前动作"
                self.stop_motion(send_stop=False)
                detail = "串口断开" if action == SETUP_NUDGE else "串口断开，请核对实际料位"
                self.message.setText(f"{label} · {detail}")
            elif action == SETUP_NUDGE and (setup is None or now - sent_at >= 2):
                label = self.motion_label
                self.stop_motion()
                self.message.setText(f"{label} · 未收到底盘完成回执" if label else "底盘回执超时")
            else:
                label = self.motion_label or "当前动作"
                detail = "等待串口状态更新" if setup is None else "等待 32 完成"
                self.message.setText(f"{label} · {detail}")
        if self.parking_phase == "keyboard":
            self.continue_drive(now, snapshot, setup, flags, error)
        elif self.parking_phase in ("position", "heading", "x", "y") and self.motion is None:
            if self.drive_request is not None or self.parking_supported:
                self.continue_drive(now, snapshot, setup, flags, error)
            else:
                self.continue_parking(now, setup, flags, error)
        self.update_controls(error, flags, setup, arm)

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
            if stamp is not None and stamp > self.after:
                self.parking.discard_measurement()
            return
        if (not flags & SETUP_BASE_READY or stamp <= self.after
                or (self.parking_frame is not None and stamp <= self.parking_frame)):
            return
        self.parking_frame = stamp
        self.parking_samples += 1
        if self.parking_samples < 3:
            return
        align_heading = self.parking_phase == "heading"
        translate_axis = {"x": 0, "y": 1}.get(self.parking_phase)
        try:
            position_tolerance, yaw_tolerance = (field.value() for field in self.parking_tolerance)
            gains = tuple(field.value() for field in self.parking_gains)
            directions = tuple(field.currentData() for field in self.parking_directions)
            if (directions[0] <= 2) == (directions[1] <= 2):
                raise ValueError("ΔU 和 ΔV 请分别选前后方向和横移方向")
            direction, ticks = self.parking.next_move(
                error, stamp, (gains[:3], gains[3:6], gains[6:]), directions, align_heading=align_heading,
                position_tolerance=position_tolerance, yaw_tolerance=yaw_tolerance,
                translation_axis=translate_axis,
            )
        except ValueError as exc:
            self.stop_motion()
            self.message.setText(f"对车停止 · {exc}")
            return
        if direction is None:
            self.complete_parking()
        elif direction == "angle":
            self.message.setText("等待三个稳定靶心，确认车身角度")
        else:
            label = "短步 PID · 已修正方向" if self.parking.direction_corrected else "短步 PID"
            self.command(SETUP_NUDGE, direction, ticks,
                         label=f"{label} · {BASE_DIRECTIONS[direction - 1]} {ticks * 40} ms")

    def continue_drive(self, now, snapshot, setup, flags, error):
        if setup is None:
            self.stop_motion(send_stop=snapshot is not None)
            self.message.setText("视觉 PID 已停止 · 等待串口状态")
            return
        if self.drive_request is not None and snapshot[0] >= self.drive_sent_at and setup[0] == self.drive_request:
            if setup[1] == SETUP_BUSY:
                self.drive_started = True
            elif self.drive_started or self.drive_finished_at is not None or setup[1] != SETUP_DONE:
                self.complete_drive(setup[1])
                return
        if self.drive_finished_at is not None:
            if now - self.drive_finished_at > 2.0:
                self.stop_motion()
                self.message.setText("视觉 PID 已停止 · 未收到底盘停轮回执")
            return
        if self.drive_request is not None and not self.drive_started and now - self.drive_sent_at > 1.0:
            self.stop_motion()
            self.message.setText("底盘未应答速度指令 · 已停止")
            return
        if self.drive_request is not None and not self.parking_supported:
            self.stop_motion()
            self.message.setText("连续调试已停止 · 底盘速度状态丢失")
            return
        if self.parking_phase == "keyboard":
            self.send_keyboard_speed(now)
            return
        self.update_drive_velocity(now, flags, error)

    def complete_drive(self, status):
        self.session.clear_base_drive()
        self.drive_request = self.drive_sent_at = None
        self.drive_started = False
        if status == SETUP_DONE and self.drive_finished_at is not None:
            self.drive_finished_at = None
            self.complete_parking()
        else:
            self.stop_motion(send_stop=False)
            self.message.setText("连续调试已停止 · 底盘回报未完成")

    def update_drive_velocity(self, now, flags, error):
        stamp = (self.result or {}).get("read_time_monotonic_s")
        if error is None or stamp is None or now - stamp > BASE_DRIVE_MAX_AGE_S:
            self.parking_samples = 0
            self.parking.discard_measurement()
            if self.drive_request is not None:
                self.session.drive_base(self.drive_request, now, (0, 0, 0))
            self.message.setText("等待 2 号靶 · 底盘零速")
            return
        if self.drive_request is None and not flags & SETUP_BASE_READY:
            if now - self.after > 3:
                self.stop_motion()
                self.message.setText("视觉 PID 已停止 · 等待底盘就绪")
            return
        if stamp <= self.after or (self.parking_frame is not None and stamp <= self.parking_frame):
            return
        self.parking_frame = stamp
        gains = tuple(field.value() for field in self.parking_gains)
        directions = self.parking.effective_directions(tuple(field.currentData() for field in self.parking_directions))
        position_tolerance, yaw_tolerance = (field.value() for field in self.parking_tolerance)
        if (directions[0] <= 2) == (directions[1] <= 2):
            self.stop_motion()
            self.message.setText("X 和 Y 请分别选前后方向和横移方向")
            return
        velocity = self.parking.velocity(
            error, stamp, (gains[:3], gains[3:6], gains[6:]), directions,
            align_heading=self.parking_phase == "heading",
            position_tolerance=position_tolerance, yaw_tolerance=yaw_tolerance,
            translation_axis={"x": 0, "y": 1}.get(self.parking_phase),
            combined=self.session.supports_base_drive(now, combined=True),
        )
        if velocity is None:
            self.parking_samples = 0
            if self.drive_request is not None:
                self.session.drive_base(self.drive_request, stamp, (0, 0, 0))
            self.message.setText("等待三个靶心 · 底盘零速")
            return
        if not any(velocity):
            axis = {"x": 0, "y": 1}.get(self.parking_phase)
            position_error = hypot(*error[:2]) if axis is None else abs(error[axis])
            if position_error > position_tolerance or (
                self.parking_phase == "heading" and abs(error[2]) > yaw_tolerance
            ):
                self.stop_motion()
                self.message.setText("视觉 PID 已停止 · 输出为零，请检查 PID 参数")
                return
            self.parking_samples += 1
            if self.parking_samples >= 3:
                if self.drive_request is None:
                    self.complete_parking()
                else:
                    self.session.drive_base(self.drive_request, stamp, (0, 0, 0), finish=True)
                    self.drive_finished_at = now
                    self.message.setText("视觉 PID 已到位 · 等待底盘停轮")
                return
        else:
            self.parking_samples = 0
            if self.drive_request is None:
                self.drive_request = self.session.begin_base_drive()
                self.drive_sent_at = now
                self.drive_started = False
        if self.drive_request is not None:
            self.session.drive_base(self.drive_request, stamp, velocity)
            label = "连续对齐车身" if self.parking_phase == "heading" else "连续 PID"
            self.message.setText(f"{label} · 前后 {velocity[0]:+d}% · 横移 {velocity[1]:+d}% · 转向 {velocity[2]:+d}%")

    def complete_parking(self):
        phase, self.parking_phase = self.parking_phase, None
        if phase == "keyboard":
            self.message.setText("底盘已停")
            return
        if phase in ("x", "y"):
            self.message.setText(f"{phase.upper()} 轴已到位 · 可保存方向或继续测试")
            return
        self.positioned = True
        if self.batch_name:
            if phase == "heading":
                self.advance_batch()
            else:
                self.begin_parking("heading")
            return
        self.message.setText("2 号位置和车身角度已对齐" if phase == "heading" else
                             "已到 2 号目标位置 · 请点「对齐车身」")

    def update_controls(self, error, flags, setup, arm):
        idle = self.motion is None and self.parking_phase is None and self.batch_name is None
        ready = self.active and idle and arm is not None and bool(flags & SETUP_ARM_READY)
        self.base_ready = ready and self.at_parking_view and bool(flags & SETUP_BASE_READY)
        self.target.setEnabled(idle)
        self.slot.setEnabled(idle)
        for choice in self.batch_targets:
            choice.setEnabled(idle)
        self.observation_panel.setEnabled(idle)
        self.parking_panel.setEnabled(idle)
        self.point_panel.setEnabled(idle)
        self.tray_panel.setEnabled(idle)
        self.claw.setEnabled(ready)
        fresh_sample = error is not None and self.result["read_time_monotonic_s"] > self.after
        self.capture_uv.setEnabled(idle and self.at_parking_view and fresh_sample)
        self.store_parking.setEnabled(idle)
        self.position.setEnabled(self.base_ready and fresh_sample)
        self.test_x.setEnabled(self.position.isEnabled())
        self.test_y.setEnabled(self.position.isEnabled())
        self.align.setEnabled(self.base_ready and self.positioned and fresh_sample)
        self.position.setToolTip(("连续速度跟随" if self.parking_supported else "底盘回报短步模式") if self.base_ready else
                                 "需两块 32 就绪，机械臂空爪到对车观察位")
        self.stop.setEnabled(self.session is not None and (not idle or bool(setup and setup[1] == SETUP_BUSY)))
        self.to_place_depth.setEnabled(ready)
        self.to_pick_depth.setEnabled(ready)
        claw_open = arm is not None and bool(arm.flags & BENCH_CLAW_OPEN)
        claw_closed = arm is not None and not claw_open
        self.view.setEnabled(ready)
        self.full_cycle.setEnabled(ready and claw_open)
        self.place.setEnabled(ready and claw_closed)
        self.pick.setEnabled(ready and claw_open)
        self.select_slot.setEnabled(ready and claw_open)
        self.tray_pick.setEnabled(ready and claw_open)
        self.tray_store.setEnabled(ready and claw_closed)
        self.batch_place.setEnabled(ready and claw_open)
        self.single_pick.setEnabled(ready and claw_open)
        self.batch_pick.setEnabled(ready and claw_open)
        if self.session is None:
            link = "机械臂串口未启用 · 启动时加 --serial-port"
        elif not idle or (setup and setup[1] == SETUP_BUSY):
            link = "机械臂／底盘动作执行中"
        elif arm is None:
            link = "机械臂 32 无回执 · 检查 USB 和供电"
        elif not flags & SETUP_FIXED:
            link = "等待 32 的点位状态 · 检查机械臂调试固件"
        elif (setup and setup[1] == SETUP_FAULT and flags >> 4 in (0, 11)
              and arm.reason in SETUP_FAILURE_REASONS):
            link = f"机械臂 32 · {SETUP_FAILURE_REASONS[arm.reason]}"
        elif flags >> 4:
            link = f"机械臂 32 · {MOTION_ERRORS.get(flags >> 4, '运动故障')}"
        else:
            link = "机械臂 32 已就绪" if ready else "机械臂 32 已连接 · 等待回零和位置反馈"
        self.link_text.setText(link)

    def clear_measurement(self):
        self.at_parking_view = self.positioned = False
        snapshot = self.session.setup_snapshot() if self.session is not None else None
        if self.motion or self.parking_phase is not None or self.batch_name or (snapshot and snapshot[1][1] == SETUP_BUSY):
            self.stop_motion()
        self.refresh(None)

    def cancel_visual_measurement(self):
        if self.parking_phase is not None:
            self.stop_motion()

    def save_config(self, points, *, directions=None, verified=None):
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            pending = self.path.with_suffix(".tmp")
            pending.write_text(json.dumps({
                "camera": self.camera, "size": [self.width, self.height],
                "points": points,
                "view_light": self.view_light.value(),
                "parking_pose": [field.value() for field in self.view_fields],
                "parking_uv": [field.value() for field in self.parking_uv],
                "parking_tolerance": [field.value() for field in self.parking_tolerance],
                "parking_gains": [field.value() for field in self.parking_gains],
                "parking_directions": (directions if directions is not None else
                                       [field.currentData() for field in self.parking_directions]),
                "parking_directions_verified": (verified if verified is not None else
                                                [polarity == 1 and not self.parking.swap_translation_axes
                                                 for polarity in self.parking.polarity]),
                "tray_pose": [field.value() for field in self.tray_fields],
                "batch_targets": [choice.currentData() for choice in self.batch_targets],
            }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            pending.replace(self.path)
        except OSError as exc:
            self.message.setText(f"保存失败 · {exc}")
            return False
        return True

    def draw(self, image):
        if (self.result or {}).get("coordinate_space") != "undistorted_image_px":
            return image
        centers, angle, _ = self.sample()
        frame = image.copy()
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
