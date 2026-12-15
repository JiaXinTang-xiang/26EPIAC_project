"""放置调试页的停车基准、放置准心及串口测量。"""

import csv
from datetime import datetime
import json
from pathlib import Path
from time import monotonic

import cv2
from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QComboBox, QDoubleSpinBox, QFormLayout, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget,
)

from Vison.vision.parking_control import ParkingControl
from Vison.vision.ring_alignment import angle_delta, station_angle
from Vison.vision.uart_protocol import ARM_HAS_RING_MEASURE, RING_PARKING, RING_PLACEMENT
from Vison.vision.uart_protocol import (
    BENCH_CLAW_OPEN, SETUP_ABOVE, SETUP_ARM_READY, SETUP_BASE_READY, SETUP_BUSY, SETUP_CLAW,
    SETUP_DONE, SETUP_JOG, SETUP_NUDGE, SETUP_PICK, SETUP_PLACE, SETUP_STOP, SETUP_TRY, SETUP_VIEW,
)

DIRECTORY = Path(__file__).resolve().parents[2] / "runs"


class RingDebugPanel(QWidget):
    changed = Signal()

    def __init__(self, config, session):
        super().__init__()
        self.session = session
        self.width, self.height = (config["capture"][key] for key in ("width", "height"))
        self.max_age = config["capture"]["max_frame_age_s"]
        self.camera = config["cameras"]["work"]
        self.path = DIRECTORY / "ring_debug.json"
        self.references = {}
        self.result = None
        self.waiting = None
        self.parking = ParkingControl()
        self.parking_active = False
        self.motion = None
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
        self.save = QPushButton()
        self.record = QPushButton("记录测量")
        self.send = QPushButton("发给 STM32")
        self.align = QPushButton("自动对齐车身")
        self.nudge_direction = QComboBox()
        self.nudge_direction.addItems(("前", "后", "左", "右", "逆时针", "顺时针"))
        self.nudge = QPushButton("底盘点动")
        self.stop = QPushButton("停止")
        self.view = QPushButton("到对车观察位")
        self.claw = QPushButton("开合夹爪")
        self.place = QPushButton("测试放置")
        self.pick = QPushButton("测试抓回")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 4, 0, 0)
        layout.setSpacing(4)
        layout.addWidget(self.mode)
        form = QFormLayout()
        form.setVerticalSpacing(4)
        form.addRow("目标", self.target)
        layout.addLayout(form)
        layout.addWidget(self.readout)
        layout.addWidget(self.pose_text)
        layout.addWidget(self.save)
        row = QHBoxLayout()
        row.addWidget(self.view)
        row.addWidget(self.claw)
        layout.addLayout(row)
        row = QHBoxLayout()
        row.addWidget(self.align)
        row.addWidget(self.stop)
        layout.addLayout(row)
        row = QHBoxLayout()
        row.addWidget(self.nudge_direction)
        row.addWidget(self.nudge)
        layout.addLayout(row)
        row = QHBoxLayout()
        row.addWidget(self.record)
        row.addWidget(self.send)
        layout.addLayout(row)
        self.point_panel = QWidget()
        points = QVBoxLayout(self.point_panel)
        points.setContentsMargins(0, 0, 0, 0)
        points.setSpacing(4)
        self.point_fields = []
        form = QFormLayout()
        for label, minimum, maximum in (("云台 °", -180, 180), ("伸出 mm", 0, 158),
                                        ("放置下降 mm", 0, 171.87), ("抓取下降 mm", 0, 171.87)):
            field = QDoubleSpinBox()
            field.setRange(minimum, maximum)
            form.addRow(label, field)
            self.point_fields.append(field)
        points.addLayout(form)
        self.capture_point = QPushButton("读取当前 XY")
        self.store_point = QPushButton("保存点位")
        self.above = QPushButton("到靶上方")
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
        for pair in ((self.capture_point, self.store_point), (self.above, self.try_down), (self.place, self.pick)):
            row = QHBoxLayout()
            for control in pair:
                row.addWidget(control)
            points.addLayout(row)
        layout.addWidget(self.point_panel)
        layout.addWidget(self.message)
        try:
            if self.path.exists():
                saved = json.loads(self.path.read_text(encoding="utf-8"))
                if saved["camera"] != self.camera or saved["size"] != [self.width, self.height]:
                    raise ValueError("相机或分辨率已变，请重新保存基准")
                for key, entry in saved["references"].items():
                    u, v = entry["point"]
                    angle, depth = entry.get("angle"), entry.get("depth_mm", 0)
                    if (key not in ("parking", "place1", "place2", "place3")
                            or not 0 <= u < self.width or not 0 <= v < self.height
                            or not 0 <= depth <= 171.87
                            or (key == "parking" and not -180 <= angle <= 180)):
                        raise ValueError("基准坐标或下降量越界")
                    if key == "parking":
                        first, last = entry["endpoints"]
                        for x, y in (first, last):
                            if not 0 <= x < self.width or not 0 <= y < self.height:
                                raise ValueError("停车基准连线越界")
                    if "arm_pose" in entry:
                        yaw, out, down = entry["arm_pose"]
                        if not (-180 <= yaw <= 180 and 0 <= out <= 655.35 and 0 <= down <= 655.35):
                            raise ValueError("记录的机械臂姿态越界")
                self.references = saved["references"]
                for key, values in saved.get("points", {}).items():
                    if key in ("place1", "place2", "place3") and len(values) == 4 and all(
                        field.minimum() <= value <= field.maximum()
                        for field, value in zip(self.point_fields, values)
                    ):
                        self.points[key] = values
        except (OSError, ValueError, AttributeError, KeyError, TypeError) as exc:
            self.message.setText(f"读取基准失败 · {exc}")

        self.mode.currentIndexChanged.connect(self.select)
        self.target.currentIndexChanged.connect(self.select)
        self.save.clicked.connect(self.save_reference)
        self.record.clicked.connect(self.record_sample)
        self.send.clicked.connect(self.send_sample)
        self.align.clicked.connect(self.start_alignment)
        self.nudge.clicked.connect(self.nudge_base)
        self.stop.clicked.connect(self.stop_motion)
        self.view.clicked.connect(lambda: self.command(SETUP_VIEW))
        self.claw.clicked.connect(lambda: self.command(SETUP_CLAW))
        self.above.clicked.connect(lambda: self.start_setup(SETUP_ABOVE))
        self.try_down.clicked.connect(lambda: self.start_setup(SETUP_TRY))
        self.place.clicked.connect(lambda: self.start_setup(SETUP_PLACE))
        self.pick.clicked.connect(lambda: self.start_setup(SETUP_PICK))
        self.capture_point.clicked.connect(self.capture_xy)
        self.store_point.clicked.connect(self.save_point)
        self.jog_minus.clicked.connect(lambda: self.jog(-1))
        self.jog_plus.clicked.connect(lambda: self.jog(1))
        self.select()

    def selection(self):
        kind = self.mode.currentData()
        number = 2 if kind == RING_PARKING else self.target.currentData()
        return kind, number, "parking" if kind == RING_PARKING else f"place{number}"

    def select(self):
        if self.parking_active or self.motion:
            self.stop_motion()
        if self.waiting is not None:
            self.session.cancel_ring_measurement()
            self.waiting = None
            self.message.clear()
        kind, _, key = self.selection()
        parking = kind == RING_PARKING
        self.point_panel.setVisible(not parking)
        for field, value in zip(self.point_fields, self.points.get(key, (-90, 32, 0, 0))):
            field.setValue(value)
        self.target.setEnabled(not parking)
        self.save.setText("保存放置准心")
        self.refresh(self.result)
        self.changed.emit()

    def start_alignment(self):
        if not self.align.isEnabled():
            return
        self.parking = ParkingControl()
        self.aligned = False
        self.parking_active = True
        self.after = monotonic()
        self.parking_frame = None
        self.parking_samples = 0
        self.message.setText("对齐启动 · 等待新帧")
        self.refresh(self.result)

    def stop_motion(self):
        if self.parking_active or (self.motion and self.motion[2] == SETUP_NUDGE):
            self.aligned = False
        self.parking_active = False
        self.motion = None
        if self.session is not None:
            self.session.setup_command(SETUP_STOP)
        self.message.setText("已请求停止底盘和机械臂测试")

    def nudge_base(self):
        self.aligned = False
        self.command(SETUP_NUDGE, self.nudge_direction.currentIndex() + 1, 4)

    def command(self, action, yaw=0, out=0, down=0):
        request = self.session.setup_command(action, yaw, out, down)
        self.motion = request, monotonic() + (2 if action == SETUP_NUDGE else 18), action
        self.message.setText("等待 STM32 执行")

    def start_setup(self, action):
        yaw, out, place, pick = (field.value() for field in self.point_fields)
        use_pick = action == SETUP_PICK or (action == SETUP_TRY and self.try_kind.currentIndex() == 1)
        down = 0 if action == SETUP_ABOVE else pick if use_pick else place
        self.command(action, round(yaw * 100), round(out * 100), round(down * 100))

    def capture_xy(self):
        pose = self.arm_pose(self.link_status()[1])
        if pose:
            for field, value in zip(self.point_fields, pose[:2]):
                field.setValue(value)

    def jog(self, sign):
        pose = self.arm_pose(self.link_status()[1])
        if pose is None:
            return
        values = list(pose)
        axis = self.jog_axis.currentIndex()
        values[axis] += sign
        values[0] = angle_delta(values[0], 0)
        values[1] = max(0, min(158, values[1]))
        values[2] = max(0, min(171.87, values[2]))
        self.command(SETUP_JOG, *(round(value * 100) for value in values))

    def save_point(self):
        key = f"place{self.target.currentData()}"
        points = dict(self.points, **{key: [field.value() for field in self.point_fields]})
        if self.save_config(self.references, points):
            self.points = points
            self.message.setText("点位已保存")

    def sample(self):
        now = monotonic()
        result = self.result or {}
        stamp = result.get("read_time_monotonic_s")
        if (result.get("coordinate_space") != "undistorted_image_px" or stamp is None
                or not 0 <= now - stamp <= self.max_age):
            return {}, None, None
        centers = result.get("ring_centers", {})
        kind, number, key = self.selection()
        angle = station_angle(centers) if kind == RING_PARKING else None
        reference = self.references.get(key)
        point = centers.get(number)
        if point is None or (reference is None and kind != RING_PARKING):
            return centers, angle, None
        u, v = point
        u0, v0 = (self.width / 2, self.height / 2) if kind == RING_PARKING else reference["point"]
        delta = None if angle is None else (angle + 90) % 180 - 90
        return centers, angle, (u - u0, v - v0, delta)

    def refresh(self, result):
        self.result = result
        kind, number, key = self.selection()
        parking = kind == RING_PARKING
        centers, angle, error = self.sample()
        point = centers.get(number)
        reference = self.references.get(key)
        lines = [f"{number} 号靶心  ({point[0]:.1f}, {point[1]:.1f}) px" if point else
                 f"等待 {number} 号靶稳定圆心（3 帧）"]
        if parking:
            lines.append(f"停车目标 ({self.width // 2}, {self.height // 2}) px · 水平")
        elif reference:
            u, v = reference["point"]
            lines.append(f"已存基准  ({u:.1f}, {v:.1f}) px")
        else:
            lines.append("请保存停车基准" if parking else "请保存该靶的放置准心")
        if error:
            du, dv, delta = error
            lines.append(f"Δu {du:+.1f}  Δv {dv:+.1f} px")
            if parking:
                lines.append(f"图像角差 {delta:+.2f}°" if delta is not None else "角度需三个靶心")
        elif parking and angle is not None:
            lines.append(f"三靶连线 {angle:+.2f}°")
        if result and result.get("coordinate_space") == "raw_image_px" and result.get("frame_id") is not None:
            lines = ["切回畸变矫正画面后开始测量"]
        self.readout.setText("\n".join(lines))
        self.save.setVisible(not parking)
        self.view.setVisible(parking)
        self.align.setVisible(parking)
        self.nudge.setVisible(parking)
        self.nudge_direction.setVisible(parking)
        self.save.setEnabled(point is not None)
        self.record.setEnabled(error is not None)
        online, arm = self.link_status()
        current_pose = self.arm_pose(arm)
        saved_pose = reference.get("arm_pose") if reference else None
        pose = []
        if saved_pose:
            pose.append("标定 · 云台 {:.2f}°  伸出 {:.2f}  下降 {:.2f} mm".format(*saved_pose))
        if current_pose:
            pose.append("当前 · 云台 {:.2f}°  伸出 {:.2f}  下降 {:.2f} mm".format(*current_pose))
        self.pose_text.setText("\n".join(pose))
        self.pose_text.setVisible(bool(pose))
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
        self.send.setEnabled(error is not None and online and self.waiting is None)
        self.refresh_motion(parking, error, arm)

    def refresh_motion(self, parking, error, arm):
        now = monotonic()
        snapshot = self.session.setup_snapshot() if self.session else None
        setup = snapshot[1] if snapshot is not None and now - snapshot[0] < 0.8 else None
        flags = setup[2] if setup else 0
        if setup is None:
            self.aligned = False
        if self.motion:
            request, deadline, action = self.motion
            if setup and setup[0] == request and setup[1] != SETUP_BUSY:
                self.motion = None
                if setup[1] == SETUP_DONE:
                    self.after = snapshot[0]
                    self.parking_frame = None
                    self.parking_samples = 0
                    self.message.setText("底盘停稳 · 等待新画面" if action == SETUP_NUDGE else "STM32 动作完成")
                else:
                    self.parking_active = False
                    self.message.setText({2: "32 拒绝 · 检查姿态、深度和夹爪", 3: "32 反馈运动故障",
                                          4: "32 已停止"}.get(setup[1], "32 动作异常"))
            elif now >= deadline or setup is None:
                self.stop_motion()
                self.message.setText("动作回执超时")
        if self.parking_active and self.motion is None:
            stamp = (self.result or {}).get("read_time_monotonic_s")
            if setup is None or now - self.after > 3:
                self.stop_motion()
                self.message.setText("等不到新靶心或底盘状态，对齐已停止")
            elif (flags & SETUP_BASE_READY and error is not None and stamp > self.after
                  and stamp != self.parking_frame):
                self.parking_frame = stamp
                self.parking_samples += 1
                if self.parking_samples >= 3:
                    try:
                        direction, ticks = self.parking.next_move(error)
                        if direction is None:
                            self.parking_active = False
                            self.aligned = True
                            self.message.setText("车身已对齐")
                        elif direction == "angle":
                            self.message.setText("等待三靶，确认车身角度")
                        else:
                            self.command(SETUP_NUDGE, direction, ticks)
                    except ValueError as exc:
                        self.stop_motion()
                        self.message.setText(f"对齐停止 · {exc}")
        idle = self.motion is None and not self.parking_active
        ready = self.active and idle and bool(flags & SETUP_ARM_READY)
        self.mode.setEnabled(idle)
        self.target.setEnabled(idle and not parking)
        self.view.setEnabled(ready and parking)
        self.claw.setEnabled(ready)
        self.align.setEnabled(ready and parking and error is not None and bool(flags & SETUP_BASE_READY))
        self.nudge.setEnabled(ready and parking and bool(flags & SETUP_BASE_READY))
        self.align.setToolTip("2 号靶对中，三靶连线修航向" if flags & SETUP_BASE_READY else
                              "需两块 32 联机、底盘就绪、空爪到对车观察位")
        self.stop.setEnabled(self.session is not None and (not idle or bool(setup and setup[1] == SETUP_BUSY)))
        for button in (self.above, self.capture_point, self.jog_minus, self.jog_plus):
            button.setEnabled(ready)
        claw_open = arm is not None and bool(arm.flags & BENCH_CLAW_OPEN)
        self.try_down.setEnabled(ready and self.point_fields[2 + self.try_kind.currentIndex()].value() > 0)
        self.place.setEnabled(ready and self.aligned and self.point_fields[2].value() > 0
                              and arm is not None and not claw_open)
        self.pick.setEnabled(ready and self.aligned and self.point_fields[3].value() > 0 and claw_open)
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
        self.aligned = False
        snapshot = self.session.setup_snapshot() if self.session is not None else None
        if self.motion or self.parking_active or (snapshot and snapshot[1][1] == SETUP_BUSY):
            self.stop_motion()
        if self.session is not None:
            self.session.cancel_ring_measurement()
        if self.waiting is not None:
            self.message.setText("测量发送已结束")
        self.waiting = None
        self.refresh(None)

    def save_reference(self):
        kind, number, key = self.selection()
        centers, angle, _ = self.sample()
        if number not in centers or (kind == RING_PARKING and angle is None):
            return
        entry = {"point": centers[number]}
        if kind == RING_PARKING:
            entry.update(angle=angle, endpoints=(centers[1], centers[3]))
        else:
            entry["depth_mm"] = self.point_fields[2].value()
        pose = self.arm_pose(self.link_status()[1])
        if pose is not None:
            entry["arm_pose"] = pose
        references = dict(self.references, **{key: entry})
        if self.save_config(references, self.points):
            self.references = references
            self.message.setText("放置准心已保存")
            self.refresh(self.result)
            self.changed.emit()

    def save_config(self, references, points):
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            pending = self.path.with_suffix(".tmp")
            pending.write_text(json.dumps({
                "camera": self.camera, "size": [self.width, self.height], "references": references,
                "points": points,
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
        kind, number, _ = self.selection()
        path = self.path.with_suffix(".csv")
        pose = self.arm_pose(self.link_status()[1]) or ("", "", "")
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("a", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                if stream.tell() == 0:
                    writer.writerow(("time", "mode", "target", "frame", "u_px", "v_px", "du_px", "dv_px",
                                     "image_angle_error_deg", "yaw_deg", "out_mm", "observe_down_mm", "place_down_mm"))
                writer.writerow((datetime.now().isoformat(timespec="seconds"), kind, number, self.result["frame_id"],
                                 *centers[number], *error, *pose,
                                 (self.point_fields[2].value() or "") if kind == RING_PLACEMENT else ""))
        except OSError as exc:
            self.message.setText(f"记录失败 · {exc}")
        else:
            self.message.setText(f"已记录到 {path.name}")

    def send_sample(self):
        _, _, error = self.sample()
        if error is None or self.waiting is not None or not self.link_status()[0]:
            return
        kind, number, _ = self.selection()
        request = self.session.send_ring_measurement(
            self.result["read_time_monotonic_s"], self.result["frame_id"], kind, number, *error,
        )
        self.waiting = request, monotonic() + 1
        self.message.setText("等待 STM32 确认测量")
        self.refresh(self.result)

    def draw(self, image):
        if (self.result or {}).get("coordinate_space") != "undistorted_image_px":
            return image
        centers, angle, _ = self.sample()
        kind, _, key = self.selection()
        reference = self.references.get(key)
        frame = image.copy()
        if kind == RING_PARKING:
            cv2.drawMarker(frame, (self.width // 2, self.height // 2), (255, 200, 60), cv2.MARKER_CROSS, 24, 2)
            cv2.line(frame, (0, self.height // 2), (self.width - 1, self.height // 2), (255, 200, 60), 1)
        elif reference:
            cv2.drawMarker(frame, tuple(map(round, reference["point"])), (255, 200, 60), cv2.MARKER_CROSS, 24, 2)
        if angle is not None:
            cv2.line(frame, tuple(map(round, centers[1])), tuple(map(round, centers[3])),
                     (80, 240, 80), 2, cv2.LINE_AA)
        return frame
