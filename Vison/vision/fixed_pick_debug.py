"""固定抓取台架：示教三个点、观察转盘、分步抓取和入仓。"""

from collections import deque
import json
from math import dist, isfinite
from pathlib import Path
from time import monotonic

from PySide6.QtWidgets import (
    QComboBox, QDoubleSpinBox, QFormLayout, QGridLayout, QHBoxLayout, QLabel, QPushButton, QSpinBox, QWidget,
)

from Vison.vision.material_colors import MATERIAL_COLORS
from Vison.vision.uart_protocol import (
    BENCH_CLAW_OPEN, SETUP_ARM_READY, SETUP_BUSY, SETUP_CLAW, SETUP_DONE, SETUP_FIXED,
    SETUP_FIXED_GRAB, SETUP_FIXED_LOAD, SETUP_FIXED_POINT, SETUP_FIXED_STORE,
    SETUP_FIXED_VIEW, SETUP_FIXED_VIEW_CUSTOM,
    SETUP_FAULT, SETUP_REJECTED, SETUP_STOP, SETUP_STOPPED,
)

POINTS = ("下", "左", "右")
COLORS = {number: name for number, (_, name) in MATERIAL_COLORS.items()}
POINT_FILE = Path(__file__).resolve().parents[2] / "runs" / "fixed_pick_debug.json"
DEFAULT_VIEW_OUT_MM = 40
STILL_PX = 2.0
TURN_PX = 5.0
MOTION_ERRORS = {
    1: "回零失败", 2: "行程越界", 3: "低位防撞条件不满足", 4: "电机反馈丢失",
    5: "电机位置无进展", 6: "电机运动超时", 7: "电机指令发送失败", 8: "停机指令发送失败",
    9: "回零后反馈交接超时", 10: "电机未停稳", 11: "运动被停止", 15: "云台运动故障",
}


class FixedPickPanel(QWidget):
    def __init__(self, session, *, frame_size=(640, 480), point_file=POINT_FILE):
        super().__init__()
        self.session = session
        self.point_file = point_file
        self.frame_size = frame_size
        self.observation_roi = None
        self.points = {}
        self.pose = None
        self.motion = None
        self.motion_accepted = False
        self.active = False
        self.at_view = False
        self.at_point = False
        self.waiting_for_turn = False
        self.editing_roi = False
        self.after = 0.0
        self.last_frame = None
        self.turn_origins = {}
        self.centers = deque(maxlen=3)
        self.task_index = 0
        self.message = QLabel("先保存点位，再联调抓放")
        self.pose_text = QLabel()
        self.point_status = QLabel()
        self.still_text = QLabel("停稳 0/3")
        self.task_text = QLabel()
        for label in (self.message, self.pose_text, self.point_status, self.still_text, self.task_text):
            label.setWordWrap(True)

        self.current_point, self.next_point = QComboBox(), QComboBox()
        for box in (self.current_point, self.next_point):
            box.addItems(POINTS)
        self.sequence = []
        sequence_row = QHBoxLayout()
        for index in range(3):
            choice = QComboBox()
            choice.setAccessibleName(f"第 {index + 1} 件颜色")
            if index:
                choice.addItem("跳过", None)
            for number, name in COLORS.items():
                choice.addItem(name, number)
            self.sequence.append(choice)
            sequence_row.addWidget(choice)
        self.restart = QPushButton("从第一件开始")
        self.view_z = self.spin(0, 171.87, 0)
        self.view_out = self.spin(0, 158, DEFAULT_VIEW_OUT_MM)
        self.wait_z = self.spin(0, 171.87, 50)
        self.view_light, self.wait_light = QSpinBox(), QSpinBox()
        for control, value in ((self.view_light, 50), (self.wait_light, 5)):
            control.setRange(0, 100)
            control.setValue(value)
            control.setSuffix("%")
            control.setKeyboardTracking(False)
        self.grab_z = self.spin(0, 171.87, 75)
        self.yaw, self.out = self.spin(-180.01, 180, -180.01), self.spin(-0.01, 158, -0.01)
        for field in (self.yaw, self.out):
            field.setSpecialValueText("未设置")
        self.view = QPushButton("到观察位")
        self.wait_turn = QPushButton("等转动后到当前点")
        self.go_wait = QPushButton("到等待位")
        self.go = QPushButton("到抓取位")
        self.go_wait.setToolTip("按当前填写的云台角、伸出量和等待 Z 移动")
        self.go.setToolTip("按当前填写的云台角、伸出量和抓取 Z 移动，夹爪保持张开")
        self.capture = QPushButton("读取当前 XY")
        self.save = QPushButton("保存点位")
        self.grab, self.store = QPushButton("抓取"), QPushButton("入仓")
        self.open_claw, self.stop = QPushButton("开合夹爪"), QPushButton("停止")

        layout = QFormLayout(self)
        layout.setContentsMargins(2, 4, 2, 4)
        layout.setVerticalSpacing(4)
        layout.addRow(self.pose_text)
        layout.addRow("抓取顺序", sequence_row)
        layout.addRow(self.task_text, self.restart)
        layout.addRow(self.still_text)
        layout.addRow("观察位 Z 目标", self.view_z)
        layout.addRow("观察位伸出", self.view_out)
        layout.addRow("观察位亮度", self.view_light)
        layout.addRow("等待 Z 目标", self.wait_z)
        layout.addRow("等待位亮度", self.wait_light)
        layout.addRow("抓取 Z 目标", self.grab_z)
        layout.addRow("当前抓取点", self.current_point)
        layout.addRow("入仓后去", self.next_point)
        layout.addRow("云台 °", self.yaw)
        layout.addRow("伸出 mm", self.out)
        point_actions = QHBoxLayout()
        point_actions.addWidget(self.go_wait)
        point_actions.addWidget(self.go)
        point_actions.addWidget(self.save)
        layout.addRow(point_actions)
        layout.addRow(self.point_status)
        layout.addRow(self.message)
        buttons = QGridLayout()
        for row, pair in enumerate((
            (self.capture, self.open_claw), (self.view, self.wait_turn),
            (self.grab, self.store), (self.stop,),
        )):
            for col, button in enumerate(pair):
                buttons.addWidget(button, row, col)
        layout.addRow(buttons)
        self.view_z.setSuffix(" mm")
        self.view_out.setSuffix(" mm")
        self.wait_z.setSuffix(" mm")
        self.wait_z.setToolTip("转盘转动时，到取料点后保持的下降量。数值越小，夹爪越高。")
        self.grab_z.setSuffix(" mm")
        self.grab_z.setToolTip("从最高点向下量。手动试走或点抓取时使用。")
        self.current_point.currentTextChanged.connect(self.select_point)
        self.next_point.currentTextChanged.connect(lambda: self.refresh_controls())
        for choice in self.sequence:
            choice.currentIndexChanged.connect(self.restart_sequence)
        self.restart.clicked.connect(self.restart_sequence)
        for field in (self.yaw, self.out, self.wait_z, self.grab_z):
            field.valueChanged.connect(self.position_edited)

        self.view.clicked.connect(self.go_to_view)
        self.wait_turn.clicked.connect(self.wait_for_turn)
        self.go_wait.clicked.connect(self.go_to_wait)
        self.go.clicked.connect(self.go_to_point)
        self.capture.clicked.connect(self.capture_xy)
        self.save.clicked.connect(self.save_point)
        self.grab.clicked.connect(lambda: self.command(SETUP_FIXED_GRAB, self.target_pose()))
        self.store.clicked.connect(self.store_piece)
        self.open_claw.clicked.connect(lambda: self.command(SETUP_CLAW))
        self.stop.clicked.connect(self.stop_motion)
        self.ready = self.loaded = self.supported = False
        self.claw_open = False
        self.read_config()
        self.select_point()
        self.show_target()

    @staticmethod
    def spin(low, high, initial):
        field = QDoubleSpinBox()
        field.setRange(low, high)
        field.setValue(initial)
        return field

    def read_config(self):
        if not self.point_file.exists():
            return
        try:
            saved = json.loads(self.point_file.read_text(encoding="utf-8"))
            for key, (yaw, out) in saved["points"].items():
                if key in POINTS and -180 <= yaw <= 180 and 0 <= out <= 158:
                    self.points[key] = (yaw, out)
            self.view_z.setValue(saved["view_z"])
            self.view_out.setValue(saved.get("view_out", self.view_out.value()))
            self.wait_z.setValue(saved.get("wait_z", self.wait_z.value()))
            self.view_light.setValue(saved.get("view_light", self.view_light.value()))
            self.wait_light.setValue(saved.get("wait_light", self.wait_light.value()))
            self.grab_z.setValue(saved["grab_z"])
            if saved.get("observation_size") == list(self.frame_size):
                self.observation_roi = self.valid_roi(saved.get("observation_roi"))
        except (OSError, AttributeError, KeyError, TypeError, ValueError):
            self.message.setText("无法读取已保存的抓取点位")

    def valid_roi(self, roi):
        width, height = self.frame_size
        if isinstance(roi, (list, tuple)) and len(roi) == 4 and all(type(value) is int for value in roi):
            x0, y0, x1, y1 = roi
            if 0 <= x0 < x1 <= width and 0 <= y0 < y1 <= height:
                return tuple(roi)
        return None

    def save_point(self):
        if not self.point_xy_is_set():
            return
        key = self.current_point.currentText()
        points = dict(self.points, **{key: (self.yaw.value(), self.out.value())})
        if self.save_config(points, self.observation_roi):
            self.points = points
            self.message.setText(f"{key}点已保存")
            self.refresh_controls()

    def set_recognition_roi(self, roi):
        if self.save_config(self.points, roi):
            self.observation_roi = roi
            self.turn_origins.clear()
            self.reset_samples()
            self.message.setText("识别区已保存" if roi is not None else "已恢复全图识别")

    def save_config(self, points, roi):
        try:
            self.point_file.parent.mkdir(parents=True, exist_ok=True)
            pending = self.point_file.with_suffix(".tmp")
            pending.write_text(json.dumps({
                "points": points, "view_z": self.view_z.value(), "grab_z": self.grab_z.value(),
                "view_out": self.view_out.value(),
                "wait_z": self.wait_z.value(),
                "view_light": self.view_light.value(), "wait_light": self.wait_light.value(),
                "observation_roi": roi, "observation_size": self.frame_size,
            }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            pending.replace(self.point_file)
        except OSError as exc:
            self.message.setText(f"保存失败 · {exc}")
            return False
        return True

    def select_point(self, *_):
        key = self.current_point.currentText()
        if key in self.points:
            yaw, out = self.points[key]
        else:
            yaw, out = self.yaw.minimum(), self.out.minimum()
            self.message.setText(f"{key}点还未设置 · 填入云台角和伸出量")
        self.yaw.setValue(yaw)
        self.out.setValue(out)
        self.position_edited()

    def position_edited(self, *_):
        self.at_point = False
        self.reset_samples()
        self.refresh_controls()

    def capture_xy(self):
        if self.pose is None:
            self.message.setText("还没有实测位置，可直接填写云台角和伸出量")
            return
        self.yaw.setValue(self.pose[0])
        self.out.setValue(self.pose[1])

    def selected_colors(self):
        return [choice.currentData() for choice in self.sequence if choice.currentData() is not None]

    def restart_sequence(self, *_):
        self.task_index = 0
        self.show_target()

    def show_target(self):
        self.reset_samples()
        colors = self.selected_colors()
        current = f"当前任务色 {COLORS[colors[self.task_index]]}" if self.task_index < len(colors) else "本轮完成"
        self.task_text.setText(f"{current} · 已入仓 {self.task_index}/{len(colors)}")
        self.refresh_controls()

    def reset_samples(self, *_):
        self.centers.clear()
        self.still_text.setText("停稳 0/3")

    def wait_for_turn(self):
        if not self.at_view:
            self.message.setText("先点「到观察位」，到位后再等转盘转动")
            return
        if self.task_index >= len(self.selected_colors()):
            self.message.setText("本轮完成 · 点「从第一件开始」可再试")
            return
        if not self.point_xy_is_set():
            return
        if self.wait_z.value() >= self.grab_z.value():
            self.message.setText("等待 Z 要小于抓取 Z，给物料留出通过空间")
            return
        self.waiting_for_turn = True
        self.turn_origins.clear()
        self.last_frame = None
        self.message.setText("等待转盘转动 · 检出物料移动后去当前点")
        self.refresh_controls()

    def target_pose(self):
        return self.yaw.value(), self.out.value(), self.grab_z.value()

    def go_to_view(self):
        out = self.view_out.value()
        if out == DEFAULT_VIEW_OUT_MM:
            self.command(SETUP_FIXED_VIEW, (0, 0, self.view_z.value()))
        else:
            self.command(SETUP_FIXED_VIEW_CUSTOM, (0, out, self.view_z.value()))

    def go_to_point(self):
        self.command(SETUP_FIXED_POINT, self.target_pose(), point_stage="抓取位")

    def go_to_wait(self):
        self.command(SETUP_FIXED_POINT, (self.yaw.value(), self.out.value(), self.wait_z.value()),
                     point_stage="等待位")

    def point_xy_is_set(self):
        if self.yaw.value() < -180 or self.out.value() < 0:
            self.message.setText(f"先填写{self.current_point.currentText()}点的云台角和伸出量")
            return False
        return True

    def store_piece(self):
        name = self.next_point.currentText()
        if name not in self.points:
            self.message.setText("先保存「入仓后去」选中的点位")
            return
        yaw, out = self.points[name]
        if self.wait_z.value() >= self.grab_z.value():
            self.message.setText("等待 Z 要小于抓取 Z，给物料留出通过空间")
            return
        self.command(SETUP_FIXED_STORE, (yaw, out, self.wait_z.value()), next_name=name)

    def command(self, action, pose=(0, 0, 0), *, next_name=None, point_stage=None):
        if self.motion is not None:
            return
        if action in (SETUP_FIXED_POINT, SETUP_FIXED_GRAB) and not self.point_xy_is_set():
            return
        if self.session is None:
            self.message.setText("启动 Qt 时加 --serial-port 才能发指令")
            return
        self.waiting_for_turn = False
        self.reset_samples()
        if action != SETUP_CLAW:
            self.at_view = self.at_point = False
        sent_at = monotonic()
        request = self.session.setup_command(action, *(round(value * 100) for value in pose))
        self.motion = request, action, next_name, pose, sent_at, point_stage
        self.motion_accepted = False
        self.message.setText({
            SETUP_FIXED_POINT: f"前往{point_stage} · 云台 {pose[0]:.2f}° · 伸出 {pose[1]:.2f} mm · Z {pose[2]:.2f} mm",
            SETUP_FIXED_GRAB: f"抓取 · 下降到 Z {pose[2]:.2f} mm 后合爪",
        }.get(action, "等待 STM32 执行"))
        self.refresh_controls()

    def stop_motion(self):
        if self.session and not self.waiting_for_turn:
            self.session.setup_command(SETUP_STOP)
            self.ready = False
        self.motion = None
        self.waiting_for_turn = self.at_view = self.at_point = False
        self.reset_samples()
        self.message.setText("已取消等待或发出停止")
        self.refresh_controls()

    def deactivate(self):
        if self.motion is not None or self.waiting_for_turn:
            self.stop_motion()
        self.active = self.at_view = self.at_point = False
        self.reset_samples()

    def refresh(self, now, result, arm):
        snapshot = self.session.setup_snapshot() if self.session else None
        setup = snapshot[1] if snapshot and now - snapshot[0] < 0.8 else None
        self.pose = (arm.yaw_cdeg / 100, arm.out_cmm / 100, arm.down_cmm / 100) if arm and arm.flags & 1 else None
        pose_text = (
            "实测 云台 {:.2f}° · 伸出 {:.2f} mm · Z {:.2f} mm".format(*self.pose)
            if self.pose else "等待机械臂位置反馈"
        )
        flags = setup[2] if setup else 0
        motion_error = MOTION_ERRORS.get(flags >> 4, "")
        self.supported = bool(flags & SETUP_FIXED)
        self.loaded = bool(flags & SETUP_FIXED_LOAD)
        self.ready = self.active and self.supported and bool(flags & SETUP_ARM_READY) and self.pose is not None
        self.claw_open = bool(arm and arm.flags & BENCH_CLAW_OPEN)
        if arm:
            claw = "张开" if self.claw_open else "未报告张开"
            pose_text += f"\n夹爪指令状态 · {claw}"
        self.pose_text.setText(pose_text)
        if self.motion:
            request, action, name, pose, sent_at, point_stage = self.motion
            matching = setup and setup[0] == request and snapshot[0] >= sent_at
            if matching and setup[1] == SETUP_BUSY:
                self.motion_accepted = True
            if matching and setup[1] != SETUP_BUSY:
                self.motion = None
                if setup[1] == SETUP_DONE:
                    self.after = snapshot[0]
                    self.at_view = action in (SETUP_FIXED_VIEW, SETUP_FIXED_VIEW_CUSTOM)
                    self.at_point = action in (SETUP_FIXED_POINT, SETUP_FIXED_STORE)
                    if action == SETUP_FIXED_STORE:
                        self.current_point.setCurrentText(name)
                        self.yaw.setValue(pose[0])
                        self.out.setValue(pose[1])
                        self.at_point = True
                        self.task_index = min(self.task_index + 1, len(self.selected_colors()))
                        self.show_target()
                    self.message.setText({
                        SETUP_FIXED_VIEW: "观察位就绪",
                        SETUP_FIXED_VIEW_CUSTOM: "观察位就绪",
                        SETUP_FIXED_POINT: f"已到{point_stage} · Z {pose[2]:.2f} mm",
                        SETUP_FIXED_GRAB: "已合爪并抬升 · 可点入仓",
                        SETUP_FIXED_STORE: f"已放料、换仓并到下一等待位 · Z {pose[2]:.2f} mm",
                    }.get(action, "动作完成"))
                else:
                    if motion_error:
                        detail = f"STM32 · {motion_error}"
                    elif setup[1] == SETUP_REJECTED and action == SETUP_FIXED_STORE and not self.loaded:
                        detail = "32 未报告固定抓取夹料 · 用「抓取」完成抬升后再入仓"
                    else:
                        detail = {
                            SETUP_REJECTED: "STM32 拒绝 · 检查点位、夹爪和姿态",
                            SETUP_FAULT: "STM32 运动或反馈故障",
                            SETUP_STOPPED: "STM32 已停止",
                        }.get(setup[1], "动作异常")
                    self.message.setText(detail)
            elif now - sent_at >= (18 if self.motion_accepted else 1):
                self.stop_motion()
                self.message.setText("动作回执超时 · 请核对机械臂和仓位" if self.motion_accepted
                                     else "未收到 STM32 指令回执 · 可重试")
        if setup and not self.supported:
            self.message.setText("当前固件没有固定抓取接口，请烧录新版机械臂固件")
        self.observe(result or {})
        self.refresh_controls()
        if self.session is None or setup is None:
            reason = "等待 STM32 串口状态"
        elif not self.supported:
            reason = "当前固件未启用固定抓取"
        elif self.waiting_for_turn:
            reason = "正在等转盘转动 · 点停止可退出"
        elif self.motion is not None or setup[1] == SETUP_BUSY:
            reason = "动作执行中 · 完成后可继续试走"
        elif motion_error:
            reason = f"STM32 · {motion_error}"
        elif self.loaded:
            reason = "夹爪已夹料 · 入仓后可继续试走"
        elif not self.ready and setup[1] == SETUP_FAULT:
            reason = "STM32 报运动或反馈故障 · 等待机械臂恢复就绪"
        elif self.pose is None:
            reason = "等待机械臂位置反馈"
        elif not self.ready:
            reason = "STM32 当前未就绪 · 可发指令查看回报"
        elif self.editing_roi:
            reason = "完成框选后可继续试走"
        else:
            reason = ""
        self.point_status.setText(reason)
        self.point_status.setVisible(bool(reason))

    def observe(self, result):
        stamp = result.get("read_time_monotonic_s")
        if (not (self.waiting_for_turn or self.at_point) or not result.get("valid") or stamp is None
                or result.get("recognition_roi") != self.observation_roi):
            self.reset_samples()
            self.turn_origins.clear()
            return
        if stamp <= self.after or (self.last_frame is not None and stamp <= self.last_frame):
            return
        self.last_frame = stamp
        by_color = {}
        for item in result["detections"]:
            center = tuple(item["center"])
            if all(isfinite(value) for value in center):
                by_color.setdefault(item["competition_id"], []).append(center)
        if self.waiting_for_turn:
            unambiguous = {color: points[0] for color, points in by_color.items() if len(points) == 1}
            self.turn_origins = {
                color: self.turn_origins.get(color, point) for color, point in unambiguous.items()
            }
            if any(dist(point, self.turn_origins[color]) >= TURN_PX for color, point in unambiguous.items()):
                self.go_to_wait()
            return
        colors = self.selected_colors()
        targets = by_color.get(colors[self.task_index], []) if self.task_index < len(colors) else []
        if len(targets) != 1:
            self.reset_samples()
            return
        center = targets[0]
        delta = max((dist(center, previous) for previous in self.centers), default=0.0)
        if delta > STILL_PX:
            self.centers.clear()
        self.centers.append(center)
        count = len(self.centers)
        self.still_text.setText(f"停稳 {count}/3 · 变化 {delta:.1f} px" + (" · 已停稳" if count == 3 else ""))

    def refresh_controls(self):
        idle = self.motion is None and not self.waiting_for_turn
        can_command = idle and not self.editing_roi
        for widget in (self.view_z, self.view_out, self.grab_z, self.current_point, self.yaw, self.out):
            widget.setEnabled(idle and not self.loaded)
        self.wait_z.setEnabled(idle)
        self.save.setEnabled(idle)
        self.next_point.setEnabled(idle)
        for choice in self.sequence:
            choice.setEnabled(idle and not self.loaded)
        self.restart.setEnabled(idle and not self.loaded and self.task_index > 0)
        self.view.setEnabled(can_command)
        self.wait_turn.setEnabled(can_command)
        self.go_wait.setEnabled(can_command)
        self.go.setEnabled(can_command)
        self.grab.setEnabled(can_command)
        self.grab.setToolTip("确认物料在夹爪内后手动抓取")
        self.store.setEnabled(can_command)
        self.capture.setEnabled(can_command)
        self.open_claw.setEnabled(can_command)
        self.stop.setEnabled(self.session is not None)
