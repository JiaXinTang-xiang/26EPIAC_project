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
from Vison.vision.turntable_plan import POINTS, STILL_PX, TURN_PX, TurntablePlan
from Vison.vision.uart_protocol import (
    BENCH_CLAW_OPEN, SETUP_ARM_READY, SETUP_BUSY, SETUP_CLAW_CLOSE, SETUP_CLAW_OPEN, SETUP_DONE, SETUP_FIXED,
    SETUP_FIXED_GRAB, SETUP_FIXED_LOAD, SETUP_FIXED_POINT, SETUP_FIXED_STORE, SETUP_FIXED_STORE_PREVIEW,
    SETUP_FIXED_VIEW, SETUP_FIXED_VIEW_CUSTOM,
    SETUP_FAULT, SETUP_REJECTED, SETUP_STOP, SETUP_STOPPED,
)

STORE_POINT = "存"
DEFAULT_STORE_POSE = (-178.0, 12.0, 50.0)
COLORS = {number: name for number, (_, name) in MATERIAL_COLORS.items()}
POINT_FILE = Path(__file__).resolve().parents[2] / "runs" / "fixed_pick_debug.json"
DEFAULT_VIEW_OUT_MM = 40
DEFAULT_PICK_COLORS = (1, 4, 6)
STILL_SAMPLE_INTERVAL_S = 0.05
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
        self.store_point = DEFAULT_STORE_POSE
        self.pose = None
        self.motion = None
        self.motion_accepted = False
        self.auto_running = False
        self.plan_only = False
        self.plan = None
        self.planned_point = None
        self.grab_started = None
        self.wait_started = None
        self.observation_anchors = {}
        self.marking = False
        self.marked_slots = {}
        self.active = False
        self.at_view = False
        self.at_point = False
        self.waiting_for_turn = False
        self.editing_roi = False
        self.after = 0.0
        self.last_frame = None
        self.turn_origins = {}
        self.centers = deque(maxlen=3)
        self.last_still_sample = None
        self.task_index = 0
        self.message = QLabel("先保存点位，再联调抓放")
        self.pose_text = QLabel()
        self.point_status = QLabel()
        self.still_text = QLabel("停稳 0/3")
        self.plan_text = QLabel("先在观察位标记下／左／右")
        self.cycle_text = QLabel()
        self.task_text = QLabel()
        for label in (self.message, self.pose_text, self.point_status, self.still_text,
                      self.plan_text, self.cycle_text, self.task_text):
            label.setWordWrap(True)

        self.current_point, self.next_point = QComboBox(), QComboBox()
        self.current_point.addItems((*POINTS, STORE_POINT))
        self.next_point.addItems(POINTS)
        self.sequence = []
        sequence_row = QHBoxLayout()
        for index in range(3):
            choice = QComboBox()
            choice.setAccessibleName(f"第 {index + 1} 件颜色")
            if index:
                choice.addItem("跳过", None)
            for number, name in COLORS.items():
                choice.addItem(name, number)
            choice.setCurrentIndex(choice.findData(DEFAULT_PICK_COLORS[index]))
            self.sequence.append(choice)
            sequence_row.addWidget(choice)
        self.restart = QPushButton("从第一件开始")
        self.view_z = self.spin(0, 171.87, 0)
        self.view_out = self.spin(0, 200, DEFAULT_VIEW_OUT_MM)
        self.wait_z = self.spin(0, 171.87, 50)
        self.view_light, self.wait_light = QSpinBox(), QSpinBox()
        for control, value in ((self.view_light, 50), (self.wait_light, 5)):
            control.setRange(0, 100)
            control.setValue(value)
            control.setSuffix("%")
            control.setKeyboardTracking(False)
        self.grab_z = self.spin(0, 171.87, 75)
        self.lift_z = self.spin(0, 171.87, 0)
        self.store_z = self.spin(0, 171.87, DEFAULT_STORE_POSE[2])
        self.store_z_label = QLabel("存储 Z 目标")
        self.yaw, self.out = self.spin(-180.01, 180, -180.01), self.spin(-0.01, 200, -0.01)
        for field in (self.yaw, self.out):
            field.setSpecialValueText("未设置")
        self.view = QPushButton("到观察位")
        self.save_view = QPushButton("保存观察位")
        self.save_view.setToolTip("保存观察位的伸出量、Z 和亮度")
        self.mark_slots = QPushButton("标记观察三点")
        self.wait_turn = QPushButton("等转动后到当前点")
        self.go_wait = QPushButton("到等待位")
        self.go = QPushButton("到抓取位")
        self.go_wait.setToolTip("按当前填写的云台角、伸出量和等待 Z 移动")
        self.capture = QPushButton("读取当前位置")
        self.save = QPushButton("保存点位")
        self.grab, self.store = QPushButton("抓取"), QPushButton("入仓")
        self.full_cycle = QPushButton("全流程")
        self.full_cycle.setToolTip("观察一次，按转向预测各件的等待点，自动抓取和入仓")
        self.dry_run = QPushButton("只试等料")
        self.dry_run.setToolTip("到观察位判方向，移动到预测点并显示停稳状态")
        self.open_claw, self.close_claw, self.stop = QPushButton("张开夹爪"), QPushButton("合上夹爪"), QPushButton("停止")

        layout = QFormLayout(self)
        layout.setContentsMargins(2, 4, 2, 4)
        layout.setVerticalSpacing(4)
        observation_actions = QHBoxLayout()
        for button in (self.view, self.save_view, self.mark_slots):
            observation_actions.addWidget(button)
        layout.addRow(observation_actions)
        cycle_actions = QHBoxLayout()
        for button in (self.dry_run, self.full_cycle, self.stop):
            cycle_actions.addWidget(button)
        layout.addRow(cycle_actions)
        layout.addRow(self.message)
        layout.addRow(self.point_status)
        layout.addRow(self.pose_text)
        layout.addRow("抓取顺序", sequence_row)
        layout.addRow(self.task_text, self.restart)
        layout.addRow(self.still_text)
        layout.addRow(self.plan_text)
        layout.addRow(self.cycle_text)
        self.cycle_text.hide()
        layout.addRow("观察位 Z 目标", self.view_z)
        layout.addRow("观察位伸出", self.view_out)
        layout.addRow("观察位亮度", self.view_light)
        layout.addRow("等待 Z 目标", self.wait_z)
        layout.addRow("等待位亮度", self.wait_light)
        layout.addRow("抓取 Z 目标", self.grab_z)
        layout.addRow("抓后抬升 Z", self.lift_z)
        layout.addRow("当前点位", self.current_point)
        layout.addRow("入仓后去", self.next_point)
        layout.addRow("云台 °", self.yaw)
        layout.addRow("伸出 mm", self.out)
        layout.addRow(self.store_z_label, self.store_z)
        point_actions = QHBoxLayout()
        point_actions.addWidget(self.go_wait)
        point_actions.addWidget(self.go)
        point_actions.addWidget(self.save)
        layout.addRow(point_actions)
        buttons = QGridLayout()
        for row, pair in enumerate((
            (self.open_claw, self.close_claw), (self.wait_turn, self.capture),
            (self.grab, self.store),
        )):
            for col, button in enumerate(pair):
                buttons.addWidget(button, row, col)
        layout.addRow(buttons)
        self.view_z.setSuffix(" mm")
        self.view_out.setSuffix(" mm")
        self.wait_z.setSuffix(" mm")
        self.wait_z.setToolTip("转盘转动时，到取料点后保持的下降量。数值越小，夹爪越高。")
        self.grab_z.setSuffix(" mm")
        self.lift_z.setSuffix(" mm")
        self.lift_z.setToolTip("抓后抬到的 Z 坐标，从最高点向下量，0 mm 为最高点。")
        self.store_z.setSuffix(" mm")
        self.grab_z.setToolTip("从最高点向下量。手动试走或点抓取时使用。")
        self.current_point.currentTextChanged.connect(self.select_point)
        self.next_point.currentTextChanged.connect(lambda: self.refresh_controls())
        for choice in self.sequence:
            choice.currentIndexChanged.connect(self.restart_sequence)
        self.restart.clicked.connect(self.restart_sequence)
        for field in (self.yaw, self.out, self.wait_z, self.grab_z):
            field.valueChanged.connect(self.position_edited)
        for field in (self.view_z, self.view_out):
            field.valueChanged.connect(self.view_pose_edited)

        self.view.clicked.connect(self.go_to_view)
        self.save_view.clicked.connect(self.save_observation_pose)
        self.mark_slots.clicked.connect(self.start_marking_slots)
        self.wait_turn.clicked.connect(self.wait_for_turn)
        self.go_wait.clicked.connect(self.go_to_wait)
        self.go.clicked.connect(self.go_to_point)
        self.capture.clicked.connect(self.capture_xy)
        self.save.clicked.connect(self.save_point)
        self.grab.clicked.connect(self.grab_piece)
        self.store.clicked.connect(self.store_piece)
        self.full_cycle.clicked.connect(lambda: self.start_full_cycle())
        self.dry_run.clicked.connect(lambda: self.start_full_cycle(plan_only=True))
        self.open_claw.clicked.connect(lambda: self.command(SETUP_CLAW_OPEN))
        self.close_claw.clicked.connect(lambda: self.command(SETUP_CLAW_CLOSE))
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
                if key in POINTS and -180 <= yaw <= 180 and 0 <= out <= 200:
                    self.points[key] = (yaw, out)
            self.view_z.setValue(saved["view_z"])
            self.view_out.setValue(saved.get("view_out", self.view_out.value()))
            self.wait_z.setValue(saved.get("wait_z", self.wait_z.value()))
            self.view_light.setValue(saved.get("view_light", self.view_light.value()))
            self.wait_light.setValue(saved.get("wait_light", self.wait_light.value()))
            self.grab_z.setValue(saved["grab_z"])
            self.lift_z.setValue(saved.get("lift_z", self.lift_z.value()))
            yaw, out, down = saved.get("store_point", DEFAULT_STORE_POSE)
            if -180 <= yaw <= 180 and 0 <= out <= 200 and 0 <= down <= 171.87:
                self.store_point = (yaw, out, down)
            if saved.get("observation_size") == list(self.frame_size):
                self.observation_roi = self.valid_roi(saved.get("observation_roi"))
                self.observation_anchors = self.read_image_points(saved.get("observation_anchors", {}))
            if TurntablePlan.valid_anchors(self.observation_anchors):
                self.plan_text.setText("观察三点已保存")
        except (OSError, AttributeError, KeyError, TypeError, ValueError):
            self.message.setText("无法读取已保存的抓取点位")

    def valid_roi(self, roi):
        width, height = self.frame_size
        if isinstance(roi, (list, tuple)) and len(roi) == 4 and all(type(value) is int for value in roi):
            x0, y0, x1, y1 = roi
            if 0 <= x0 < x1 <= width and 0 <= y0 < y1 <= height:
                return tuple(roi)
        return None

    def read_image_points(self, points):
        width, height = self.frame_size
        return {name: tuple(point) for name, point in points.items()
                if name in POINTS and isinstance(point, (list, tuple)) and len(point) == 2
                and all(type(value) is int for value in point)
                and 0 <= point[0] < width and 0 <= point[1] < height}

    def start_marking_slots(self):
        if not self.at_view:
            self.message.setText("先到观察位，等转盘停下后再标记")
            return
        self.marked_slots.clear()
        self.marking = True
        self.message.setText("在原图依次点下、左、右三处停稳物料的中心")
        self.refresh_controls()

    def mark_image_point(self, point):
        if not self.marking:
            return
        name = POINTS[len(self.marked_slots)]
        self.marked_slots[name] = point
        if len(self.marked_slots) < len(POINTS):
            self.message.setText(f"已点{name}位 · 接着点{POINTS[len(self.marked_slots)]}位")
            return
        if not TurntablePlan.valid_anchors(self.marked_slots):
            self.marked_slots.clear()
            self.message.setText("请重新依次点三个分开的中心：下、左、右")
            return
        if self.save_config(self.points, self.observation_roi, anchors=self.marked_slots):
            self.observation_anchors = self.marked_slots.copy()
            self.plan_text.setText("观察三点已保存")
            self.message.setText("已保存下／左／右观察点")
        self.marking = False
        self.refresh_controls()

    def cancel_marking(self):
        if self.marking:
            self.marking = False
            self.message.setText("已取消标点")
            self.refresh_controls()

    def save_observation_pose(self):
        if self.save_config(self.points, self.observation_roi):
            self.message.setText("已保存观察位的伸出量、Z 和亮度")

    def save_point(self):
        if not self.point_xy_is_set():
            return
        key = self.current_point.currentText()
        points, store_point = self.points.copy(), self.store_point
        if key == STORE_POINT:
            store_point = self.yaw.value(), self.out.value(), self.store_z.value()
        else:
            points[key] = self.yaw.value(), self.out.value()
        if self.save_config(points, self.observation_roi, store_point):
            self.points = points
            self.store_point = store_point
            self.message.setText(f"{key}点已保存")
            self.refresh_controls()

    def set_recognition_roi(self, roi):
        if self.save_config(self.points, roi):
            self.observation_roi = roi
            self.turn_origins.clear()
            self.reset_samples()
            self.message.setText("识别区已保存" if roi is not None else "已恢复全图识别")

    def save_config(self, points, roi, store_point=None, *, anchors=None):
        try:
            self.point_file.parent.mkdir(parents=True, exist_ok=True)
            pending = self.point_file.with_suffix(".tmp")
            pending.write_text(json.dumps({
                "points": points, "view_z": self.view_z.value(), "grab_z": self.grab_z.value(),
                "view_out": self.view_out.value(),
                "wait_z": self.wait_z.value(),
                "lift_z": self.lift_z.value(),
                "store_point": self.store_point if store_point is None else store_point,
                "view_light": self.view_light.value(), "wait_light": self.wait_light.value(),
                "observation_roi": roi, "observation_size": self.frame_size,
                "observation_anchors": self.observation_anchors if anchors is None else anchors,
            }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            pending.replace(self.point_file)
        except OSError as exc:
            self.message.setText(f"保存失败 · {exc}")
            return False
        return True

    def select_point(self, *_):
        key = self.current_point.currentText()
        if key == STORE_POINT:
            yaw, out, down = self.store_point
            self.store_z.setValue(down)
        elif key in self.points:
            yaw, out = self.points[key]
        else:
            yaw, out = self.yaw.minimum(), self.out.minimum()
            self.message.setText(f"{key}点还未设置 · 填入云台角和伸出量")
        self.yaw.setValue(yaw)
        self.out.setValue(out)
        self.store_z.setVisible(key == STORE_POINT)
        self.store_z_label.setVisible(key == STORE_POINT)
        self.go.setText("到存储位" if key == STORE_POINT else "到抓取位")
        self.position_edited()

    def position_edited(self, *_):
        self.at_point = False
        self.reset_samples()
        self.refresh_controls()

    def view_pose_edited(self, *_):
        self.at_view = False
        self.observation_anchors.clear()
        self.plan_text.setText("观察位已调整 · 请重新标记下／左／右")
        self.refresh_controls()

    def capture_xy(self):
        if self.pose is None:
            self.message.setText("还没有实测位置，可直接填写云台角和伸出量")
            return
        self.yaw.setValue(self.pose[0])
        self.out.setValue(self.pose[1])
        if self.current_point.currentText() == STORE_POINT:
            self.store_z.setValue(self.pose[2])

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
        self.last_still_sample = None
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

    def wait_pose(self):
        return self.yaw.value(), self.out.value(), self.wait_z.value()

    def go_to_view(self):
        out = self.view_out.value()
        if out == DEFAULT_VIEW_OUT_MM:
            self.command(SETUP_FIXED_VIEW, (0, 0, self.view_z.value()))
        else:
            self.command(SETUP_FIXED_VIEW_CUSTOM, (0, out, self.view_z.value()))

    def go_to_point(self):
        if self.current_point.currentText() == STORE_POINT:
            self.command(SETUP_FIXED_STORE_PREVIEW, (self.yaw.value(), self.out.value(), self.store_z.value()))
        else:
            self.command(SETUP_FIXED_POINT, self.target_pose(), point_stage="抓取位")

    def go_to_wait(self):
        self.command(SETUP_FIXED_POINT, self.wait_pose(), point_stage="等待位")

    def grab_piece(self):
        if self.lift_z.value() > self.grab_z.value():
            self.message.setText("抓后抬升 Z 不能大于抓取 Z")
            return
        self.command(SETUP_FIXED_GRAB, self.target_pose(), lift_height=self.lift_z.value())

    def start_full_cycle(self, *, plan_only=False):
        if not self.ready or self.loaded or not self.claw_open:
            self.message.setText("全流程需要 32 就绪、空爪张开")
            return
        if self.task_index >= len(self.selected_colors()):
            self.message.setText("本轮已完成 · 清空车载托盘后点「从第一件开始」")
            return
        if len(set(self.selected_colors())) != len(self.selected_colors()):
            self.message.setText("抓取顺序请选不同颜色")
            return
        if any(name not in self.points for name in POINTS):
            self.message.setText("先保存下／左／右三个机械臂点位")
            return
        if not TurntablePlan.valid_anchors(self.observation_anchors):
            self.message.setText("先到观察位，点「标记观察三点」保存画面上的下／左／右")
            return
        if max(self.wait_z.value(), self.lift_z.value()) >= self.grab_z.value():
            self.message.setText("等待 Z 和抓后抬升 Z 都应小于抓取 Z")
            return
        self.plan_only = plan_only
        self.auto_running = True
        self.plan = TurntablePlan(self.observation_anchors)
        self.planned_point = None
        self.grab_started = None
        self.wait_started = None
        self.cycle_text.clear()
        self.cycle_text.hide()
        self.show_plan()
        self.go_to_view()

    def show_plan(self):
        slots = " · ".join(f"{point} {COLORS.get(self.plan.colors.get(point), '—')}" for point in POINTS)
        direction = {1: "顺时针", -1: "逆时针"}.get(self.plan.direction, "待判断")
        next_point = f" · 等料点 {self.planned_point}" if self.planned_point else ""
        colors = self.selected_colors()
        if self.planned_point and self.task_index + 1 < len(colors):
            next_point += f" · 下件预计 {self.plan.next_point(colors[self.task_index + 1])}"
        self.plan_text.setText(f"{slots} · {direction}{next_point}")

    def observe_turntable(self, centers):
        colors = self.selected_colors()
        self.plan.observe(centers, set(colors[self.task_index:]))
        if not self.plan.direction:
            self.show_plan()
            if self.plan.colors:
                self.message.setText("已记录颜色点位 · 等转盘起转判方向")
            return
        self.planned_point = self.plan.next_point(colors[self.task_index])
        self.plan.advance()
        self.show_plan()
        if self.current_point.currentText() == self.planned_point:
            self.select_point()
        else:
            self.current_point.setCurrentText(self.planned_point)
        self.go_to_wait()

    def wait_for_auto_pick(self):
        self.wait_started = monotonic()
        color = self.selected_colors()[self.task_index]
        self.message.setText(f"在{self.planned_point}位等{COLORS[color]}色停稳")

    def point_xy_is_set(self):
        if self.yaw.value() < -180 or self.out.value() < 0:
            self.message.setText(f"先填写{self.current_point.currentText()}点的云台角和伸出量")
            return False
        return True

    def store_piece(self):
        colors = self.selected_colors()
        if self.auto_running:
            name = (self.plan.next_point(colors[self.task_index + 1])
                    if self.task_index + 1 < len(colors) else self.planned_point)
            self.cycle_text.setText(f"入仓换仓后去{name}位")
            self.cycle_text.show()
        else:
            name = self.next_point.currentText()
        if name not in self.points:
            self.message.setText("先保存「入仓后去」选中的点位")
            return
        yaw, out = self.points[name]
        if self.wait_z.value() >= self.grab_z.value():
            self.message.setText("等待 Z 要小于抓取 Z，给物料留出通过空间")
            return
        self.command(SETUP_FIXED_STORE, (yaw, out, self.wait_z.value()), next_name=name,
                     store_pose=self.store_point)

    def command(self, action, pose=(0, 0, 0), *, next_name=None, point_stage=None,
                lift_height=None, store_pose=None):
        if self.motion is not None:
            return
        if action in (SETUP_FIXED_POINT, SETUP_FIXED_GRAB, SETUP_FIXED_STORE_PREVIEW) and not self.point_xy_is_set():
            return
        if self.session is None:
            self.message.setText("启动 Qt 时加 --serial-port 才能发指令")
            return
        self.waiting_for_turn = False
        self.reset_samples()
        if action not in (SETUP_CLAW_OPEN, SETUP_CLAW_CLOSE):
            self.at_view = self.at_point = False
        sent_at = monotonic()
        request = self.session.setup_command(
            action, *(round(value * 100) for value in pose),
            lift_height=None if lift_height is None else round(lift_height * 100),
            store_pose=None if store_pose is None else tuple(round(value * 100) for value in store_pose),
        )
        self.motion = request, action, next_name, pose, sent_at, point_stage
        self.motion_accepted = False
        self.message.setText({
            SETUP_FIXED_POINT: f"前往{point_stage} · 云台 {pose[0]:.2f}° · 伸出 {pose[1]:.2f} mm · Z {pose[2]:.2f} mm",
            SETUP_FIXED_STORE_PREVIEW: f"前往存储位 · Z {pose[2]:.2f} mm · 保持夹爪",
            SETUP_FIXED_GRAB: f"抓取 · 下降到 Z {pose[2]:.2f} mm 后合爪",
        }.get(action, "等待 STM32 执行"))
        self.refresh_controls()

    def stop_motion(self):
        if self.marking:
            self.cancel_marking()
            return
        if self.session and not self.waiting_for_turn:
            self.session.setup_command(SETUP_STOP)
            self.ready = False
        self.motion = None
        self.auto_running = False
        self.waiting_for_turn = self.at_view = self.at_point = False
        self.reset_samples()
        self.message.setText("已取消等待或发出停止")
        self.refresh_controls()

    def deactivate(self):
        self.cancel_marking()
        if self.motion is not None or self.waiting_for_turn or self.auto_running:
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
                    if action not in (SETUP_CLAW_OPEN, SETUP_CLAW_CLOSE):
                        self.at_view = action in (SETUP_FIXED_VIEW, SETUP_FIXED_VIEW_CUSTOM)
                        self.at_point = action in (SETUP_FIXED_POINT, SETUP_FIXED_STORE)
                    if action == SETUP_FIXED_STORE:
                        self.current_point.setCurrentText(name)
                        self.yaw.setValue(pose[0])
                        self.out.setValue(pose[1])
                        self.at_point = True
                        if self.auto_running:
                            picked = self.selected_colors()[self.task_index]
                            self.plan.advance(picked)
                            self.planned_point = name if self.plan.colors else None
                            self.cycle_text.setText(f"下降到入仓换仓完成 {snapshot[0] - self.grab_started:.1f} s")
                        self.task_index = min(self.task_index + 1, len(self.selected_colors()))
                        self.show_target()
                        if self.auto_running:
                            self.show_plan()
                    self.message.setText({
                        SETUP_FIXED_VIEW: "观察位就绪",
                        SETUP_FIXED_VIEW_CUSTOM: "观察位就绪",
                        SETUP_FIXED_POINT: f"已到{point_stage} · Z {pose[2]:.2f} mm",
                        SETUP_FIXED_STORE_PREVIEW: f"已到存储位 · Z {pose[2]:.2f} mm · 保持夹爪",
                        SETUP_FIXED_GRAB: "已合爪并抬升 · 可点入仓",
                        SETUP_FIXED_STORE: f"已放料、换仓并到下一等待位 · Z {pose[2]:.2f} mm",
                        SETUP_CLAW_OPEN: "32 已执行张开夹爪",
                        SETUP_CLAW_CLOSE: "32 已执行合上夹爪",
                    }.get(action, "动作完成"))
                    if self.auto_running:
                        if self.at_view:
                            self.message.setText("观察位就绪 · 等剩余任务色停在标记点")
                            result = None
                        elif action == SETUP_FIXED_GRAB:
                            self.store_piece()
                        elif action == SETUP_FIXED_STORE and self.task_index >= len(self.selected_colors()):
                            self.auto_running = False
                            self.message.setText(f"全流程完成 · 已入仓 {self.task_index} 件")
                        elif action in (SETUP_FIXED_POINT, SETUP_FIXED_STORE):
                            self.wait_for_auto_pick()
                            result = None
                else:
                    self.auto_running = False
                    if action in (SETUP_CLAW_OPEN, SETUP_CLAW_CLOSE) and setup[1] == SETUP_FAULT:
                        detail = "STM32 夹爪舵机输出失败"
                    elif motion_error:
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
        if self.auto_running and self.motion is None and not self.ready:
            self.auto_running = False
            self.message.setText("32 未就绪 · 全流程已停止")
        self.observe(result or {})
        if self.auto_running and self.at_point and self.wait_started is not None:
            self.message.setText(self.wait_message(now - self.wait_started))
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
        planning = self.auto_running and self.at_view
        if (not (self.waiting_for_turn or self.at_point or planning) or not result.get("valid") or stamp is None
                or result.get("recognition_roi") != self.observation_roi):
            self.reset_samples()
            self.turn_origins.clear()
            if planning:
                self.plan.samples.clear()
                self.plan.last_vote = 0
            return
        if stamp <= self.after or (self.last_frame is not None and stamp <= self.last_frame):
            return
        self.last_frame = stamp
        by_color = {}
        for item in result["detections"]:
            center = tuple(item["center"])
            if all(isfinite(value) for value in center):
                by_color.setdefault(item["competition_id"], []).append(center)
        if planning:
            remaining = set(self.selected_colors()[self.task_index:])
            self.observe_turntable({color: points[0] for color, points in by_color.items()
                                    if color in remaining and len(points) == 1})
            return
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
            self.last_still_sample = None
        if (self.auto_running and self.last_still_sample is not None
                and stamp - self.last_still_sample < STILL_SAMPLE_INTERVAL_S):
            return
        self.centers.append(center)
        self.last_still_sample = stamp
        count = len(self.centers)
        self.still_text.setText(f"停稳 {count}/3 · 变化 {delta:.1f} px"
                                + (" · 已停稳" if count == 3 else ""))
        if count == 3 and self.auto_running:
            if self.plan_only:
                self.auto_running = False
                self.message.setText(f"只试等料完成 · {self.planned_point}位检测到目标色停稳")
                return
            self.grab_started = monotonic()
            self.grab_piece()

    def wait_message(self, elapsed):
        color = COLORS[self.selected_colors()[self.task_index]]
        return f"{self.planned_point}位等{color}色停稳 · 已等 {max(0, elapsed):.1f} s"

    def refresh_controls(self):
        idle = self.motion is None and not self.waiting_for_turn and not self.auto_running
        can_command = idle and not self.editing_roi and not self.marking
        at_store_selection = self.current_point.currentText() == STORE_POINT
        for widget in (self.view_z, self.view_out, self.grab_z, self.lift_z):
            widget.setEnabled(can_command and not self.loaded)
        for widget in (self.current_point, self.yaw, self.out, self.store_z):
            widget.setEnabled(can_command)
        self.wait_z.setEnabled(can_command)
        self.save.setEnabled(can_command)
        self.next_point.setEnabled(can_command)
        for choice in self.sequence:
            choice.setEnabled(can_command and not self.loaded)
        self.restart.setEnabled(can_command and not self.loaded and self.task_index > 0)
        self.view.setEnabled(can_command)
        self.save_view.setEnabled(can_command)
        self.mark_slots.setEnabled(can_command and self.at_view)
        self.wait_turn.setEnabled(can_command and not at_store_selection)
        self.go_wait.setEnabled(can_command and not at_store_selection)
        self.go.setEnabled(can_command and (at_store_selection or not self.loaded))
        self.go.setToolTip("按当前填写的云台角、伸出量和存储 Z 试走，保持夹爪" if at_store_selection else
                           "按当前填写的云台角、伸出量和抓取 Z 移动，夹爪保持张开")
        self.grab.setEnabled(can_command and not at_store_selection)
        self.grab.setToolTip("确认物料在夹爪内后手动抓取")
        self.store.setEnabled(can_command)
        self.full_cycle.setEnabled(can_command)
        self.dry_run.setEnabled(can_command)
        self.capture.setEnabled(can_command)
        self.open_claw.setEnabled(can_command)
        self.close_claw.setEnabled(can_command)
        self.stop.setEnabled(self.session is not None)
