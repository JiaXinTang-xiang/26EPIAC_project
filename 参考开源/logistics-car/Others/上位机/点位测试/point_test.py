"""无地图点位标定上位机。双击“启动点位测试.bat”运行。"""

from __future__ import annotations

import json
import tkinter as tk
from tkinter import messagebox, ttk
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from point_targets import (
    AREA_WAITING_POINTS, DEFAULT_BAUDRATE, DEFAULT_PORT, NAVIGATION_POINTS,
)
from serial_client import PointTestSerialClient
from calibration import (
    Pose2D,
    evaluate_validation_point,
    fit_rigid_transform,
    parse_pose_line,
)


class PointTestApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("小车点位测试")
        self.root.geometry("1000x1050")
        self.root.minsize(840, 850)
        self.client: PointTestSerialClient | None = None
        self.calibration_order = ("CENTER", "LEFT_TURN", "RIGHT_TURN")
        self.calibration_index: int | None = None
        self.calibration_pose_pending = False
        self.calibration_observed: dict[str, Pose2D] = {}
        self.calibration_actual_vars: dict[str, tuple[tk.StringVar, tk.StringVar, tk.StringVar]] = {}
        self.calibration_observed_vars: dict[str, tk.StringVar] = {}
        self.validation_pose_pending = False

        self.port_var = tk.StringVar(value=DEFAULT_PORT)
        self.baud_var = tk.StringVar(value=str(DEFAULT_BAUDRATE))
        self.qr_var = tk.StringVar(value="356+123+563+213")
        # DO 默认沿用粗加工圆环 2；点击区域等待位成功后切换到对应区域。
        self.selected_area = "ROUGH"
        self.selected_ring = 2
        self.selected_batch = 1
        default_point, default_yaw, _ = AREA_WAITING_POINTS["ROUGH"]
        self.x_var = tk.StringVar(value=f"{default_point[0]:g}")
        self.y_var = tk.StringVar(value=f"{default_point[1]:g}")
        self.yaw_var = tk.StringVar(value=f"{default_yaw:g}")
        self.status_var = tk.StringVar(value="未连接")
        self._build_widgets()

    def _build_widgets(self) -> None:
        connection = ttk.LabelFrame(self.root, text="串口", padding=8)
        connection.pack(fill=tk.X, padx=10, pady=(10, 5))
        ttk.Label(connection, text="端口").pack(side=tk.LEFT)
        ttk.Entry(connection, textvariable=self.port_var, width=10).pack(side=tk.LEFT, padx=5)
        ttk.Label(connection, text="波特率").pack(side=tk.LEFT)
        ttk.Entry(connection, textvariable=self.baud_var, width=10).pack(side=tk.LEFT, padx=5)
        ttk.Button(connection, text="连接", command=self._connect).pack(side=tk.LEFT, padx=4)
        ttk.Button(connection, text="断开", command=self._disconnect).pack(side=tk.LEFT, padx=4)
        ttk.Label(connection, textvariable=self.status_var).pack(side=tk.LEFT, padx=12)

        start = ttk.LabelFrame(self.root, text="起点坐标校准（发送 BASE，不替代下位机屏幕起点选择）", padding=8)
        start.pack(fill=tk.X, padx=10, pady=5)
        ttk.Button(start, text="起点1 BASE (2235,170,180)", command=lambda: self._base(2235, 170, 180)).pack(side=tk.LEFT, padx=4)
        ttk.Button(start, text="起点2 BASE (165,170,0)", command=lambda: self._base(165, 170, 0)).pack(side=tk.LEFT, padx=4)

        task = ttk.LabelFrame(self.root, text="调试任务", padding=8)
        task.pack(fill=tk.X, padx=10, pady=5)
        ttk.Label(task, text="二维码任务").pack(side=tk.LEFT)
        ttk.Entry(task, textvariable=self.qr_var, width=28).pack(side=tk.LEFT, padx=6)
        ttk.Button(task, text="发送任务", command=self._send_qr).pack(side=tk.LEFT, padx=4)

        point = ttk.LabelFrame(self.root, text="点位输入（单位：mm，航向角：deg）", padding=8)
        point.pack(fill=tk.X, padx=10, pady=5)
        for label, variable in (("X", self.x_var), ("Y", self.y_var), ("航向角", self.yaw_var)):
            ttk.Label(point, text=label).pack(side=tk.LEFT, padx=(4, 2))
            ttk.Entry(point, textvariable=variable, width=11).pack(side=tk.LEFT, padx=(0, 8))
        ttk.Button(point, text="发送 GO", command=self._send_go).pack(side=tk.LEFT, padx=4)
        ttk.Button(point, text="读取 POSE?", command=self._send_pose).pack(side=tk.LEFT, padx=4)

        navigation = ttk.LabelFrame(self.root, text="通道基准点（只移动）", padding=8)
        navigation.pack(fill=tk.X, padx=10, pady=5)
        navigation_labels = {
            "CENTER": "中心点",
            "LEFT_TURN": "左上拐点",
            "RIGHT_TURN": "右上拐点",
        }
        for name, label in navigation_labels.items():
            point_mm, yaw_deg = NAVIGATION_POINTS[name]
            ttk.Button(
                navigation,
                text=f"{label} ({point_mm[0]:g},{point_mm[1]:g},{yaw_deg:g})",
                command=lambda point_mm=point_mm, yaw_deg=yaw_deg: self._send_named_go(
                    point_mm, yaw_deg
                ),
            ).pack(side=tk.LEFT, padx=4)

        waiting = ttk.LabelFrame(self.root, text="区域等待位（粗加工/暂存到位后自动 READY）", padding=8)
        waiting.pack(fill=tk.X, padx=10, pady=5)
        waiting_labels = {
            "ROUGH": "粗加工等待位",
            "STORAGE": "暂存等待位",
            "RAW": "原料区等待位（到位后自动 READY）",
            "QR": "二维码区等待位（只移动）",
        }
        for area, label in waiting_labels.items():
            point_mm, yaw_deg, ring = AREA_WAITING_POINTS[area]
            ttk.Button(
                waiting,
                text=f"{label} ({point_mm[0]:g},{point_mm[1]:g},{yaw_deg:g})",
                command=lambda area=area, point_mm=point_mm, yaw_deg=yaw_deg, ring=ring: self._send_waiting(
                    area, point_mm, yaw_deg, ring
                ),
            ).pack(side=tk.LEFT, padx=4)

        calibration = ttk.LabelFrame(self.root, text="全场三点标定（中心点→左上拐点→右上拐点）", padding=8)
        calibration.pack(fill=tk.X, padx=10, pady=5)
        self.calibration_status_var = tk.StringVar(value="未开始")
        ttk.Label(calibration, textvariable=self.calibration_status_var).grid(
            row=0, column=0, columnspan=7, sticky=tk.W, padx=4, pady=(0, 5)
        )
        ttk.Button(calibration, text="开始三点标定", command=self._start_calibration).grid(
            row=1, column=0, padx=4, pady=2, sticky=tk.W
        )
        ttk.Button(calibration, text="采集当前 POSE?", command=self._capture_calibration_pose).grid(
            row=1, column=1, padx=4, pady=2, sticky=tk.W
        )
        ttk.Button(calibration, text="计算校正", command=self._calculate_calibration).grid(
            row=1, column=2, padx=4, pady=2, sticky=tk.W
        )
        ttk.Button(calibration, text="保存校正 JSON", command=self._save_calibration).grid(
            row=1, column=3, padx=4, pady=2, sticky=tk.W
        )
        for column, heading in enumerate(("点位", "系统 POSE", "实测 X", "实测 Y", "实测航向", "")):
            ttk.Label(calibration, text=heading).grid(
                row=2, column=column, padx=4, pady=2, sticky=tk.W
            )
        for row, name in enumerate(self.calibration_order, start=3):
            point_mm, yaw_deg = NAVIGATION_POINTS[name]
            observed_var = tk.StringVar(value="未采集")
            actual_vars = (
                tk.StringVar(value=f"{point_mm[0]:g}"),
                tk.StringVar(value=f"{point_mm[1]:g}"),
                tk.StringVar(value=f"{yaw_deg:g}"),
            )
            self.calibration_observed_vars[name] = observed_var
            self.calibration_actual_vars[name] = actual_vars
            ttk.Label(calibration, text=name).grid(row=row, column=0, padx=4, pady=2, sticky=tk.W)
            ttk.Label(calibration, textvariable=observed_var, width=27).grid(
                row=row, column=1, padx=4, pady=2, sticky=tk.W
            )
            for column, variable in enumerate(actual_vars, start=2):
                ttk.Entry(calibration, textvariable=variable, width=11).grid(
                    row=row, column=column, padx=3, pady=2, sticky=tk.W
                )
        self.calibration_result_var = tk.StringVar(value="尚未计算校正")
        ttk.Label(calibration, textvariable=self.calibration_result_var).grid(
            row=6, column=0, columnspan=7, sticky=tk.W, padx=4, pady=(5, 0)
        )

        validation = ttk.LabelFrame(self.root, text="第四点独立验证（不参与三点计算）", padding=8)
        validation.pack(fill=tk.X, padx=10, pady=5)
        self.validation_x_var = tk.StringVar(value="2050")
        self.validation_y_var = tk.StringVar(value="1185")
        self.validation_yaw_var = tk.StringVar(value="90")
        self.validation_status_var = tk.StringVar(value="请输入未参与标定的地图点")
        self.validation_result_var = tk.StringVar(value="尚未读取验证 POSE")
        ttk.Label(validation, text="地图 X").grid(row=0, column=0, padx=4, pady=2)
        ttk.Entry(validation, textvariable=self.validation_x_var, width=10).grid(
            row=0, column=1, padx=3, pady=2
        )
        ttk.Label(validation, text="地图 Y").grid(row=0, column=2, padx=4, pady=2)
        ttk.Entry(validation, textvariable=self.validation_y_var, width=10).grid(
            row=0, column=3, padx=3, pady=2
        )
        ttk.Label(validation, text="地图航向").grid(row=0, column=4, padx=4, pady=2)
        ttk.Entry(validation, textvariable=self.validation_yaw_var, width=10).grid(
            row=0, column=5, padx=3, pady=2
        )
        ttk.Button(validation, text="前往验证点", command=self._send_validation_go).grid(
            row=0, column=6, padx=4, pady=2
        )
        ttk.Button(validation, text="读取验证 POSE?", command=self._capture_validation_pose).grid(
            row=0, column=7, padx=4, pady=2
        )
        ttk.Label(validation, textvariable=self.validation_status_var).grid(
            row=1, column=0, columnspan=8, sticky=tk.W, padx=4, pady=(4, 0)
        )
        ttk.Label(validation, textvariable=self.validation_result_var).grid(
            row=2, column=0, columnspan=8, sticky=tk.W, padx=4, pady=(2, 0)
        )

        actions = ttk.LabelFrame(self.root, text="粗加工圆环2调试动作", padding=8)
        actions.pack(fill=tk.X, padx=10, pady=5)
        ttk.Button(actions, text="DO 执行第一批", command=self._send_do).pack(side=tk.LEFT, padx=4)
        ttk.Button(actions, text="清空日志", command=self._clear_log).pack(side=tk.RIGHT, padx=4)

        log_frame = ttk.LabelFrame(self.root, text="下位机日志", padding=5)
        log_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=(5, 10))
        self.log = tk.Text(log_frame, height=18, state=tk.DISABLED, wrap=tk.NONE)
        self.log.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar = ttk.Scrollbar(log_frame, orient=tk.VERTICAL, command=self.log.yview)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        self.log.configure(yscrollcommand=scrollbar.set)

    def _connect(self) -> None:
        try:
            self.client = PointTestSerialClient(self.port_var.get(), int(self.baud_var.get()))
            self.client.set_line_callback(self._append_log)
            self.client.open()
            self.status_var.set(f"已连接 {self.port_var.get()}")
            self._poll()
        except (ValueError, RuntimeError, OSError) as exc:
            self.client = None
            messagebox.showerror("串口连接失败", str(exc))
            self.status_var.set("连接失败")

    def _disconnect(self) -> None:
        if self.client is not None:
            self.client.close()
        self.client = None
        self.status_var.set("未连接")

    def _require_client(self) -> PointTestSerialClient | None:
        if self.client is None or not self.client.connected:
            messagebox.showwarning("未连接", "请先连接串口")
            return None
        return self.client

    def _numbers(self) -> tuple[float, float, float] | None:
        try:
            return float(self.x_var.get()), float(self.y_var.get()), float(self.yaw_var.get())
        except ValueError:
            messagebox.showerror("输入错误", "X、Y、航向角必须是数字")
            return None

    def _set_point_fields(
        self,
        point_mm: tuple[float, float],
        yaw_deg: float,
    ) -> None:
        """将按钮对应的目标同步到可编辑坐标框，便于随后直接微调。"""
        self.x_var.set(f"{point_mm[0]:g}")
        self.y_var.set(f"{point_mm[1]:g}")
        self.yaw_var.set(f"{yaw_deg:g}")

    def _set_pose_fields(self, pose: Pose2D) -> None:
        """将下位机返回的 POSE 自动回填到主坐标输入框，便于继续微调。"""
        self.x_var.set(f"{pose.x_mm:g}")
        self.y_var.set(f"{pose.y_mm:g}")
        self.yaw_var.set(f"{pose.yaw_deg:g}")

    def _base(self, x: int, y: int, yaw: int) -> None:
        client = self._require_client()
        if client is None:
            return
        try:
            client.send_base(x, y, yaw)
        except (RuntimeError, ValueError) as exc:
            messagebox.showerror("发送失败", str(exc))

    def _send_qr(self) -> None:
        client = self._require_client()
        if client is None:
            return
        try:
            client.send_qr_task(self.qr_var.get())
        except (RuntimeError, ValueError, UnicodeEncodeError) as exc:
            messagebox.showerror("发送失败", str(exc))

    def _send_go(self) -> None:
        client = self._require_client()
        values = self._numbers()
        if client is None or values is None:
            return
        try:
            client.send_go(*values)
        except (RuntimeError, ValueError) as exc:
            messagebox.showerror("发送失败", str(exc))

    def _send_named_go(self, point_mm: tuple[float, float], yaw_deg: float) -> None:
        self._set_point_fields(point_mm, yaw_deg)
        client = self._require_client()
        if client is None:
            return
        try:
            client.send_go(point_mm[0], point_mm[1], yaw_deg)
        except (RuntimeError, ValueError) as exc:
            messagebox.showerror("发送失败", str(exc))

    def _send_waiting(
        self,
        area: str,
        point_mm: tuple[float, float],
        yaw_deg: float,
        ring: int,
    ) -> None:
        self._set_point_fields(point_mm, yaw_deg)
        client = self._require_client()
        if client is None:
            return
        try:
            client.send_area_waiting(area, point_mm, yaw_deg, ring)
            # RAW/QR 目前没有对应 DO 调试动作，保留上一次可执行区域供 DO 使用。
            if area in ("ROUGH", "STORAGE"):
                self.selected_area = area
                self.selected_ring = ring
        except (RuntimeError, ValueError) as exc:
            messagebox.showerror("发送失败", str(exc))

    def _send_pose(self) -> None:
        client = self._require_client()
        if client is not None:
            client.send_pose()

    def _validation_expected_pose(self) -> Pose2D:
        try:
            return Pose2D(
                float(self.validation_x_var.get()),
                float(self.validation_y_var.get()),
                float(self.validation_yaw_var.get()),
            )
        except ValueError as exc:
            raise ValueError("验证点坐标和航向必须是数字") from exc

    def _send_validation_go(self) -> None:
        client = self._require_client()
        if client is None:
            return
        try:
            expected = self._validation_expected_pose()
            self.validation_expected_pose = expected
            self._set_point_fields((expected.x_mm, expected.y_mm), expected.yaw_deg)
            client.send_go(expected.x_mm, expected.y_mm, expected.yaw_deg)
            self.validation_status_var.set("正在前往验证点；到位稳定后点击“读取验证 POSE?”")
        except (RuntimeError, ValueError) as exc:
            messagebox.showerror("发送失败", str(exc))

    def _capture_validation_pose(self) -> None:
        client = self._require_client()
        if client is None:
            return
        if not hasattr(self, "calibration_result"):
            messagebox.showwarning("尚未计算校正", "请先完成三点标定并点击“计算校正”")
            return
        try:
            self.validation_expected_pose = self._validation_expected_pose()
        except ValueError as exc:
            messagebox.showerror("输入错误", str(exc))
            return
        if self.validation_pose_pending:
            return
        self.validation_pose_pending = True
        self.validation_status_var.set("等待下位机返回验证点 POSE...")
        client.send_pose()

    def _handle_validation_pose(self, pose: Pose2D) -> None:
        if not self.validation_pose_pending:
            return
        expected = getattr(self, "validation_expected_pose", None)
        transform = getattr(self, "calibration_result", None)
        if expected is None or transform is None:
            self.validation_pose_pending = False
            return
        result = evaluate_validation_point(transform, expected, pose)
        self.validation_pose_pending = False
        self.validation_result_var.set(
            f"校正后坐标 ({result.corrected_pose.x_mm:.1f}, "
            f"{result.corrected_pose.y_mm:.1f})，位置误差 "
            f"{result.position_error_mm:.1f} mm（ΔX {result.error_x_mm:+.1f}，"
            f"ΔY {result.error_y_mm:+.1f}），航向误差 {result.yaw_error_deg:+.2f}°"
        )
        self.validation_status_var.set("第四点验证完成；该结果未自动修改正式路线")

    def _start_calibration(self) -> None:
        client = self._require_client()
        if client is None:
            return
        self.calibration_index = 0
        self.calibration_pose_pending = False
        self.calibration_observed.clear()
        for name in self.calibration_order:
            self.calibration_observed_vars[name].set("未采集")
        self.calibration_result_var.set("尚未计算校正")
        self._navigate_calibration_point()

    def _navigate_calibration_point(self) -> None:
        if self.calibration_index is None:
            return
        name = self.calibration_order[self.calibration_index]
        point_mm, yaw_deg = NAVIGATION_POINTS[name]
        self.calibration_status_var.set(
            f"正在前往 {name}；到位停车后点击“采集当前 POSE?”"
        )
        self._send_named_go(point_mm, yaw_deg)

    def _capture_calibration_pose(self) -> None:
        client = self._require_client()
        if client is None or self.calibration_index is None:
            if self.calibration_index is None:
                messagebox.showwarning("未开始标定", "请先点击“开始三点标定”")
            return
        if self.calibration_pose_pending:
            return
        self.calibration_pose_pending = True
        self.calibration_status_var.set("等待下位机返回当前 POSE...")
        client.send_pose()

    def _handle_calibration_pose(self, pose: Pose2D) -> None:
        if self.calibration_index is None or not self.calibration_pose_pending:
            return
        name = self.calibration_order[self.calibration_index]
        self.calibration_observed[name] = pose
        self.calibration_observed_vars[name].set(
            f"{pose.x_mm:g}, {pose.y_mm:g}, {pose.yaw_deg:g}"
        )
        self.calibration_pose_pending = False
        if self.calibration_index + 1 < len(self.calibration_order):
            self.calibration_index += 1
            self._navigate_calibration_point()
        else:
            self.calibration_index = None
            self.calibration_status_var.set(
                "三个点已采集；可修改实测坐标后点击“计算校正”"
            )

    def _calibration_actual_poses(self) -> tuple[Pose2D, ...]:
        poses = []
        for name in self.calibration_order:
            variables = self.calibration_actual_vars[name]
            try:
                values = tuple(float(variable.get()) for variable in variables)
            except ValueError as exc:
                raise ValueError(f"{name} 的实测坐标必须是数字") from exc
            poses.append(Pose2D(*values))
        return tuple(poses)

    def _calculate_calibration(self) -> None:
        if len(self.calibration_observed) != len(self.calibration_order):
            messagebox.showwarning("标定未完成", "请先采集三个基准点的 POSE")
            return
        try:
            map_poses = self._calibration_actual_poses()
            observed_poses = tuple(self.calibration_observed[name] for name in self.calibration_order)
            result = fit_rigid_transform(map_poses, observed_poses)
        except ValueError as exc:
            messagebox.showerror("标定计算失败", str(exc))
            return
        self.calibration_result_var.set(
            f"校正：X {result.translation_x_mm:+.1f} mm，"
            f"Y {result.translation_y_mm:+.1f} mm，"
            f"航向 {result.yaw_offset_deg:+.2f}°，"
            f"最大残差 {result.max_residual_mm:.1f} mm"
        )
        self.calibration_result = result

    def _save_calibration(self) -> None:
        result = getattr(self, "calibration_result", None)
        if result is None:
            self._calculate_calibration()
            result = getattr(self, "calibration_result", None)
        if result is None:
            return
        payload = {
            "version": 1,
            "points": list(self.calibration_order),
            "observed": {
                name: self.calibration_observed[name].__dict__
                for name in self.calibration_order
            },
            "transform": {
                "translation_x_mm": result.translation_x_mm,
                "translation_y_mm": result.translation_y_mm,
                "yaw_offset_deg": result.yaw_offset_deg,
                "max_residual_mm": result.max_residual_mm,
            },
        }
        path = Path(__file__).resolve().parent / "point_calibration.json"
        path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        self.calibration_status_var.set(f"已保存：{path.name}（暂不自动修改正式路线）")

    def _send_do(self) -> None:
        client = self._require_client()
        if client is not None:
            try:
                client.send_do(
                    self.selected_area,
                    self.selected_ring,
                    self.selected_batch,
                )
            except (RuntimeError, ValueError) as exc:
                messagebox.showerror("发送失败", str(exc))

    def _append_log(self, line: str) -> None:
        pose = parse_pose_line(line)
        if pose is not None:
            self._set_pose_fields(pose)
            self._handle_validation_pose(pose)
            self._handle_calibration_pose(pose)
        self.log.configure(state=tk.NORMAL)
        self.log.insert(tk.END, line + "\n")
        self.log.see(tk.END)
        self.log.configure(state=tk.DISABLED)

    def _clear_log(self) -> None:
        self.log.configure(state=tk.NORMAL)
        self.log.delete("1.0", tk.END)
        self.log.configure(state=tk.DISABLED)

    def _poll(self) -> None:
        if self.client is not None and self.client.connected:
            self.client.poll()
            self.root.after(50, self._poll)


def main() -> None:
    root = tk.Tk()
    PointTestApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
