"""点位测试串口封装；连接默认值与路径规划配置共用。"""

from __future__ import annotations

import math
from collections.abc import Callable

from point_targets import DEFAULT_BAUDRATE, DEFAULT_PORT


class PointTestSerialClient:
    """发送点位标定文本命令并接收下位机文本日志。"""

    def __init__(self, port: str = DEFAULT_PORT, baudrate: int = DEFAULT_BAUDRATE):
        self.port = port
        self.baudrate = baudrate
        self._serial = None
        self._rx_buffer = bytearray()
        self._line_callback: Callable[[str], None] | None = None

    @property
    def connected(self) -> bool:
        return self._serial is not None and bool(getattr(self._serial, "is_open", False))

    def set_line_callback(self, callback: Callable[[str], None] | None) -> None:
        self._line_callback = callback

    def open(self) -> None:
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError("需要安装 pyserial：python -m pip install pyserial") from exc
        self._serial = serial.Serial(self.port, self.baudrate, timeout=0)
        self._rx_buffer.clear()

    def close(self) -> None:
        if self._serial is not None:
            self._serial.close()
        self._serial = None
        self._rx_buffer.clear()

    def _write(self, command: str) -> None:
        if not self.connected:
            raise RuntimeError("串口尚未连接")
        self._serial.write((command + "\r\n").encode("ascii"))

    @staticmethod
    def _number(value: int | float, label: str) -> float:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{label}必须是数字")
        if not math.isfinite(float(value)):
            raise ValueError(f"{label}必须是有限数字")
        return float(value)

    def send_base(self, x_mm: int | float, y_mm: int | float, yaw_deg: int | float) -> None:
        x = self._number(x_mm, "X")
        y = self._number(y_mm, "Y")
        yaw = self._number(yaw_deg, "航向角")
        self._write(f"BASE,{x:g},{y:g},{yaw:g}")

    def send_go(self, x_mm: int | float, y_mm: int | float, yaw_deg: int | float) -> None:
        x = self._number(x_mm, "X")
        y = self._number(y_mm, "Y")
        yaw = self._number(yaw_deg, "航向角")
        self._write(f"AREA,ROUGH,2,GO,{x:g},{y:g},{yaw:g}")

    def send_area_waiting(
        self,
        area: str,
        point_mm: tuple[int | float, int | float],
        yaw_deg: int | float,
        ring: int = 2,
    ) -> None:
        """导航到区域等待位；粗加工/暂存/原料到位后由下位机自动 READY，二维码区只导航。"""
        area_name = str(area).upper()
        if area_name not in ("ROUGH", "STORAGE", "RAW", "QR"):
            raise ValueError("区域等待位只支持 ROUGH、STORAGE、RAW 或 QR")
        if area_name in ("RAW", "QR"):
            if ring != 0:
                raise ValueError("RAW/QR 等待位圆环编号必须为 0")
        elif ring not in (1, 2, 3):
            raise ValueError("圆环编号必须为 1..3")
        if not isinstance(point_mm, tuple) or len(point_mm) != 2:
            raise ValueError("等待位必须包含 X、Y 坐标")
        x = self._number(point_mm[0], "X")
        y = self._number(point_mm[1], "Y")
        yaw = self._number(yaw_deg, "航向角")
        operation = "GO" if area_name == "QR" else "GO_READY"
        self._write(f"AREA,{area_name},{ring},{operation},{x:g},{y:g},{yaw:g}")

    def send_pose(self) -> None:
        self._write("POSE?")

    def send_qr_task(self, task_text: str) -> None:
        if not isinstance(task_text, str) or not task_text.strip():
            raise ValueError("二维码任务不能为空")
        task = task_text.strip()
        if any(char in task for char in "\r\n"):
            raise ValueError("二维码任务不能包含换行")
        task.encode("ascii")
        self._write(task)

    def send_ready(self) -> None:
        self._write("AREA,ROUGH,2,READY")

    def send_do(self, area: str = "ROUGH", ring: int = 2, batch: int = 1) -> None:
        """执行最近选择区域的 DO 动作（默认保持粗加工圆环 2 的兼容行为）。"""
        area_name = str(area).upper()
        if area_name not in ("ROUGH", "STORAGE"):
            raise ValueError("DO 区域只支持 ROUGH 或 STORAGE")
        if ring not in (1, 2, 3):
            raise ValueError("圆环编号必须为 1..3")
        if batch not in (1, 2):
            raise ValueError("批次编号必须为 1..2")
        self._write(f"AREA,{area_name},{ring},DO,{batch}")

    def poll(self) -> None:
        if not self.connected:
            return
        waiting = int(getattr(self._serial, "in_waiting", 0))
        if waiting:
            self._rx_buffer.extend(self._serial.read(waiting))
        while b"\n" in self._rx_buffer:
            raw, _, remainder = self._rx_buffer.partition(b"\n")
            self._rx_buffer = bytearray(remainder)
            line = raw.rstrip(b"\r").decode("utf-8", errors="replace")
            if self._line_callback is not None and line:
                self._line_callback(line)
