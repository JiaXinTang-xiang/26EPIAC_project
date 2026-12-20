"""USB 相机后台采集，始终只保留最新帧，不在推理后积压队列。"""

from dataclasses import dataclass
import subprocess
import threading
import time

import cv2


@dataclass(frozen=True)
class CameraFrame:
    """一帧 BGR 图；timestamp 为读帧完成时的单调秒数，非硬件曝光时间。"""

    image: object
    sequence: int
    timestamp: float
    coordinate_space: str = "raw_image_px"
    valid_mask: object = None


class CameraStream:
    """每台相机一个采集线程；断开后清帧重试，不自动换成其他相机。"""

    def __init__(self, device, width, height, fps, *, exposure_ms=None):
        """device 使用稳定 by-id 路径；严格检查实际图像尺寸，不强制拉伸。"""
        self.device = device
        self.width, self.height, self.fps = width, height, fps
        self.exposure_ms = exposure_ms
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._latest = None
        self._error = "等待相机"
        self._sequence = 0

    def start(self):
        """开始后台采集；必须在退出时调用 close。"""
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def snapshot(self):
        """返回最新帧和当前错误；主线程只读图像，不在原图上画标记。"""
        with self._lock:
            return self._latest, self._error

    def _invalidate(self, detail):
        """错误发生即删除旧帧，阻止断开后继续输出旧坐标。"""
        with self._lock:
            self._latest, self._error = None, detail

    def _set_fixed_exposure(self):
        # UVC 曝光单位是 100 µs。先切手动，驱动才允许写曝光时间。
        exposure = round(self.exposure_ms * 10)
        try:
            for controls in (
                "power_line_frequency=1,auto_exposure=1",
                f"exposure_dynamic_framerate=0,exposure_time_absolute={exposure}",
            ):
                subprocess.run(
                    ["v4l2-ctl", "-d", self.device, "--set-ctrl", controls],
                    check=True, capture_output=True, text=True, timeout=2,
                )
        except (OSError, subprocess.SubprocessError) as exc:
            detail = (getattr(exc, "stderr", None) or str(exc)).strip()
            raise RuntimeError(f"设置相机固定曝光失败：{detail}") from exc

    def _run(self):
        """相机线程独占 VideoCapture，失败后等待一秒再尝试同一设备。"""
        while not self._stop.is_set():
            cap = cv2.VideoCapture()
            try:
                if not cap.open(self.device, cv2.CAP_V4L2):
                    raise RuntimeError(f"无法打开相机: {self.device}")
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
                cap.set(cv2.CAP_PROP_FPS, self.fps)
                # HJ 用单缓冲实测约 15 FPS，三个缓冲可持续采集；应用侧仍只缓存最新帧。
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 3)
                if self.exposure_ms is not None:
                    self._set_fixed_exposure()
                while not self._stop.is_set():
                    ok, frame = cap.read()
                    timestamp = time.monotonic()
                    if not ok or frame is None:
                        raise RuntimeError("相机读帧失败")
                    if frame.shape[:2] != (self.height, self.width):
                        raise RuntimeError(f"相机尺寸不符: {frame.shape[1]}x{frame.shape[0]}")
                    with self._lock:
                        self._sequence += 1
                        self._latest = CameraFrame(frame, self._sequence, timestamp)
                        self._error = ""
            except (cv2.error, RuntimeError) as exc:
                self._invalidate(str(exc))
            finally:
                cap.release()
            self._stop.wait(1.0)

    def close(self):
        """等待采集线程释放设备，返回本次是否已释放。"""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            return not self._thread.is_alive()
        return True
