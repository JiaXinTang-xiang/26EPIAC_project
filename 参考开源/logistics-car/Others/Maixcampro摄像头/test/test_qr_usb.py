"""QR 检测单独测试脚本（不参与竞赛主流程）。

用法：直接改下方 ======= 测试配置 ======= 常量，然后在 MaixCAM Pro 上运行：
    python test_qr_usb.py

配置项（不穷举，一次只测一个组合）：
  CAMERA_INDEX  : USB 摄像头 /dev/video 索引；-1 = 自动选第一个 USB 设备
  PROFILE_INDEX : 分辨率/格式，对应 PROFILES 列表序号
  DETECTOR_INDEX: 检测器，0=maix(NPU)，1=opencv(CPU)
  DETECT_EVERY_N: 隔帧检测，1=每帧，2=每2帧检1次，3=每3帧检1次

在摄像头原始分辨率上直接检测（不 letterbox、不缩放）。
屏幕显示：FPS、绿框角点、QR 解码文本。退出：Ctrl+C。
"""
import os
import sys
import time

import cv2
import numpy as np

from maix import image as maix_image
from maix import display

# =============================================================================
# 测试配置（每次人工修改这里，改完直接运行）
# =============================================================================
CAMERA_INDEX = -1          # /dev/video 索引；-1 = 自动选第一个 USB 设备
PROFILE_INDEX = 3         # PROFILES 列表序号
DETECTOR_INDEX = 0        # 0=maix(NPU)  1=opencv(CPU)
DETECT_EVERY_N = 2        # 隔帧检测：1=每帧都检测，2=每2帧检1次，3=每3帧检1次
# =============================================================================

PROFILES = [
    ("DEFAULT",       None,   0,    0),     # 驱动默认模式
    ("MJPG-1280x720", "MJPG", 1280, 720),
    ("YUYV-640x480",  "YUYV", 640,  480),
    ("MJPG-640x480",  "MJPG", 640,  480),
    ("YUYV-320x240",  "YUYV", 320,  240),
]

DETECTORS = ["maix(NPU)", "opencv(CPU)"]

# 读到一帧画面才算打开成功的验证次数
OPEN_VERIFY_READS = 5


# -----------------------------------------------------------------------------
# 设备枚举（用于 CAMERA_INDEX=-1 自动选择和启动打印）
# -----------------------------------------------------------------------------
def usb_video_devices():
    """返回 [(index, name, is_usb)]。"""
    try:
        names = os.listdir("/dev")
    except Exception as exc:
        print("枚举 /dev 失败:", exc)
        return []
    indices = sorted(int(name[5:]) for name in names
                     if name.startswith("video") and name[5:].isdigit())
    result = []
    for index in indices:
        name = video_device_name(index).lower()
        try:
            sys_path = os.path.realpath(
                "/sys/class/video4linux/video%d/device" % index).lower()
            is_usb = ("/usb" in sys_path or
                      any(t in name for t in ("usb", "uvc", "mf100", "mf-100")))
        except Exception:
            is_usb = any(t in name for t in ("usb", "uvc", "mf100", "mf-100"))
        result.append((index, video_device_name(index), is_usb))
    return result


def video_device_name(index):
    path = "/sys/class/video4linux/video%d/name" % index
    try:
        with open(path, "r") as stream:
            return stream.read().strip()
    except Exception:
        return "unknown"


def resolve_camera_index():
    """打印设备列表；CAMERA_INDEX=-1 时自动选第一个 USB 设备。"""
    devices = usb_video_devices()
    if devices:
        print("== 摄像头设备列表 ==")
        for index, name, is_usb in devices:
            print("  %s /dev/video%d  (%s)"
                  % ("[USB]" if is_usb else "[   ]", index, name))
    if CAMERA_INDEX >= 0:
        return CAMERA_INDEX
    for index, _, is_usb in devices:
        if is_usb:
            return index
    print("未找到 USB 摄像头设备")
    sys.exit(1)


# -----------------------------------------------------------------------------
# 打开摄像头（单 profile，不穷举）
# -----------------------------------------------------------------------------
def open_camera(index, profile_index):
    name, fourcc, width, height = PROFILES[profile_index]
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        print("打开 /dev/video%d 失败" % index)
        return None
    if fourcc:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, 30)
    try:
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    except Exception:
        pass
    # 必须真的读到帧才算成功（isOpened 不代表能出图）
    for _ in range(OPEN_VERIFY_READS):
        ok, frame = cap.read()
        if ok and frame is not None and frame.size:
            actual_w = int(round(cap.get(cv2.CAP_PROP_FRAME_WIDTH)))
            actual_h = int(round(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
            print("摄像头已打开: /dev/video%d profile=%s 实际输出=%dx%d"
                  % (index, name, actual_w, actual_h))
            return cap
    cap.release()
    print("打开成功但读不到画面: /dev/video%d profile=%s，请修改配置换组合重测"
          % (index, name))
    return None


# -----------------------------------------------------------------------------
# 检测器封装（统一返回 text, corners 或 None）
# -----------------------------------------------------------------------------
class MaixQrDetector:
    """MaixPy NPU 检测器：要求 RGB maix.image 对象。"""

    def __init__(self):
        self.detector = maix_image.QRCodeDetector()

    def detect(self, frame_bgr):
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        codes = self.detector.detect(
            maix_image.cv2image(rgb, bgr=False, copy=False))
        if not codes:
            return None, None
        code = codes[0]
        corners = code.corners()
        return (code.payload() or ""), corners


class OpenCvQrDetector:
    """OpenCV CPU 检测器：直接吃 BGR 帧。"""

    def __init__(self):
        self.detector = cv2.QRCodeDetector()

    def detect(self, frame_bgr):
        text, corners, _ = self.detector.detectAndDecode(frame_bgr)
        corners = corners.reshape(-1, 2) if corners is not None else None
        return (text or ""), corners


# -----------------------------------------------------------------------------
# 主流程
# -----------------------------------------------------------------------------
def main():
    index = resolve_camera_index()
    print("测试组合: /dev/video%d + %s + %s + every=%d"
          % (index, PROFILES[PROFILE_INDEX][0],
             DETECTORS[DETECTOR_INDEX], DETECT_EVERY_N))

    cap = open_camera(index, PROFILE_INDEX)
    if cap is None:
        sys.exit(1)

    detector = (MaixQrDetector() if DETECTOR_INDEX == 0
                else OpenCvQrDetector())

    disp = display.Display()

    frames = 0
    loop_start = time.time()
    last_text = ""
    last_corners = None      # 隔帧时复用上一次的角点框

    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                print("读帧失败，退出")
                break
            frames += 1

            # 隔帧检测：只有检测帧才跑检测器，其余帧复用上次结果画框
            if DETECT_EVERY_N <= 1 or (frames - 1) % DETECT_EVERY_N == 0:
                text, corners = detector.detect(frame)
                if text:
                    last_text = text
                last_corners = corners

            if last_corners is not None:
                pts = np.asarray(last_corners, np.int32).reshape(-1, 2)
                cv2.polylines(frame, [pts], True, (0, 255, 0), 2)

            # 屏幕叠加：FPS + QR 文本
            elapsed = time.time() - loop_start
            fps = frames / elapsed if elapsed > 0 else 0.0
            cv2.putText(frame, "FPS=%.1f" % fps,
                        (4, 22), cv2.FONT_HERSHEY_SIMPLEX, 1,
                        (0, 255, 0), 3)
            if last_text:
                cv2.putText(frame, last_text, (4, 46),
                            cv2.FONT_HERSHEY_SIMPLEX, 1,
                            (0, 255, 255), 3)

            disp.show(maix_image.cv2image(frame, bgr=True, copy=False))
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，停止")
    finally:
        cap.release()
        del disp


if __name__ == "__main__":
    main()
