"""摄像头空载帧率测试脚本（不参与竞赛主流程）。

用法：改下方 ======= 测试配置 ======= 常量，然后在 MaixCAM Pro 上运行：
    python test_camera_fps.py

只做三件事：打开摄像头 → 循环读帧 → 打印帧率。无检测，
SHOW_IMAGE 控制是否显示画面：
  False = 纯读帧，测采集链路本身的帧率上限
  True  = 采集+显示，对照两者差值可得显示开销

退出：Ctrl+C。每秒打印一行实测帧率。
"""
import os
import sys
import time

import cv2

# =============================================================================
# 测试配置（每次人工修改这里，改完直接运行）
# =============================================================================
CAMERA_TYPE = "mipi"       # "usb" = USB 摄像头(cv2.VideoCapture)  "mipi" = MIPI 摄像头(maix camera)
CAMERA_INDEX = -1         # USB: /dev/video 索引；-1 = 自动选第一个 USB 设备
PROFILE_INDEX = 4         # USB: PROFILES 列表序号（MIPI 时忽略）
MIPI_W, MIPI_H, MIPI_FPS = 320, 240, 30   # MIPI: 分辨率与帧率
SHOW_IMAGE = True         # True = 显示图像(测 采集+显示 帧率)；False = 纯读帧(测采集上限)
# =============================================================================

PROFILES = [
    ("DEFAULT",       None,   0,    0),     # 驱动默认模式
    ("MJPG-1280x720", "MJPG", 1280, 720),
    ("YUYV-640x480",  "YUYV", 640,  480),
    ("MJPG-640x480",  "MJPG", 640,  480),
    ("MJPG-320x240",  "MJPG", 320,  240),
    ("YUYV-320x240",  "YUYV", 320,  240),
]

# 读到一帧画面才算打开成功的验证次数
OPEN_VERIFY_READS = 3


# -----------------------------------------------------------------------------
# USB 设备枚举（用于 CAMERA_INDEX=-1 自动选择和启动打印）
# -----------------------------------------------------------------------------
def usb_video_devices():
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
# 打开摄像头
# -----------------------------------------------------------------------------
def open_usb_camera(profile_index):
    name, fourcc, width, height = PROFILES[profile_index]
    index = resolve_camera_index()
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
    for _ in range(OPEN_VERIFY_READS):
        ok, frame = cap.read()
        if ok and frame is not None and frame.size:
            actual_w = int(round(cap.get(cv2.CAP_PROP_FRAME_WIDTH)))
            actual_h = int(round(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
            print("USB 摄像头已打开: /dev/video%d profile=%s 实际输出=%dx%d"
                  % (index, name, actual_w, actual_h))
            return cap
    cap.release()
    print("打开成功但读不到画面: /dev/video%d profile=%s，请修改配置换组合重测"
          % (index, name))
    return None


def open_mipi_camera():
    from maix import camera, image
    cam = camera.Camera(MIPI_W, MIPI_H, image.Format.FMT_BGR888,
                        fps=MIPI_FPS, buff_num=1)
    cam.skip_frames(10)
    print("MIPI 摄像头已打开: %dx%d @ %d fps"
          % (MIPI_W, MIPI_H, MIPI_FPS))
    return cam


# -----------------------------------------------------------------------------
# 主流程
# -----------------------------------------------------------------------------
def main():
    if CAMERA_TYPE == "usb":
        cap = open_usb_camera(PROFILE_INDEX)
        if cap is None:
            sys.exit(1)
        read_frame = cap.read          # 返回 (ok, frame)
        usb = True
    elif CAMERA_TYPE == "mipi":
        cam = open_mipi_camera()
        read_frame = cam.read          # 返回 maix.image
        usb = False
    else:
        print('CAMERA_TYPE 只能是 "usb" 或 "mipi"')
        sys.exit(1)

    # 显示：两种摄像头统一走 maix display
    disp = None
    if SHOW_IMAGE:
        from maix import display, image as maix_image
        disp = display.Display()

    frames = 0
    last_report = time.time()
    loop_start = time.time()

    print("\n空载读帧测试中 (SHOW_IMAGE=%s)，Ctrl+C 退出...\n" % SHOW_IMAGE)
    try:
        while True:
            if usb:
                ok, frame = read_frame()
                if not ok or frame is None:
                    print("读帧失败，退出")
                    break
            else:
                frame = read_frame()
                if frame is None:
                    print("读帧失败，退出")
                    break
            frames += 1

            if disp is not None:
                if usb:
                    # cv2 帧(BGR numpy) → maix.image
                    disp.show(maix_image.cv2image(frame, bgr=True, copy=False))
                else:
                    # maix.camera 输出的本来就是 maix.image，直接显示
                    disp.show(frame)

            # 每秒打印一次这一秒的实测帧率
            now = time.time()
            if now - last_report >= 1.0:
                print("fps=%.1f (total=%d)"
                      % (frames / (now - loop_start), frames))
                last_report = now
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，停止")
    finally:
        elapsed = time.time() - loop_start
        if frames:
            print("\n===== 汇总 =====")
            print("总帧数  : %d" % frames)
            print("总时长  : %.1f s" % elapsed)
            print("平均帧率: %.1f fps" % (frames / elapsed))
        if usb:
            cap.release()
        else:
            del cam
        if disp is not None:
            del disp


if __name__ == "__main__":
    main()
