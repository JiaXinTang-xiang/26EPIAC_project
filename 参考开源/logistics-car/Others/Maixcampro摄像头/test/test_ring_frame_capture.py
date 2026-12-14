"""保存 MaixCAM 原始三圆环画面的独立采集测试。

脚本不运行圆环识别、不发送 UART 或底盘/机械动作，只做：
    MIPI 相机采集 -> 原始画面预览 -> JPEG 保存。

文件保存到设备目录 ``/mnt/data/ring_capture/``。运行时每秒自动保存一张，
在可交互串口中输入 ``s`` 可立即保存，输入 ``q`` 退出。
"""

import gc
import os
import time

import cv2


CAPTURE_W, CAPTURE_H, FPS = 640, 360, 30
CAPTURE_DIR = "/mnt/data/ring_capture"
AUTO_SAVE_INTERVAL_S = 1.0
MAX_COMMAND_QUEUE = 8


def _start_console_reader(commands):
    """仅在 MaixVision 提供交互式 stdin 时启动轻量命令读取线程。"""
    try:
        import sys
        if not getattr(sys.stdin, "isatty", lambda: False)():
            return False
    except Exception:
        return False
    try:
        import _thread

        def reader():
            while True:
                try:
                    command = input().strip().lower()
                except (EOFError, KeyboardInterrupt):
                    return
                if len(commands) < MAX_COMMAND_QUEUE:
                    commands.append(command)

        _thread.start_new_thread(reader, ())
        return True
    except Exception:
        return False


def _save_raw_frame(sensor_frame, maix_image, frame_index):
    """复制相机缓冲区后保存原始 BGR 帧，避免占用 buff_num=1。"""
    frame = maix_image.image2cv(sensor_frame, ensure_bgr=True, copy=True)
    timestamp_ms = int(time.time() * 1000)
    path = os.path.join(
        CAPTURE_DIR, "ring_%s_%06d.jpg" % (timestamp_ms, frame_index)
    )
    if not cv2.imwrite(path, frame, [int(cv2.IMWRITE_JPEG_QUALITY), 95]):
        raise RuntimeError("failed to save raw frame: %s" % path)
    return path


def main():
    from maix import app, camera, display, image as maix_image

    os.makedirs(CAPTURE_DIR, exist_ok=True)
    commands = []
    _start_console_reader(commands)
    cam = None
    disp = None
    sensor_frame = None
    frame_index = 0
    saved_count = 0
    last_save = time.monotonic() - AUTO_SAVE_INTERVAL_S
    print("raw ring capture started: %dx%d @ %dfps" %
          (CAPTURE_W, CAPTURE_H, FPS))
    print("saving JPEG to %s; auto interval=%.1fs; s=save, q=quit" %
          (CAPTURE_DIR, AUTO_SAVE_INTERVAL_S))
    try:
        # 与正式显示流程保持同一初始化顺序，避免重复打开 VO 通道。
        disp = display.Display()
        cam = camera.Camera(CAPTURE_W, CAPTURE_H,
                            maix_image.Format.FMT_BGR888,
                            fps=FPS, buff_num=1)
        cam.skip_frames(15)
        while not app.need_exit():
            sensor_frame = cam.read()
            if sensor_frame is None:
                time.sleep(.005)
                continue

            # 直接显示原始相机帧，不绘制识别框、不改变像素内容。
            disp.show(sensor_frame)
            now = time.monotonic()
            manual_save = False
            while commands:
                command = commands.pop(0)
                if command == "q":
                    return
                if command == "s":
                    manual_save = True
            if manual_save or now - last_save >= AUTO_SAVE_INTERVAL_S:
                path = _save_raw_frame(sensor_frame, maix_image, frame_index)
                saved_count += 1
                last_save = now
                print("saved[%d] %s" % (saved_count, path))

            # 释放当前相机借用帧后再进入下一轮，兼容 buff_num=1。
            sensor_frame = None
            frame_index += 1
    except KeyboardInterrupt:
        print("capture stopped by keyboard")
    finally:
        sensor_frame = None
        if cam is not None:
            for name in ("close", "deinit", "stop"):
                close = getattr(cam, name, None)
                if close is not None:
                    try:
                        close()
                    except Exception:
                        pass
                    break
        cam = None
        disp = None
        gc.collect()
        print("raw ring capture finished: saved=%d" % saved_count)


if __name__ == "__main__":
    main()
