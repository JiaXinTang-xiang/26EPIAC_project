"""Jetson 扫码入口，使用比赛任务码解析器校验 OpenCV 的解码结果。"""

import argparse
from pathlib import Path

import cv2

from task2027 import parse_task


def open_camera(device=None):
    """优先用 Generic RGB Camera。只接了一台相机时可直接使用该设备。"""
    if device is None:
        cameras = sorted(Path("/dev/v4l/by-id").glob("*-video-index0"))
        generic_cameras = [camera for camera in cameras if camera.name.startswith("usb-Generic_RGB_Camera_")]
        if len(generic_cameras) == 1:
            device = str(generic_cameras[0])
        elif len(cameras) == 1:
            device = str(cameras[0])
        else:
            raise RuntimeError("未找到唯一的扫码相机，请检查 USB 或用 --camera 指定设备。")

    camera = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not camera.isOpened():
        camera.release()
        raise RuntimeError(f"无法打开扫码相机 {device}")
    if "hj_usb" not in Path(device).name.lower():
        # RGB Camera 使用已在 Jetson 上验证的 MJPG 模式。
        camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    # RGB Camera 调焦后，640×480 连续读码稳定，解码耗时也低于更高分辨率。
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    camera.set(cv2.CAP_PROP_FPS, 15)
    camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return camera, device


def decode_task(detector, frame):
    """每次对新图像解码，只有符合 2027 四组规则的内容才可用于放行。"""
    text, _, _ = detector.detectAndDecode(frame)
    if not text:
        return None
    try:
        return parse_task(text)
    except ValueError:
        return None


def main():
    parser = argparse.ArgumentParser(description="独立验证比赛二维码识别")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--image", type=Path, help="读取一张图片")
    source.add_argument("--camera", help="指定 Linux 摄像头设备")
    args = parser.parse_args()
    detector = cv2.QRCodeDetector()

    if args.image:
        import numpy as np

        # fromfile 支持 Windows 工程目录中的中文路径。
        image = cv2.imdecode(np.fromfile(args.image, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            parser.exit(1, "无法读取二维码图片。\n")
        task = decode_task(detector, image)
        if task is None:
            parser.exit(1, "图片内未识别到有效的 2027 任务码。\n")
        print(task["code"], flush=True)
        return 0

    try:
        camera, device = open_camera(args.camera)
    except RuntimeError as error:
        parser.exit(1, f"{error}\n")
    print(f"使用相机 {device}，等待二维码。", flush=True)
    try:
        while True:
            ok, frame = camera.read()
            if not ok:
                parser.exit(1, "相机打开成功，但读取画面失败。\n")
            task = decode_task(detector, frame)
            if task is not None:
                print(task["code"], flush=True)
                return 0
    except KeyboardInterrupt:
        return 130
    finally:
        camera.release()


if __name__ == "__main__":
    raise SystemExit(main())
