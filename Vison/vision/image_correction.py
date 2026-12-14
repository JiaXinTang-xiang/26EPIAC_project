"""复用OpenCV标定与重映射；每台相机独立参数，启动时只计算一次映射。"""

from pathlib import Path

import cv2
import numpy as np

from Vison.vision.camera import CameraFrame


class ImageCorrection:
    """保持输入尺寸、不裁剪；Knew由alpha=0确定，检测坐标属于矫正图。"""

    def __init__(self, path, width, height, device):
        """加载本机标定，检查尺寸/设备身份（文件有记录时），禁止隐式原图回退。"""
        path = Path(path)
        if not path.is_file():
            raise ValueError(f"相机标定文件不存在: {path}")
        fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
        try:
            if not fs.isOpened():
                raise ValueError(f"无法读取相机标定: {path}")
            k = fs.getNode("camera_matrix").mat()
            d = fs.getNode("dist_coeffs").mat()
            size = tuple(fs.getNode(key).real() for key in ("image_width", "image_height"))
            recorded = fs.getNode("camera_device").string()
        finally:
            fs.release()
        if size != (width, height):
            raise ValueError(f"标定分辨率不符: {path}，需要{width}x{height}")
        if recorded and recorded != device:
            raise ValueError(f"标定相机与配置不符: {path}")
        if (k is None or k.shape != (3, 3) or not np.isfinite(k).all()
                or k[0, 0] <= 0 or k[1, 1] <= 0
                or not np.allclose(k[2], (0, 0, 1))
                or not np.allclose((k[0, 1], k[1, 0]), 0)
                or d is None or d.ndim != 2 or 1 not in d.shape
                or d.size not in (4, 5, 8, 12, 14) or not np.isfinite(d).all()):
            raise ValueError(f"相机内参或畸变系数非法: {path}")
        self.size = (width, height)
        self.new_camera_matrix, self.valid_roi = cv2.getOptimalNewCameraMatrix(
            k, d, self.size, 0, self.size,
        )
        if not np.isfinite(self.new_camera_matrix).all():
            raise ValueError(f"矫正内参非法: {path}")
        self.map_x, self.map_y = cv2.initUndistortRectifyMap(
            k, d, None, self.new_camera_matrix, self.size, cv2.CV_32FC1,
        )
        # 与图像使用相同插值，只有完整采样自原图的像素才允许参与定位。
        coverage = cv2.remap(np.ones((height, width), np.float32),
                             self.map_x, self.map_y, cv2.INTER_LINEAR,
                             borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        self.valid_mask = coverage >= 1.0
        if not self.valid_mask.any():
            raise ValueError(f"标定没有有效矫正区域: {path}")

    def apply(self, packet):
        """不改采集序号/时间、不修改原图；重复矫正或尺寸错配立即拒绝。"""
        if packet.coordinate_space != "raw_image_px":
            raise ValueError("禁止重复畸变矫正")
        if packet.image.shape[:2] != self.size[::-1]:
            raise ValueError("实际帧尺寸与畸变矫正映射不符")
        corrected = cv2.remap(packet.image, self.map_x, self.map_y, cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        return CameraFrame(corrected, packet.sequence, packet.timestamp,
                           "undistorted_image_px", self.valid_mask)
