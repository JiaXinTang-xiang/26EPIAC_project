"""矫正参数、采集元数据、识别/显示坐标及无效边缘回归。"""

from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from Vison.vision.camera import CameraFrame
from Vison.vision.image_correction import ImageCorrection
from Vison.vision.main import draw_view, expire_result, load_config, process_frame
from Vison.vision.recognition import make_detections


ROOT = Path(__file__).resolve().parents[1]


class CorrectionTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config(ROOT / "config.json", material_hsv=True)

    def correction(self, name="work", width=640, device=None):
        return ImageCorrection(self.config["correction"][name], width, 480,
                               device or self.config["cameras"][name])

    def test_independent_maps_and_full_size(self):
        work, qr = self.correction(), self.correction("qr")
        self.assertFalse(np.allclose(work.map_x, qr.map_x))
        raw = np.full((480, 640, 3), 127, np.uint8)
        packet = work.apply(CameraFrame(raw, 7, 12.5))
        self.assertEqual(packet.image.shape, raw.shape)
        self.assertEqual((packet.sequence, packet.timestamp), (7, 12.5))
        self.assertEqual(packet.coordinate_space, "undistorted_image_px")
        self.assertTrue((raw == 127).all())
        self.assertGreater(packet.valid_mask.mean(), .9)
        with self.assertRaises(ValueError):
            work.apply(packet)

    def test_matches_opencv_undistort_and_point_projection(self):
        correction = self.correction()
        fs = cv2.FileStorage(str(self.config["correction"]["work"]), cv2.FILE_STORAGE_READ)
        try:
            k, d = fs.getNode("camera_matrix").mat(), fs.getNode("dist_coeffs").mat()
        finally:
            fs.release()
        raw = np.zeros((480, 640, 3), np.uint8)
        raw[::20] = 255
        raw[:, ::20] = 255
        actual = correction.apply(CameraFrame(raw, 1, 1)).image
        expected = cv2.undistort(raw, k, d, None, correction.new_camera_matrix)
        self.assertLess(np.abs(actual.astype(float) - expected).mean(), .1)
        corrected_points = np.array([[[80., 70.]], [[320., 240.]], [[550., 400.]]])
        inverse = np.linalg.inv(correction.new_camera_matrix)
        rays = np.array([inverse @ np.array([*p[0], 1.]) for p in corrected_points])
        projected, _ = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), k, d)
        recovered = cv2.undistortPoints(projected, k, d, P=correction.new_camera_matrix)
        np.testing.assert_allclose(recovered, corrected_points, atol=.02)

    def test_missing_mismatched_size_device_and_invalid_parameters_fail(self):
        with self.assertRaises(ValueError):
            ImageCorrection(ROOT / "missing.yaml", 640, 480, "x")
        with self.assertRaises(ValueError):
            self.correction(width=320)
        with self.assertRaises(ValueError):
            self.correction("qr", device=self.config["cameras"]["work"])
        with self.assertRaises(ValueError):
            self.correction().apply(CameraFrame(np.zeros((240, 320, 3), np.uint8), 1, 1))
        # 使用OpenCV生成临时测试夹具，不修改项目标定文件。
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "invalid.yaml"
            fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_WRITE)
            fs.write("image_width", 640)
            fs.write("image_height", 480)
            fs.write("camera_matrix", np.zeros((3, 3)))
            fs.write("dist_coeffs", np.zeros((1, 5)))
            fs.release()
            with self.assertRaises(ValueError):
                ImageCorrection(path, 640, 480, "x")

    def test_recognition_uses_corrected_image_mask_and_preserves_space_when_stale(self):
        packet = self.correction().apply(CameraFrame(np.zeros((480, 640, 3), np.uint8), 8, 1))
        mask = packet.valid_mask.copy()
        mask[10, 10] = False
        packet = CameraFrame(packet.image, packet.sequence, packet.timestamp, packet.coordinate_space, mask)

        class FakeYolo:
            def detect(inner, image, mode):
                self.assertIs(image, packet.image)
                return make_detections([[5, 5, 20, 20], [300, 200, 340, 240]],
                                       [.9, .9], [0, 0], {0: "red"}, mode, image.shape)

        result = process_frame(packet, "material", FakeYolo(), None)
        self.assertEqual(len(result["detections"]), 1)
        self.assertEqual(result["detections"][0]["center"], (320, 220))
        self.assertEqual(result["coordinate_space"], "undistorted_image_px")
        self.assertEqual(draw_view(packet.image, result, 10, (640, 480)).shape, (480, 1100, 3))
        stale = expire_result(result, 2, .5)
        self.assertEqual(stale["coordinate_space"], packet.coordinate_space)
        self.assertFalse(stale["valid"])
        self.assertEqual(stale["detections"], [])

    def test_qr_receives_same_corrected_frame(self):
        packet = self.correction("qr").apply(CameraFrame(np.zeros((480, 640, 3), np.uint8), 9, 1))

        class FakeQr:
            def detect(inner, image, timestamp):
                self.assertIs(image, packet.image)
                return {"confirmed": False, "status": "not_found"}

        self.assertEqual(process_frame(packet, "qr", None, FakeQr())["coordinate_space"],
                         "undistorted_image_px")

    def test_serial_requires_matching_explicit_coordinate_contract(self):
        cases = [(["--serial-port", "unused"], 2),
                 (["--raw", "--serial-coordinate-space", "undistorted_image_px"], 2)]
        for flags, code in cases:
            result = subprocess.run([sys.executable, "-m", "Vison.vision.main", *flags],
                                    cwd=ROOT.parents[1], capture_output=True, text=True, timeout=15)
            self.assertEqual(result.returncode, code)
            self.assertIn("error:", result.stderr)


if __name__ == "__main__":
    unittest.main()
