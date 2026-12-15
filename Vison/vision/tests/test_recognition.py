"""不需要相机/GPU的回归：类别映射、坐标、扫码及新鲜度。"""

from pathlib import Path
from contextlib import redirect_stdout
import io
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from Vison.vision.camera import CameraFrame
from Vison.vision.main import empty_result, expire_result, load_config, process_frame, report_camera_problem
from Vison.vision.recognition import make_detections, parse_task_code, QrConfirmation, QrDetector


CODE = "156+123+516+231"


class DetectionTests(unittest.TestCase):
    def test_names_not_class_indices_define_competition_id(self):
        names = {0: "purple", 1: "light_blue", 2: "red"}
        items = make_detections(
            [[10, 20, 30, 60]] * 3, [.9, .8, .7], [0, 1, 2],
            names, "material", (480, 640, 3),
        )
        self.assertEqual([item.competition_id for item in items], [None, 6, 1])
        self.assertEqual(items[0].center, (20, 40))
        self.assertEqual(items[0].point_method, "bbox_center_coarse")

    def test_ring_and_material_ids_are_separate(self):
        item = make_detections([[0, 0, 20, 20]], [.8], [0],
                               {0: "ring3"}, "ring", (480, 640, 3))[0]
        self.assertEqual(item.competition_id, 3)

    def test_empty_clipped_and_invalid_boxes(self):
        self.assertEqual(make_detections([], [], [], {}, "material", (480, 640, 3)), [])
        items = make_detections(
            [[-10, -10, 650, 500], [20, 20, 10, 30], [0, 0, np.nan, 30]],
            [.9, .9, .9], [0, 0, 0], {0: "red"}, "material", (480, 640, 3),
        )
        self.assertEqual(len(items), 1)
        self.assertEqual(items[0].bbox, (0, 0, 639, 479))

    def test_multiple_instances_not_reduced_to_one_per_color(self):
        items = make_detections([[50, 0, 60, 10], [0, 0, 10, 10]],
                               [.9, .9], [0, 0], {0: "red"}, "material", (480, 640, 3))
        self.assertEqual(len(items), 2)
        self.assertEqual(items[0].center, (5, 5))


class TaskTests(unittest.TestCase):
    def test_four_groups_preserved(self):
        task = parse_task_code(CODE)
        self.assertEqual(task["first_colors"], [1, 5, 6])
        self.assertEqual(task["first_positions"], [1, 2, 3])
        self.assertEqual(task["second_colors"], [5, 1, 6])
        self.assertEqual(task["second_positions"], [2, 3, 1])

    def test_invalid_codes(self):
        for text in ["123+321", "156+123+516+231\n", "156+123+516+231extra",
                     "116+123+611+231", "156+113+516+231", "156+123+514+231",
                     "156+123+510+231", "１５６+123+516+231", ""]:
            with self.subTest(text=text), self.assertRaises(ValueError):
                parse_task_code(text)

    def test_confirmation_and_reset(self):
        tracker = QrConfirmation(3, .5)
        self.assertFalse(tracker.update([CODE], 1)["confirmed"])
        self.assertFalse(tracker.update([CODE], 1.1)["confirmed"])
        self.assertTrue(tracker.update([CODE], 1.2)["confirmed"])
        self.assertFalse(tracker.update([], 1.3)["confirmed"])
        self.assertEqual(tracker.update([CODE], 1.4)["confirmation_count"], 1)
        tracker.reset()
        self.assertEqual(tracker.update([CODE], 1.5)["confirmation_count"], 1)

    def test_gap_duplicate_time_changed_code_and_conflict(self):
        tracker = QrConfirmation(2, .5)
        tracker.update([CODE], 1)
        self.assertEqual(tracker.update([CODE], 2)["confirmation_count"], 1)
        self.assertEqual(tracker.update([CODE], 2)["confirmation_count"], 1)
        other = "156+321+651+123"
        self.assertFalse(tracker.update([other], 2.1)["confirmed"])
        self.assertEqual(tracker.update([CODE, other], 2.2)["status"], "ambiguous")
        self.assertEqual(tracker.update([CODE], 2.3)["confirmation_count"], 1)
        self.assertEqual(tracker.update(["123"], 2.4)["status"], "invalid")

    def test_real_opencv_decode_generated_qr(self):
        qr = cv2.QRCodeEncoder_create().encode(CODE)
        qr = cv2.copyMakeBorder(qr, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
        qr = cv2.resize(qr, (330, 330), interpolation=cv2.INTER_NEAREST)
        image = np.full((480, 640, 3), 255, np.uint8)
        image[75:405, 155:485] = cv2.cvtColor(qr, cv2.COLOR_GRAY2BGR)
        detector = QrDetector({"confirmation_frames": 3, "max_gap_s": .5})
        for index in range(3):
            result = detector.detect(image, 1 + index * .1)
        self.assertEqual(result["text"], CODE)
        self.assertTrue(result["confirmed"])
        self.assertTrue(result["polygons"])
        blank = detector.detect(np.full_like(image, 255), 1.4)
        self.assertEqual(blank["status"], "not_found")
        self.assertIsNone(blank["task"])


class ResultTests(unittest.TestCase):
    def test_normal_results_do_not_print(self):
        output = io.StringIO()
        with redirect_stdout(output):
            for status in ("not_found", "detected_coarse", "confirmed", "stale"):
                report_camera_problem(empty_result("material", status), None)
            report_camera_problem(empty_result("qr", "camera_error", "等待相机"), None)
        self.assertEqual(output.getvalue(), "")

    def test_same_camera_error_printed_only_once(self):
        result = empty_result("qr", "camera_error", "相机读帧失败")
        output = io.StringIO()
        with redirect_stdout(output):
            previous = report_camera_problem(result, None)
            report_camera_problem(result, previous)
        self.assertEqual(output.getvalue().count("相机异常"), 1)

    def test_expired_coordinates_and_qr_not_retained(self):
        for mode in ("material", "qr"):
            result = empty_result(mode, "detected_coarse")
            result.update(valid=True, detections=[{"center": (10, 20)}],
                          read_time_monotonic_s=1, frame_id=7, text=CODE,
                          task=parse_task_code(CODE), confirmed=True)
            stale = expire_result(result, 1.6, .5)
            self.assertEqual(stale["status"], "stale")
            self.assertFalse(stale["valid"])
            self.assertEqual(stale["detections"], [])
            self.assertNotIn("task", stale)
            self.assertNotIn("confirmed", stale)

    def test_qr_valid_only_after_confirmation(self):
        class FakeQr:
            def detect(self, image, timestamp):
                return {"valid": True, "confirmed": False, "status": "confirming"}

        packet = CameraFrame(np.zeros((480, 640, 3), np.uint8), 1, 1)
        result = process_frame(packet, "qr", None, FakeQr())
        self.assertFalse(result["valid"])

    def test_no_detection_is_empty_not_previous_result(self):
        class FakeYolo:
            def detect(self, image, mode):
                return []

        packet = CameraFrame(np.zeros((480, 640, 3), np.uint8), 2, 1)
        result = process_frame(packet, "material", FakeYolo(), None)
        self.assertFalse(result["valid"])
        self.assertEqual(result["detections"], [])
        self.assertEqual(result["status"], "not_found")

    def test_config_paths_resolved_relative_to_config(self):
        config = load_config(Path(__file__).resolve().parents[1] / "config.json", material_hsv=True)
        self.assertTrue(config["models"]["ring"]["weights"].is_absolute())


if __name__ == "__main__":
    unittest.main()
