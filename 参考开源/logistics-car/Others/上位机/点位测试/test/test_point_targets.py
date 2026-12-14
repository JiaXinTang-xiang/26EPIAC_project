import unittest
from pathlib import Path

from point_targets import (
    AREA_WAITING_POINTS, DEFAULT_BAUDRATE, DEFAULT_PORT, NAVIGATION_POINTS,
)
import point_targets
from serial_client import PointTestSerialClient


class PointTargetConfigTests(unittest.TestCase):
    def test_planner_config_exposes_three_navigation_points(self):
        self.assertEqual(
            set(NAVIGATION_POINTS),
            {"CENTER", "LEFT_TURN", "RIGHT_TURN"},
        )
        for point, yaw in NAVIGATION_POINTS.values():
            self.assertEqual(len(point), 2)
            self.assertIsInstance(yaw, (int, float))

    def test_planner_config_exposes_area_waiting_points(self):
        self.assertEqual(set(AREA_WAITING_POINTS), {"ROUGH", "STORAGE", "RAW", "QR"})
        for point, yaw, ring in AREA_WAITING_POINTS.values():
            self.assertEqual(len(point), 2)
            self.assertIsInstance(yaw, (int, float))
            self.assertIn(ring, (0, 1, 2, 3))

    def test_tools_read_current_shared_configuration(self):
        self.assertEqual(NAVIGATION_POINTS, point_targets._CONFIG.MISSION_DEBUG_NAVIGATION_POINTS)
        self.assertEqual(AREA_WAITING_POINTS, point_targets._CONFIG.MISSION_DEBUG_AREA_WAITING_POINTS)
        self.assertEqual(DEFAULT_PORT, point_targets._CONFIG.GUI_DEFAULT_PORT)
        self.assertEqual(DEFAULT_BAUDRATE, point_targets._CONFIG.GUI_DEFAULT_BAUDRATE)
        client = PointTestSerialClient()
        self.assertEqual((client.port, client.baudrate), (DEFAULT_PORT, DEFAULT_BAUDRATE))

    def test_point_test_window_uses_waiting_auto_ready_and_keeps_do(self):
        source = (Path(__file__).resolve().parents[1] / "point_test.py").read_text(
            encoding="utf-8"
        )
        self.assertIn("_send_waiting", source)
        self.assertIn("_send_do", source)
        self.assertIn("selected_area", source)
        self.assertIn("_set_point_fields", source)
        self.assertIn("self._set_point_fields(point_mm, yaw_deg)", source)
        self.assertIn("fit_rigid_transform", source)
        self.assertIn("_start_calibration", source)
        self.assertIn("_capture_calibration_pose", source)
        self.assertIn("point_calibration.json", source)
        self.assertNotIn("_send_ready", source)


if __name__ == "__main__":
    unittest.main()
