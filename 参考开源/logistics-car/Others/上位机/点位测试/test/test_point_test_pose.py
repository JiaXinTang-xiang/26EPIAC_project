import math
import unittest

from calibration import Pose2D, fit_rigid_transform
from point_test import PointTestApp


class _ValueBox:
    def __init__(self):
        self.value = ""

    def set(self, value):
        self.value = value

    def get(self):
        return self.value


class PointTestPoseFieldTests(unittest.TestCase):
    def test_pose_reply_updates_main_coordinate_fields(self):
        app = PointTestApp.__new__(PointTestApp)
        app.x_var = _ValueBox()
        app.y_var = _ValueBox()
        app.yaw_var = _ValueBox()

        app._set_pose_fields(Pose2D(1200.5, 875.25, -90.0))

        self.assertEqual(app.x_var.value, "1200.5")
        self.assertEqual(app.y_var.value, "875.25")
        self.assertEqual(app.yaw_var.value, "-90")

    def test_validation_pose_is_reported_against_three_point_transform(self):
        observed = (
            Pose2D(100.0, 200.0, 5.0),
            Pose2D(200.0, 200.0, 5.0),
            Pose2D(100.0, 300.0, 5.0),
        )
        angle = math.radians(10.0)
        expected = tuple(
            Pose2D(
                20.0 + math.cos(angle) * pose.x_mm - math.sin(angle) * pose.y_mm,
                -15.0 + math.sin(angle) * pose.x_mm + math.cos(angle) * pose.y_mm,
                pose.yaw_deg + 10.0,
            )
            for pose in observed
        )
        app = PointTestApp.__new__(PointTestApp)
        app.validation_pose_pending = True
        app.validation_expected_pose = expected[0]
        app.calibration_result = fit_rigid_transform(expected, observed)
        app.validation_result_var = _ValueBox()
        app.validation_status_var = _ValueBox()

        app._handle_validation_pose(observed[0])

        self.assertFalse(app.validation_pose_pending)
        self.assertIn("位置误差 0.0 mm", app.validation_result_var.value)


if __name__ == "__main__":
    unittest.main()
