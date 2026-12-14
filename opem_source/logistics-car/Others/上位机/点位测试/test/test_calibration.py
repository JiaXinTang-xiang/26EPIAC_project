import math
import unittest

from calibration import (
    Pose2D,
    evaluate_validation_point,
    fit_rigid_transform,
    parse_pose_line,
)


class CalibrationTests(unittest.TestCase):
    def test_parse_pose_line_accepts_controller_pose_reply(self):
        self.assertEqual(parse_pose_line("POSE,1200.0,2050.0,-90.0"),
                         Pose2D(1200.0, 2050.0, -90.0))
        self.assertIsNone(parse_pose_line("OK"))

    def test_fit_rigid_transform_recovers_translation_and_yaw(self):
        observed = (
            Pose2D(0.0, 0.0, 5.0),
            Pose2D(100.0, 0.0, 5.0),
            Pose2D(0.0, 100.0, 5.0),
        )
        angle = math.radians(10.0)
        c, s = math.cos(angle), math.sin(angle)
        expected = tuple(
            Pose2D(20.0 + c * pose.x_mm - s * pose.y_mm,
                   -15.0 + s * pose.x_mm + c * pose.y_mm,
                   pose.yaw_deg + 10.0)
            for pose in observed
        )

        result = fit_rigid_transform(expected, observed)

        self.assertAlmostEqual(result.translation_x_mm, 20.0, places=5)
        self.assertAlmostEqual(result.translation_y_mm, -15.0, places=5)
        self.assertAlmostEqual(result.yaw_offset_deg, 10.0, places=5)
        self.assertAlmostEqual(result.max_residual_mm, 0.0, places=5)

    def test_fit_rigid_transform_rejects_collinear_points(self):
        points = (Pose2D(0.0, 0.0, 0.0), Pose2D(100.0, 0.0, 0.0),
                  Pose2D(200.0, 0.0, 0.0))
        with self.assertRaises(ValueError):
            fit_rigid_transform(points, points)

    def test_evaluate_validation_point_reports_corrected_pose_and_errors(self):
        observed_points = (
            Pose2D(100.0, 200.0, 5.0),
            Pose2D(200.0, 200.0, 5.0),
            Pose2D(100.0, 300.0, 5.0),
        )
        angle = math.radians(10.0)
        cosine, sine = math.cos(angle), math.sin(angle)
        expected_points = tuple(
            Pose2D(20.0 + cosine * pose.x_mm - sine * pose.y_mm,
                   -15.0 + sine * pose.x_mm + cosine * pose.y_mm,
                   pose.yaw_deg + 10.0)
            for pose in observed_points
        )
        transform = fit_rigid_transform(
            expected_points,
            observed_points,
        )

        result = evaluate_validation_point(transform, expected_points[0], observed_points[0])

        self.assertAlmostEqual(result.corrected_pose.x_mm, expected_points[0].x_mm)
        self.assertAlmostEqual(result.corrected_pose.y_mm, expected_points[0].y_mm)
        self.assertAlmostEqual(result.position_error_mm, 0.0, places=5)
        self.assertAlmostEqual(result.yaw_error_deg, 0.0, places=5)


if __name__ == "__main__":
    unittest.main()
