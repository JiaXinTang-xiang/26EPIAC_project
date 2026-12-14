import unittest

from path_planner.trajectory import generate_teb_lite_trajectory


class TrajectoryTests(unittest.TestCase):
    def test_corner_has_continuous_xy_velocity(self):
        samples = generate_teb_lite_trajectory([(0, 0), (500, 0), (500, 500)])
        self.assertEqual(len(samples), 8)
        self.assertEqual(samples[0].t_ms, 0)
        self.assertEqual(samples[-1].t_ms, 1000)
        self.assertEqual(samples[-1].vx_mm_s, 0.0)
        self.assertEqual(samples[-1].vy_mm_s, 0.0)
        self.assertTrue(any(abs(sample.vy_mm_s) > 1 for sample in samples[2:-2]))
        self.assertTrue(all(a.t_ms < b.t_ms for a, b in zip(samples, samples[1:])))

    def test_invalid_smoothed_node_keeps_static_map_clearance(self):
        samples = generate_teb_lite_trajectory(
            [(0, 0), (500, 0), (500, 500)],
            is_state_valid=lambda point: point[0] <= 490 or point[1] <= 10,
        )
        self.assertTrue(all(sample.x_mm <= 500 for sample in samples))

    def test_map_pose_goal_entry_point_uses_endpoint_yaw(self):
        from path_planner.trajectory import generate_teb_trajectory

        samples = generate_teb_trajectory(None, (0, 0, 0), (400, 0, 90))
        self.assertEqual(samples[0].yaw_deg, 0.0)
        self.assertEqual(samples[-1].yaw_deg, 90.0)

    def test_smooth_corner_replaces_sharp_vertex_with_tangent_arc(self):
        from path_planner.trajectory import smooth_corner_path

        path = smooth_corner_path(
            [(0, 0), (1000, 0), (1000, 1000)],
            radius_mm=200,
            samples_per_corner=5,
        )

        self.assertEqual(path[0], (0.0, 0.0))
        self.assertEqual(path[-1], (1000.0, 1000.0))
        self.assertNotIn((1000.0, 0.0), path)
        self.assertAlmostEqual(path[1][1], 0.0, places=5)
        self.assertAlmostEqual(path[-2][0], 1000.0, places=5)
        self.assertGreater(len(path), 5)

    def test_smooth_corner_can_hold_robot_heading_while_velocity_turns(self):
        from path_planner.trajectory import TebLiteConfig

        samples = generate_teb_lite_trajectory(
            [(0, 0), (1000, 0), (1000, 1000)],
            config=TebLiteConfig(
                node_count=24,
                horizon_ms=2400,
                gradient_iterations=0,
                max_speed_mm_s=800.0,
                smooth_corners=True,
                corner_radius_mm=200.0,
                corner_samples=8,
                hold_heading=True,
            ),
        )

        self.assertTrue(any(abs(sample.vy_mm_s) > 10.0 for sample in samples[2:-2]))
        self.assertTrue(all(abs(sample.yaw_deg) < 1e-6 for sample in samples))

    def test_smooth_corner_rotates_heading_with_feedforward_yaw_rate(self):
        from path_planner.trajectory import TebLiteConfig

        samples = generate_teb_lite_trajectory(
            [(0, 0), (1000, 0), (1000, 1000)],
            start_yaw_deg=0.0,
            goal_yaw_deg=90.0,
            config=TebLiteConfig(
                node_count=24,
                horizon_ms=2400,
                gradient_iterations=0,
                max_speed_mm_s=800.0,
                smooth_corners=True,
                corner_radius_mm=200.0,
                corner_samples=8,
                hold_heading=False,
            ),
        )

        self.assertAlmostEqual(samples[0].yaw_deg, 0.0, places=5)
        self.assertAlmostEqual(samples[-1].yaw_deg, 90.0, places=5)
        self.assertTrue(any(abs(sample.vw_mrad_s) > 1.0 for sample in samples[1:-1]))


if __name__ == "__main__":
    unittest.main()
