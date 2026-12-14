import unittest


class PlannerTests(unittest.TestCase):
    def test_route_avoids_fixed_yellow_regions(self):
        from path_planner.map_config import make_default_map
        from path_planner.planner import plan_route

        plan_map = make_default_map()
        result = plan_route(plan_map, (150.0, 1200.0), (2250.0, 1200.0))
        self.assertTrue(result.success)
        self.assertTrue(result.path_mm)
        self.assertTrue(all(not plan_map.point_in_forbidden_area(point)
                            for point in result.path_mm))

    def test_channel_closure_forces_route_to_other_branch(self):
        from path_planner.map_config import make_default_map
        from path_planner.planner import plan_route

        plan_map = make_default_map()
        self.assertIsNotNone(plan_map.add_channel_closure((1200.0, 600.0)))
        result = plan_route(plan_map, (1200.0, 200.0), (1200.0, 2200.0))
        self.assertTrue(result.success)
        self.assertEqual(result.reason, "绕行")

    def test_goal_inside_fixed_region_reports_no_path(self):
        from path_planner.map_config import make_default_map
        from path_planner.planner import plan_route

        result = plan_route(make_default_map(), (150.0, 1200.0), (700.0, 1700.0))
        self.assertFalse(result.success)

    def test_path_length_is_positive_for_successful_route(self):
        from path_planner.map_config import make_default_map
        from path_planner.planner import plan_route

        result = plan_route(make_default_map(), (150.0, 1200.0), (2250.0, 1200.0))
        self.assertGreater(result.length_mm, 0.0)

    def test_start_is_rejected_when_chassis_would_extend_outside_map(self):
        from path_planner.map_config import make_default_map
        from path_planner.planner import plan_route

        result = plan_route(make_default_map(), (100.0, 100.0), (2250.0, 150.0))
        self.assertFalse(result.success)
        self.assertEqual(result.reason, "起点位置无法完整容纳底盘")

    def test_route_shortcuts_safe_grid_staircase_into_one_diagonal(self):
        from path_planner.map_config import make_default_map
        from path_planner.planner import plan_route

        result = plan_route(make_default_map(), (280.0, 1200.0),
                            (1200.0, 2100.0))

        self.assertTrue(result.success)
        # The final 25 mm + 25 mm grid correction is safe as one diagonal
        # segment and should not become two extra steering decisions.
        self.assertEqual(result.path_mm[-2:], [(1175.0, 2075.0),
                                               (1200.0, 2100.0)])
        self.assertLess(result.length_mm, 1820.0)


if __name__ == "__main__":
    unittest.main()
