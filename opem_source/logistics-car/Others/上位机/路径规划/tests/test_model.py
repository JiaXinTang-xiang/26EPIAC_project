import unittest


class PlannerMapModelTests(unittest.TestCase):
    def test_competition_map_uses_requested_start_zone_orientation(self):
        from path_planner.map_config import make_default_map

        plan_map = make_default_map()
        self.assertEqual(plan_map.config.width_mm, 2400)
        self.assertEqual(plan_map.config.height_mm, 2400)
        self.assertTrue(plan_map.station_regions["启停区2"].contains((150.0, 150.0)))
        self.assertTrue(plan_map.station_regions["启停区1"].contains((2250.0, 150.0)))

    def test_competition_map_has_chinese_station_labels_and_ring_centers(self):
        from path_planner.map_config import make_default_map

        plan_map = make_default_map()
        for name in ("二维码区", "粗加工区", "暂存区"):
            self.assertIn(name, plan_map.station_regions)
        self.assertIn("原料区", plan_map.semicircle_regions)
        self.assertNotIn("原料区", plan_map.station_regions)
        self.assertNotIn("原料区", plan_map.ring_centers)
        self.assertNotIn("暂存区1", plan_map.station_regions)
        self.assertNotIn("暂存区2", plan_map.station_regions)
        self.assertEqual(len(plan_map.ring_centers["粗加工区"]), 3)

    def test_rotated_station_dimensions_match_competition_drawing(self):
        from path_planner.map_config import make_default_map

        plan_map = make_default_map()
        self.assertEqual(plan_map.station_regions["二维码区"],
                         plan_map.station_regions["二维码区"].__class__(1050, 0, 1350, 50))
        self.assertEqual(plan_map.station_regions["粗加工区"],
                         plan_map.station_regions["粗加工区"].__class__(0, 910, 150, 1490))
        self.assertEqual(plan_map.station_regions["暂存区"],
                         plan_map.station_regions["暂存区"].__class__(910, 2250, 1490, 2400))

    def test_yellow_forbidden_blocks_are_symmetric_450_mm_squares(self):
        from path_planner.map_config import make_default_map

        plan_map = make_default_map()
        self.assertEqual(
            plan_map.forbidden_rects[:4],
            [
                plan_map.forbidden_rects[0].__class__(550, 1400, 1000, 1850),
                plan_map.forbidden_rects[0].__class__(1400, 1400, 1850, 1850),
                plan_map.forbidden_rects[0].__class__(550, 550, 1000, 1000),
                plan_map.forbidden_rects[0].__class__(1400, 550, 1850, 1000),
            ],
        )

    def test_station_centres_use_midpoint_of_1100_to_1300_range(self):
        from path_planner.map_config import make_default_map

        plan_map = make_default_map()
        self.assertEqual(plan_map.ring_centers["粗加工区"],
                         [(75.0, 1050.0), (75.0, 1200.0), (75.0, 1350.0)])
        self.assertEqual(plan_map.ring_centers["暂存区"],
                         [(1050.0, 2325.0), (1200.0, 2325.0), (1350.0, 2325.0)])

    def test_robot_footprint_uses_260_by_270_chassis(self):
        from path_planner.map_config import make_default_map

        plan_map = make_default_map()
        footprint = plan_map.robot_footprint((1200.0, 1200.0))
        self.assertEqual(footprint.x_max_mm - footprint.x_min_mm, 260.0)
        self.assertEqual(footprint.y_max_mm - footprint.y_min_mm, 270.0)
        self.assertFalse(plan_map.can_place_robot((100.0, 100.0)))
        self.assertTrue(plan_map.can_place_robot((150.0, 150.0)))

    def test_raw_material_area_is_inward_facing_semicircle(self):
        from path_planner.map_config import make_default_map

        raw_area = make_default_map().semicircle_regions["原料区"]
        self.assertEqual(raw_area.center_mm, (2470.0, 1200.0))
        self.assertEqual(raw_area.radius_mm, 150.0)
        self.assertTrue(raw_area.contains((2320.0, 1200.0)))
        self.assertFalse(raw_area.contains((2310.0, 1200.0)))
        self.assertFalse(raw_area.contains((2500.0, 1200.0)))

    def test_default_map_contains_four_yellow_and_one_storage_forbidden_region(self):
        from path_planner.map_config import make_default_map

        plan_map = make_default_map()
        self.assertEqual(len(plan_map.forbidden_rects), 5)

    def test_upper_yellow_blocks_match_drawing_height(self):
        from path_planner.map_config import make_default_map

        plan_map = make_default_map()
        self.assertTrue(plan_map.point_in_forbidden_area((700.0, 1800.0)))
        self.assertFalse(plan_map.point_in_forbidden_area((700.0, 1900.0)))

    def test_obstacle_click_is_rejected_inside_station_approach_region(self):
        from path_planner.map_config import make_default_map

        plan_map = make_default_map()
        self.assertFalse(plan_map.is_allowed_obstacle_point((1200.0, 2250.0)))

    def test_channel_closure_is_removed_by_nearby_point(self):
        from path_planner.map_config import make_default_map

        plan_map = make_default_map()
        closure = plan_map.add_channel_closure((1200.0, 600.0))
        self.assertIsNotNone(closure)
        self.assertEqual(len(plan_map.closures), 1)
        self.assertTrue(plan_map.remove_closure_at((1200.0, 605.0)))
        self.assertEqual(len(plan_map.closures), 0)

    def test_obstacle_is_allowed_in_open_area_outside_channels(self):
        from path_planner.map_config import make_default_map

        plan_map = make_default_map()
        self.assertTrue(plan_map.is_allowed_obstacle_point((1200.0, 1200.0)))
        obstacle = plan_map.add_channel_closure((1200.0, 1200.0))
        self.assertIsNotNone(obstacle)
        self.assertEqual(obstacle.channel_id, "free")

    def test_obstacle_is_rejected_near_processing_and_raw_material_areas(self):
        from path_planner.map_config import make_default_map

        plan_map = make_default_map()
        self.assertFalse(plan_map.is_allowed_obstacle_point((300.0, 1200.0)))
        self.assertFalse(plan_map.is_allowed_obstacle_point((1200.0, 2100.0)))
        self.assertFalse(plan_map.is_allowed_obstacle_point((2050.0, 1200.0)))

    def test_start_and_goal_centres_are_clamped_inside_start_zones(self):
        from path_planner.map_config import make_default_map

        plan_map = make_default_map()
        for zone in ("启停区1", "启停区2"):
            center = plan_map.clamp_robot_center_to_station((0.0, 0.0), zone)
            self.assertTrue(plan_map.robot_fits_station(center, zone))
            self.assertTrue(plan_map.station_regions[zone].contains(center))
        self.assertFalse(plan_map.robot_fits_station((1000.0, 1000.0), "启停区1"))


if __name__ == "__main__":
    unittest.main()
