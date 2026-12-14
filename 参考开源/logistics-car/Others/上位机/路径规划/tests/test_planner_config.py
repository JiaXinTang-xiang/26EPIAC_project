import unittest


class PlannerConfigTests(unittest.TestCase):
    def test_tunable_values_have_one_central_source(self):
        from path_planner import planner_config as config
        from path_planner.heading import SHORT_TRANSLATION_MM
        from path_planner.mission import (
            APPROACH_DISTANCE_MM,
            STORAGE_SECOND_MIN_TIMEOUT_MS,
        )
        from path_planner.planner import SAFETY_SAMPLE_MM, SHORT_JUNCTION_MM
        from path_planner.gui import PathPlannerApp
        from path_planner.model import MapConfig
        from path_planner.serial_transport import SerialTransport

        self.assertEqual(APPROACH_DISTANCE_MM, config.MISSION_APPROACH_DISTANCE_MM)
        self.assertEqual(STORAGE_SECOND_MIN_TIMEOUT_MS,
                         config.MISSION_STORAGE_SECOND_MIN_TIMEOUT_MS)
        self.assertEqual(SHORT_TRANSLATION_MM, config.PLANNER_SHORT_TRANSLATION_MM)
        self.assertEqual(SHORT_JUNCTION_MM, config.PLANNER_SHORT_JUNCTION_MM)
        self.assertEqual(SAFETY_SAMPLE_MM, config.PLANNER_SAFETY_SAMPLE_MM)
        self.assertEqual(PathPlannerApp.CANVAS_SIZE, config.GUI_CANVAS_SIZE)
        self.assertEqual(SerialTransport.ROUTE_INTER_FRAME_DELAY_S,
                         config.SERIAL_ROUTE_INTER_FRAME_DELAY_S)
        defaults = MapConfig()
        self.assertEqual(defaults.width_mm, config.MAP_WIDTH_MM)
        self.assertEqual(defaults.robot_length_mm, config.MAP_ROBOT_LENGTH_MM)
        from path_planner.map_config import make_default_map
        from path_planner.mission import _storage_transit_y
        plan_map = make_default_map()
        transit_y = _storage_transit_y(plan_map)
        strip = plan_map.forbidden_rects[-1]
        upper_block = next(
            rect for rect in plan_map.forbidden_rects
            if rect.y_min_mm == 1400.0 and rect.x_min_mm == 550.0
        )
        footprint = plan_map.robot_footprint((1200.0, transit_y))
        self.assertLessEqual(
            footprint.y_max_mm + config.MISSION_STORAGE_TRANSIT_CLEARANCE_MM,
            strip.y_min_mm,
        )
        self.assertLessEqual(
            transit_y,
            max(point[1] for point in config.MISSION_DEBUG_STORAGE_APPROACH_POINTS_MM) +
            config.MISSION_STORAGE_TRANSIT_Y_OFFSET_MM,
        )
        self.assertEqual(
            transit_y,
            upper_block.y_max_mm + config.MISSION_STORAGE_TRANSIT_BODY_HALF_LENGTH_MM +
            config.MAP_SAFETY_MARGIN_MM,
        )

    def test_rough_rebase_uses_measured_ring_two_approach_point(self):
        from path_planner import planner_config as config
        self.assertEqual(config.MISSION_ROUGH_RING2_REBASE_POINT_MM,
                         config.MISSION_DEBUG_ROUGH_APPROACH_POINTS_MM[1])
        self.assertEqual(config.MISSION_ROUGH_RING2_REBASE_YAW_DEG,
                         config.MISSION_DEBUG_ROUGH_APPROACH_YAW_DEG)

    def test_storage_rebase_and_entry_tolerances_are_configured(self):
        from path_planner import planner_config as config
        self.assertEqual(config.MISSION_STORAGE_RING2_REBASE_POINT_MM,
                         config.MISSION_DEBUG_STORAGE_APPROACH_POINTS_MM[1])
        self.assertEqual(config.MISSION_STORAGE_RING2_REBASE_YAW_DEG,
                         config.MISSION_DEBUG_STORAGE_APPROACH_YAW_DEG)
        from path_planner.map_config import make_default_map
        from path_planner.mission import _build_waypoints, TaskCode
        waypoints = _build_waypoints(
            make_default_map(),
            TaskCode((1, 1, 1), (2, 2, 2), (1, 1, 1), (2, 2, 2)),
            0.0, (165.0, 170.0), 0.0,
        )
        self.assertEqual(waypoints[3].yaw_deg,
                         config.MISSION_DEBUG_STORAGE_APPROACH_YAW_DEG)
        self.assertLess(config.MISSION_STORAGE_PASS_THROUGH_ACCEPTANCE_MM,
                        config.MISSION_PASS_THROUGH_ACCEPTANCE_MM)
        self.assertLess(config.MISSION_STORAGE_TURN_ACCEPTANCE_MM,
                        config.MISSION_STOP_ACCEPTANCE_MM)

    def test_firmware_rebase_matches_planned_action_and_debug_coordinates(self):
        """视觉对中重设位姿必须采用规划动作点，防止跨端标定漂移。"""
        from pathlib import Path
        import re
        from path_planner import planner_config as config
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        root = Path(__file__).resolve().parents[4]
        header = (root / 'User/Config/mission_config.h').read_text(encoding='utf-8')
        route = plan_task_route(make_default_map(), (165.0, 170.0))
        self.assertTrue(route.success, route.reason)
        for area, action, point, yaw in (
            ('ROUGH', 'PLACE_ROUGH', config.MISSION_DEBUG_ROUGH_APPROACH_POINTS_MM[1], -90.0),
            ('STORAGE', 'PLACE_STORAGE', config.MISSION_DEBUG_STORAGE_APPROACH_POINTS_MM[1], 180.0),
        ):
            with self.subTest(area=area):
                values = []
                for suffix in ('X_MM', 'Y_MM', 'YAW_DEG'):
                    match = re.search(r'^#define\s+MISSION_' + area +
                                      r'_RING2_REBASE_' + suffix + r'\s+\(?(-?[\d.]+)f',
                                      header, re.MULTILINE)
                    self.assertIsNotNone(match, suffix)
                    values.append(float(match.group(1)))
                self.assertEqual(values, [*point, yaw])
                actions = [p for p in route.execution_waypoints if p.action == action]
                self.assertEqual(len(actions), 2)
                self.assertTrue(all(p.point_mm == point and p.yaw_deg == yaw for p in actions))

    def test_storage_keepout_strip_is_a_central_map_parameter(self):
        from path_planner import planner_config as config
        from path_planner.map_config import make_default_map

        rect = config.MAP_STORAGE_KEEP_OUT_RECT_MM
        self.assertEqual(len(rect), 4)
        self.assertLess(rect[0], rect[2])
        self.assertLess(rect[1], rect[3])
        self.assertTrue(make_default_map().point_in_forbidden_area((1200.0, 2325.0)))

    def test_storage_route_targets_use_latest_configured_approach_points(self):
        from path_planner import planner_config as config
        from path_planner.map_config import make_default_map
        from path_planner.mission import _storage_target

        plan_map = make_default_map()
        for ring in (1, 2, 3):
            self.assertEqual(
                _storage_target(plan_map, ring),
                config.MISSION_DEBUG_STORAGE_APPROACH_POINTS_MM[ring - 1],
            )


if __name__ == "__main__":
    unittest.main()
