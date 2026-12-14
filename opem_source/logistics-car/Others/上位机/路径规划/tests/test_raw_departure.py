import unittest
from unittest.mock import patch

from path_planner.export import build_route_document
from path_planner.map_config import make_default_map
from path_planner.mission import plan_task_route, _choose_raw_departure_leg
from path_planner.model import Rect
from path_planner.route_transfer import decode_route_frames, encode_route_frames


class RawDepartureTests(unittest.TestCase):
    def assert_raw_departures(self, result):
        self.assertTrue(result.success, result.reason)
        raw_indices = [index for index, waypoint in enumerate(result.execution_waypoints)
                       if waypoint.action == "PICK_RAW"]
        self.assertEqual(len(raw_indices), 2)
        for index in raw_indices:
            raw = result.execution_waypoints[index]
            departure = result.execution_waypoints[index + 1]
            with self.subTest(batch=raw.action_arg):
                self.assertEqual(departure.point_mm,
                                 (raw.point_mm[0] - 100.0, raw.point_mm[1]))
                self.assertEqual(departure.yaw_deg, raw.yaw_deg)
                self.assertEqual(departure.turn_deg, 0.0)
                self.assertEqual(departure.action, "NONE")
                self.assertIn("STOP_ACTION", departure.flags)
                self.assertNotIn("PASS_THROUGH", departure.flags)
                self.assertNotIn("TURN_IN_PLACE", departure.flags)
                self.assertLessEqual(departure.acceptance_mm, 10)
                first_turn = result.execution_waypoints[index + 2]
                self.assertIn("TURN_IN_PLACE", first_turn.flags)
                self.assertEqual(first_turn.point_mm, departure.point_mm)
                self.assertEqual(first_turn.yaw_deg, 180.0)

    def test_both_batches_leave_laterally_before_turning_from_either_start(self):
        for start in ((165.0, 170.0), (2235.0, 170.0)):
            for task in (None, "156+123+516+231"):
                with self.subTest(start=start, task=task):
                    result = plan_task_route(make_default_map(), start, task, start)
                    self.assert_raw_departures(result)
                    self.assertEqual([point.action for point in result.waypoints], [
                        "SCAN_QR", "PICK_RAW", "PLACE_ROUGH", "PLACE_STORAGE",
                        "PICK_RAW", "PLACE_ROUGH", "PLACE_STORAGE", "FINISH",
                    ])

    def test_route_preview_contains_safe_outward_segment(self):
        plan_map = make_default_map()
        result = plan_task_route(plan_map, (165.0, 170.0))
        self.assertTrue(result.success, result.reason)
        for leg in (result.legs[2], result.legs[5]):
            start, departure = leg.path_mm[:2]
            self.assertEqual(departure, (start[0] - 100.0, start[1]))
            for step in range(21):
                self.assertTrue(plan_map.can_place_robot(
                    (start[0] - 100.0 * step / 20, start[1])))

    def test_collinear_corridor_keeps_departure_as_a_separate_stop(self):
        # 离场点与后续直线共线时也不能被路径压缩合并，必须先横移停稳。
        with patch("path_planner.mission.MISSION_DEBUG_RAW_APPROACH_POINT_MM",
                   (2090.0, 1200.0)):
            result = plan_task_route(make_default_map(), (165.0, 170.0))
        self.assert_raw_departures(result)
        for index, raw in enumerate(result.execution_waypoints):
            if raw.action == "PICK_RAW":
                departure, turn = result.execution_waypoints[index + 1:index + 3]
                self.assertEqual(turn.point_mm, departure.point_mm)
                self.assertIn("TURN_IN_PLACE", turn.flags)

    def test_route_transfer_preserves_the_stop_before_rotation(self):
        result = plan_task_route(make_default_map(), (165.0, 170.0))
        decoded = decode_route_frames(encode_route_frames(
            build_route_document(result), route_id=23))
        for index, raw in enumerate(decoded.waypoints):
            if raw["action"] == "PICK_RAW":
                departure = decoded.waypoints[index + 1]
                self.assertEqual(departure["x_mm"], raw["x_mm"] - 100)
                self.assertEqual(departure["y_mm"], raw["y_mm"])
                self.assertEqual(departure["yaw_deg"], raw["yaw_deg"])
                self.assertIn("STOP_ACTION", departure["flags"])
                self.assertNotIn("PASS_THROUGH", departure["flags"])
                self.assertLessEqual(departure["acceptance_mm"], 10)
                turn = decoded.waypoints[index + 2]
                self.assertEqual((turn["x_mm"], turn["y_mm"]),
                                 (departure["x_mm"], departure["y_mm"]))
                self.assertIn("TURN_IN_PLACE", turn["flags"])

    def test_larger_departure_setting_still_forbids_turning_before_translation(self):
        # 超过通用短平移阈值时仍须先横移，不能重新插入原料点原地旋转。
        with patch("path_planner.mission.MISSION_RAW_DEPARTURE_DISTANCE_MM", 150.0):
            result = plan_task_route(make_default_map(), (165.0, 170.0))
        self.assertTrue(result.success, result.reason)
        for index, raw in enumerate(result.execution_waypoints):
            if raw.action == "PICK_RAW":
                departure = result.execution_waypoints[index + 1]
                self.assertEqual(departure.point_mm,
                                 (raw.point_mm[0] - 150.0, raw.point_mm[1]))
                self.assertEqual(departure.yaw_deg, raw.yaw_deg)
                self.assertNotIn("TURN_IN_PLACE", departure.flags)
                self.assertIn("STOP_ACTION", departure.flags)

    def test_blocked_outward_segment_fails_instead_of_turning_at_raw_area(self):
        plan_map = make_default_map()
        # 障碍不占用原料作业点，但会侵入横移后的底盘包络。
        plan_map.forbidden_rects.append(Rect(1900.0, 1140.0, 1920.0, 1170.0))
        self.assertTrue(plan_map.can_place_robot((2090.0, 1155.0)))
        # 直接核对离场门禁；完整任务也可能先在新增进场待靠点发现同一障碍。
        departure = _choose_raw_departure_leg(plan_map, (2090.0,1155.0), (285.0,1200.0))
        self.assertFalse(departure.success)
        self.assertIn("原料区横移离场", departure.reason)
        result = plan_task_route(plan_map, (165.0, 170.0))
        self.assertFalse(result.success)
        self.assertIn("扫掠受阻", result.reason)
        self.assertEqual(result.execution_waypoints, [])
