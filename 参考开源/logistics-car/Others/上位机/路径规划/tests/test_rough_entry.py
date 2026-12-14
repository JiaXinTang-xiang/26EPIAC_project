"""粗加工入口先在安全点完成转向，再准备机械并进行末端平移。"""
import unittest

from path_planner.export import build_route_document
from path_planner.map_config import make_default_map
from path_planner.mission import plan_task_route
from path_planner.model import Rect
from path_planner.route_transfer import decode_route_frames, encode_route_frames


class RoughEntryTests(unittest.TestCase):
    def test_both_batches_turn_before_preparation_and_terminal_translation(self):
        for start in ((165.0, 170.0), (2235.0, 170.0)):
            result = plan_task_route(make_default_map(), start)
            self.assertTrue(result.success, result.reason)
            entries = [(index, point) for index, point in enumerate(result.execution_waypoints)
                       if point.action == "PLACE_ROUGH"]
            self.assertEqual(len(entries), 2)
            for index, action in entries:
                with self.subTest(start=start, batch=action.action_arg):
                    arrival, turn = result.execution_waypoints[index - 2:index]
                    self.assertEqual(turn.point_mm, (385.0, 1200.0))
                    self.assertNotIn("ENTRY_ROTATE", arrival.flags)
                    self.assertIn("TURN_IN_PLACE", turn.flags)
                    self.assertEqual(turn.yaw_deg, action.yaw_deg)
                    self.assertNotIn("APPROACH", arrival.flags)
                    self.assertIn("APPROACH", turn.flags)
                    self.assertLessEqual(turn.acceptance_mm, 25)
                    self.assertLessEqual(arrival.acceptance_mm,25)
                    self.assertEqual(action.point_mm, (285.0, 1200.0))
                    self.assertEqual(action.yaw_deg, -90.0)
                    self.assertIn("STOP_ACTION", action.flags)
                    self.assertEqual(arrival.yaw_deg,180)
                    self.assertEqual(arrival.point_mm,turn.point_mm)

    def test_rotation_checks_corner_clearance_and_position_tolerance(self):
        plan_map = make_default_map()
        # 405/1200 处轴向外廓不碰黄色区，转向仍须检查对角和到位误差。
        self.assertTrue(plan_map.can_rotate_robot((405.0, 1200.0), 25))
        self.assertFalse(plan_map.can_rotate_robot((405.0, 1200.0), 40))
        self.assertFalse(plan_map.can_rotate_robot((170.0, 1200.0), 25))
        self.assertFalse(plan_map.can_rotate_robot((405.0, 1200.0), -1))

    def test_unsafe_rotation_fails_even_when_translation_footprint_fits(self):
        from unittest.mock import patch
        plan_map = make_default_map()
        # 该障碍只侵入粗加工入口转向扫掠，不占用默认平移路径的车体外廓。
        plan_map.forbidden_rects.append(Rect(550.0, 1370.0, 560.0, 1380.0))
        with patch('path_planner.mission.MISSION_ENTRY_ROTATE_ENABLE',False):
            result = plan_task_route(plan_map, (165.0, 170.0))
        self.assertFalse(result.success)
        self.assertIn("粗加工入口转向空间不足", result.reason)
        self.assertEqual(result.execution_waypoints, [])

    def test_route_encoding_preserves_turn_preparation_and_action_order(self):
        result = plan_task_route(make_default_map(), (165.0, 170.0))
        decoded = decode_route_frames(encode_route_frames(build_route_document(result), route_id=24))
        for index, action in enumerate(decoded.waypoints):
            if action["action"] == "PLACE_ROUGH":
                turn = decoded.waypoints[index - 1]
                self.assertNotIn("ENTRY_ROTATE",decoded.waypoints[index-2]['flags'])
                self.assertIn("TURN_IN_PLACE", turn["flags"])
                self.assertIn("APPROACH", turn["flags"])
                self.assertEqual((turn["x_mm"], turn["y_mm"]), (385, 1200))
                self.assertEqual((action["x_mm"], action["y_mm"]), (285, 1200))


if __name__ == "__main__":
    unittest.main()
