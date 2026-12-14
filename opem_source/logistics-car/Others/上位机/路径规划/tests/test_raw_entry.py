"""实际任务、传输和实体扫掠验证原料入口的最后一次移动为横移。"""
from math import hypot, cos, sin, radians
from dataclasses import replace
from pathlib import Path
import re
import unittest

from path_planner import planner_config as config
from path_planner.corners import line_poses
from path_planner.export import build_route_document
from path_planner.map_config import make_default_map
from path_planner.mission import (
    plan_task_route, _raw_lateral_entry_leg, _qr_raw_pivot_obstacles_clear,
)
from path_planner.model import Rect
from path_planner.planner import PlanningResult
from path_planner.route_transfer import encode_route_frames, decode_route_frames


class RawEntryTests(unittest.TestCase):
    def test_both_batches_and_origins_use_lateral_final_leg_with_closures(self):
        for origin in ((165, 170), (2235, 170)):
            for closure in (None, (1200, 1200), (1700, 1200)):
                with self.subTest(origin=origin, closure=closure):
                    m = make_default_map()
                    if closure:
                        m.add_channel_closure(closure)
                    blockers = list(m.all_blocking_rects())
                    route = plan_task_route(m, origin)
                    self.assertTrue(route.success, route.reason)
                    self.assertEqual(blockers, m.all_blocking_rects())
                    wire = decode_route_frames(encode_route_frames(build_route_document(route))).waypoints
                    raw_indices = [i for i, p in enumerate(wire) if p['action'] == 'PICK_RAW']
                    self.assertEqual(len(raw_indices), 2)
                    for i in raw_indices:
                        staging, work = wire[i-1:i+1]
                        self.assertEqual(work['y_mm'], staging['y_mm'])
                        self.assertEqual(work['x_mm']-staging['x_mm'], config.MISSION_RAW_ENTRY_LATERAL_MM)
                        self.assertEqual(work['yaw_deg'], config.MISSION_DEBUG_RAW_APPROACH_YAW_DEG)
                        self.assertEqual(staging['yaw_deg'], work['yaw_deg'])
                        self.assertIn('APPROACH', staging['flags'])
                        self.assertTrue('STOP_ACTION' in staging['flags'] or 'TURN_IN_PLACE' in staging['flags'])
                        self.assertIn('STOP_ACTION', work['flags'])
                        self.assertLessEqual(staging['acceptance_mm'], config.MISSION_RAW_ENTRY_ACCEPTANCE_MM)
                        self.assertLessEqual(work['acceptance_mm'], config.MISSION_RAW_ENTRY_ACCEPTANCE_MM)
                        self.assertNotIn('TURN_IN_PLACE', work['flags'])
                        self.assertEqual((work['x_mm'], work['y_mm']), config.MISSION_DEBUG_RAW_APPROACH_POINT_MM)
                        if (closure or work['stage_id'] == 5) and 'TURN_IN_PLACE' not in staging['flags']:
                            # 侧通道过渡不插入转身或提前停车；唯一必要停车在横移起点。
                            self.assertEqual(wire[i-2]['yaw_deg'], work['yaw_deg'])
                            self.assertIn('PASS_THROUGH', wire[i-2]['flags'])
                            self.assertNotIn('TURN_IN_PLACE', staging['flags'])
                        if 'TURN_IN_PLACE' in staging['flags']:
                            before = wire[i-2]
                            self.assertEqual((before['x_mm'], before['y_mm']),
                                             (staging['x_mm'], staging['y_mm']))
                            # 另一侧起点可倒车进入；转到工作航向仍须覆盖完整转身。
                            # 同既有局部转身策略，封路圆形实物独立校验，平移仍避开整通道。
                            rotation_map = replace(m, closures=[])
                            for angle in range(0, 360, 30):
                                pos = (staging['x_mm']+10*cos(radians(angle)),
                                       staging['y_mm']+10*sin(radians(angle)))
                                for yaw in range(-90, 91, 2):
                                    self.assertTrue(rotation_map.can_place_oriented_robot(pos, yaw, 5, safety_margin_mm=0))
                                    self.assertTrue(_qr_raw_pivot_obstacles_clear(m, pos, yaw, 5))
                        for xy, yaw in line_poses((staging['x_mm'], staging['y_mm']),
                                                 (work['x_mm'], work['y_mm']), work['yaw_deg']):
                            margin = 5+hypot(work['acceptance_mm'], work['acceptance_mm'])+1
                            for d in (-2, 0, 2):
                                self.assertTrue(m.can_place_oriented_robot(xy, yaw+d, margin, safety_margin_mm=0))
                                self.assertTrue(_qr_raw_pivot_obstacles_clear(m, xy, yaw+d, margin))
                    if closure:
                        first_leg = route.legs[1]
                        self.assertIn((config.MISSION_RAW_SIDE_CORRIDOR_X_MM,
                                       config.MISSION_DEBUG_QR_APPROACH_POINT_MM[1]), first_leg.path_mm)

    def test_blocked_entry_rejected_and_failed_global_route_not_replaced(self):
        m = make_default_map()
        goal = config.MISSION_DEBUG_RAW_APPROACH_POINT_MM
        base = PlanningResult(True, [(1150,375),(2110,375),(2110,1155),goal], 0, 'global')
        self.assertTrue(_raw_lateral_entry_leg(m, base, goal).success)
        m.forbidden_rects.append(Rect(2010,1145,2030,1165))
        blocked = _raw_lateral_entry_leg(m, base, goal)
        self.assertFalse(blocked.success)
        self.assertFalse(blocked.path_mm)
        failed = PlanningResult(False, [], 0, 'closed channel')
        self.assertIs(_raw_lateral_entry_leg(m, failed, goal), failed)

    def test_presteer_budget_matches_firmware(self):
        project = Path(__file__).resolve().parents[4]
        source = (project/'User/Config/navigation_config.h').read_text(encoding='utf-8')
        for suffix in ('MS', 'MAX_MM', 'YAW_DEG'):
            name = 'FIELD_NAV_RAW_CORNER_PRESTEER_'+suffix
            value = re.search(r'^#define\s+'+name+r'\s+([\d.]+)', source, re.M)
            self.assertIsNotNone(value, name)
            self.assertEqual(float(value.group(1)), getattr(config, 'MISSION_RAW_CORNER_PRESTEER_'+suffix))
