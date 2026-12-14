"""入口移动旋转的业务边界、真实帧与局部扫掠回退。"""
from dataclasses import replace
from unittest.mock import patch
import unittest
from path_planner.map_config import make_default_map
from path_planner.mission import plan_task_route, _apply_entry_rotations
from path_planner.export import build_route_document
from path_planner.model import Rect
from path_planner.route_transfer import encode_route_frames, decode_route_frames, RouteTransferError


class EntryRotationTests(unittest.TestCase):
    def setUp(self):
        # 移动旋转是显式试验功能；本组继续验证v5兼容及故障回退。
        enabled=patch('path_planner.mission.MISSION_ENTRY_ROTATE_ENABLE',True)
        enabled.start()
        self.addCleanup(enabled.stop)

    def test_real_routes_merge_only_required_work_heading_turns(self):
        for start in ((165,170),(2235,170)):
            for goal in ((165,170),(2235,170)):
                with self.subTest(start=start,goal=goal):
                    route=plan_task_route(make_default_map(),start,None,goal)
                    self.assertTrue(route.success,route.reason)
                    entries=[p for p in route.execution_waypoints if p.entry_length_mm]
                    self.assertEqual([p.stage for p in entries],['BATCH1_RAW','BATCH1_ROUGH','BATCH2_ROUGH'])
                    for p in entries:
                        i=route.execution_waypoints.index(p)
                        before,after=route.execution_waypoints[i-1],route.execution_waypoints[i+1]
                        self.assertIn('ENTRY_ROTATE',p.flags)
                        self.assertNotIn('APPROACH',p.flags)
                        self.assertEqual(p.action,'NONE')
                        self.assertEqual(before.acceptance_mm,5)
                        self.assertIn('APPROACH',after.flags)
                        self.assertEqual(after.yaw_deg,p.yaw_deg)
                    for stage in ('BATCH1_ROUGH','BATCH2_ROUGH'):
                        points=[p for p in route.execution_waypoints if p.stage==stage]
                        self.assertEqual(points[0].point_mm,(1990,1155))
                        self.assertIn('STOP_ACTION',points[0].flags)
                        self.assertEqual(points[0].yaw_deg,90)
                        self.assertIn('TURN_IN_PLACE',points[1].flags)
                    self.assertEqual([p.action for p in route.execution_waypoints if p.action!='NONE'],
                        ['SCAN_QR','PICK_RAW','PLACE_ROUGH','PLACE_STORAGE','PICK_RAW','PLACE_ROUGH','PLACE_STORAGE','FINISH'])

    def test_wire_v5_json_v4_roundtrip_and_old_versions_cannot_reinterpret_entry(self):
        doc=build_route_document(plan_task_route(make_default_map(),(165,170)))
        self.assertEqual(doc['version'],4)
        frames=encode_route_frames(doc)
        self.assertEqual(frames[0].payload[0],5)
        self.assertTrue(all(len(f.payload)+7<=128 for f in frames))
        decoded=decode_route_frames(frames)
        self.assertEqual([p['entry_length_mm'] for p in decoded.waypoints],
                         [p['entry_length_mm'] for p in doc['waypoints']])
        for version in (2,3):
            with self.assertRaises(RouteTransferError):encode_route_frames(dict(doc,version=version))

    def test_old_json_v3_and_v4_geometry_stays_compatible(self):
        with patch('path_planner.mission.MISSION_ENTRY_ROTATE_ENABLE',False):
            doc=build_route_document(plan_task_route(make_default_map(),(165,170)))
        self.assertEqual(doc['version'],3)
        self.assertEqual(encode_route_frames(doc)[0].payload[0],4)

    def test_old_wire_reserved_bit_cannot_become_entry_rotation(self):
        from path_planner.route_transfer import encode_waypoint, decode_waypoint
        with patch('path_planner.mission.MISSION_ENTRY_ROTATE_ENABLE',False):
            doc=build_route_document(plan_task_route(make_default_map(),(165,170)))
        wire=bytearray(encode_waypoint(doc['waypoints'][0],extended=True))
        wire[16]|=0x40
        decoded=decode_waypoint(wire,0)
        self.assertNotIn('ENTRY_ROTATE',decoded['flags'])
        self.assertEqual(decoded['entry_length_mm'],0)

    def test_body_collision_rejects_entry_without_deleting_original_turn(self):
        with patch('path_planner.mission.MISSION_ENTRY_ROTATE_ENABLE',False):
            route=plan_task_route(make_default_map(),(165,170))
        m=make_default_map()
        m.forbidden_rects.append(Rect(570,1060,620,1080))
        result,reason=_apply_entry_rotations(m,route.execution_waypoints)
        rough=[p for p in result if p.stage=='BATCH1_ROUGH']
        self.assertTrue(any('TURN_IN_PLACE' in p.flags and 'APPROACH' in p.flags for p in rough))
        self.assertIn('保留原地转向',reason)
        self.assertIn('车身扫掠受阻',reason)

    def test_insufficient_length_keeps_turn_and_reports_actual_available_length(self):
        with patch('path_planner.mission.MISSION_ENTRY_ROTATE_LENGTHS_MM',(500,)):
            route=plan_task_route(make_default_map(),(165,170))
        self.assertTrue(route.success,route.reason)
        self.assertFalse(any(p.entry_length_mm for p in route.execution_waypoints if p.stage=='BATCH1_RAW'))
        self.assertRegex(route.reason,r'BATCH1_RAW入口移动旋转保留原地转向：前段\d+mm不足')
        self.assertTrue(any('TURN_IN_PLACE' in p.flags and p.stage=='BATCH1_RAW'
                            for p in route.execution_waypoints))

    def test_short_and_closed_detours_preserve_actions_and_explain_result(self):
        m=make_default_map();m.add_channel_closure((1200,1200))
        route=plan_task_route(m,(165,170))
        self.assertTrue(route.success,route.reason)
        self.assertFalse(any(p.entry_length_mm for p in route.execution_waypoints))
        self.assertEqual(sum(p.action=='PLACE_ROUGH' for p in route.execution_waypoints),2)


if __name__=='__main__':unittest.main()
