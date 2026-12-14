"""扫码直达不逐点停，绕行用真实通道圆角，保留实体与业务门禁。"""
import unittest
from math import hypot, radians, sin, cos
from unittest.mock import patch
from path_planner.map_config import make_default_map
from path_planner.mission import plan_task_route, _stop_lateral_translations, ExecutionWaypoint
from path_planner.export import build_route_document
from path_planner.route_transfer import encode_route_frames, decode_route_frames
from path_planner.corners import line_poses
from path_planner.planner_config import (
    MISSION_LATERAL_DIRECTION_RATIO, MISSION_DEBUG_QR_APPROACH_POINT_MM,
    MISSION_QR_STOP_ACCEPTANCE_MM,
)


class QrTransitRoutingTests(unittest.TestCase):
    def wire(self, route):
        return decode_route_frames(encode_route_frames(build_route_document(route))).waypoints

    def test_direct_both_sides_only_stop_at_scan_and_ignore_unrelated_closure(self):
        for start, yaw, unrelated in (((165,170),0,(1750,150)), ((2235,170),180,(650,150))):
            for obstacle in (None, unrelated):
                with self.subTest(start=start, obstacle=obstacle):
                    m=make_default_map()
                    if obstacle:m.add_channel_closure(obstacle)
                    route=plan_task_route(m,start)
                    self.assertTrue(route.success,route.reason)
                    qr=[p for p in self.wire(route) if p['stage_id']==1]
                    self.assertEqual(len(qr),1)
                    self.assertEqual((qr[0]['x_mm'],qr[0]['y_mm'],qr[0]['yaw_deg']), (*MISSION_DEBUG_QR_APPROACH_POINT_MM,yaw))
                    self.assertEqual(qr[0]['action'],'SCAN_QR')
                    self.assertEqual(qr[0]['acceptance_mm'],MISSION_QR_STOP_ACCEPTANCE_MM)
                    self.assertIn('STOP_ACTION',qr[0]['flags'])
                    self.assertEqual(route.legs[0].path_mm,[start,MISSION_DEBUG_QR_APPROACH_POINT_MM])
                    self.assertTrue(all(m.can_place_oriented_robot(xy,yaw,1,safety_margin_mm=0)
                                        for xy,_ in line_poses(start,MISSION_DEBUG_QR_APPROACH_POINT_MM,yaw)))

    def test_blocked_direct_uses_safe_corners_or_explained_turns_and_no_long_lateral(self):
        for start, obstacle, work_yaw in (((165,170),(650,150),0), ((2235,170),(1750,150),180)):
            with self.subTest(start=start):
                m=make_default_map();closure=m.add_channel_closure(obstacle)
                route=plan_task_route(m,start)
                self.assertTrue(route.success,route.reason)
                qr=[p for p in self.wire(route) if p['stage_id']==1]
                arcs=[p for p in qr if p['corner_radius_mm']]
                self.assertLessEqual(len(arcs),2)
                if len(arcs)<2:
                    self.assertIn('保留停车转向：',route.reason)
                    self.assertIn('扫掠受阻',route.reason)
                self.assertFalse(any(closure.barrier.contains(xy) for xy in route.legs[0].path_mm))
                previous=start
                for p in qr:
                    dx,dy=p['x_mm']-previous[0],p['y_mm']-previous[1]
                    side=abs(-sin(radians(p['yaw_deg']))*dx+cos(radians(p['yaw_deg']))*dy)
                    if not p['corner_radius_mm'] and 'TURN_IN_PLACE' not in p['flags']:
                        self.assertLessEqual(side,200.1,p)
                        if hypot(dx,dy)>1 and side/hypot(dx,dy)>=MISSION_LATERAL_DIRECTION_RATIO:
                            self.assertIn('STOP_ACTION',p['flags'])
                    previous=p['x_mm'],p['y_mm']
                self.assertEqual(qr[-1]['action'],'SCAN_QR')
                self.assertEqual(qr[-1]['yaw_deg'],work_yaw)
                self.assertIn('扫码绕行',route.reason)

    def test_forward_diagonal_keeps_pass_while_real_sideways_stops(self):
        def point(x,y):
            return ExecutionWaypoint((x,y),0,12000,100,('PASS_THROUGH',),'NONE',0,1,'QR_SCAN','FORWARD')
        diagonal=point(1400,1100)  # 相对(500,500)前向900/侧向600，前向主导。
        result,_=_stop_lateral_translations([diagonal],(500,500))
        self.assertIn('PASS_THROUGH',result[0].flags)
        sideways=point(1400,1600)
        result,_=_stop_lateral_translations([diagonal,sideways],(500,500))
        self.assertTrue(all('STOP_ACTION' in p.flags and p.acceptance_mm<=10 for p in result))

    def test_no_turn_space_reports_fallback_without_reopening_closure(self):
        m=make_default_map();m.add_channel_closure((650,150))
        with patch('path_planner.mission.MISSION_QR_TRANSIT_TURN_ACCEPTANCE_MM',200):
            route=plan_task_route(m,(165,170))
        self.assertTrue(route.success,route.reason)
        self.assertIn('无安全转身扫掠',route.reason)
        self.assertFalse(any(p.corner_radius_mm for p in route.execution_waypoints if p.stage_id==1))
        self.assertTrue(all('STOP_ACTION' in p.flags for p in route.execution_waypoints
                            if p.stage_id==1 and p.action!='NONE'))
