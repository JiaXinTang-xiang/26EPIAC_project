"""长横移改轴向行驶，保留扫码姿态、短对位和真实封路门禁。"""
from math import cos, sin, radians
import unittest
from path_planner.map_config import make_default_map
from path_planner.mission import plan_task_route
from path_planner.export import build_route_document
from path_planner.route_transfer import encode_route_frames, decode_route_frames
from path_planner.planner_config import MISSION_LATERAL_DIRECTION_RATIO


class LongLateralTests(unittest.TestCase):
    def test_all_stages_and_closures_stop_every_lateral_leg_in_real_wire(self):
        for start in ((165,170),(2235,170)):
            for closure in (None,(650,150),(1750,150),(1200,1200),(1200,1650)):
                with self.subTest(start=start,closure=closure):
                    m=make_default_map()
                    if closure:m.add_channel_closure(closure)
                    route=plan_task_route(m,start)
                    self.assertTrue(route.success,route.reason)
                    points=decode_route_frames(encode_route_frames(build_route_document(route))).waypoints
                    previous=start
                    for p in points:
                        dx,dy=p['x_mm']-previous[0],p['y_mm']-previous[1]
                        length=(dx*dx+dy*dy)**.5
                        side=abs(-sin(radians(p['yaw_deg']))*dx+cos(radians(p['yaw_deg']))*dy)
                        if (length>1 and side/length>=MISSION_LATERAL_DIRECTION_RATIO and not p['corner_radius_mm']
                                and not p['entry_length_mm'] and 'TURN_IN_PLACE' not in p['flags']):
                            self.assertIn('STOP_ACTION',p['flags'],p)
                            self.assertNotIn('PASS_THROUGH',p['flags'],p)
                            self.assertLessEqual(p['acceptance_mm'],10,p)
                        previous=p['x_mm'],p['y_mm']

    def test_qr_detour_no_long_sideways_run_and_preserves_scan_heading(self):
        for start, obstacle, work_yaw in (((165,170),(650,150),0),
                                         ((2235,170),(1750,150),180)):
            with self.subTest(start=start):
                m=make_default_map();self.assertIsNotNone(m.add_channel_closure(obstacle))
                route=plan_task_route(m,start)
                self.assertTrue(route.success,route.reason)
                points=decode_route_frames(encode_route_frames(build_route_document(route))).waypoints
                previous=start
                for p in points:
                    if p['stage_id']!=1:break
                    delta=(p['x_mm']-previous[0],p['y_mm']-previous[1])
                    side=-sin(radians(p['yaw_deg']))*delta[0]+cos(radians(p['yaw_deg']))*delta[1]
                    if not p['corner_radius_mm']:
                        self.assertLessEqual(abs(side),200.1,(p,side))
                    previous=(p['x_mm'],p['y_mm'])
                self.assertEqual(next(p['yaw_deg'] for p in points if p['action']=='SCAN_QR'),work_yaw)
                self.assertEqual([p.action for p in route.execution_waypoints if p.action!='NONE'],
                    ['SCAN_QR','PICK_RAW','PLACE_ROUGH','PLACE_STORAGE','PICK_RAW','PLACE_ROUGH','PLACE_STORAGE','FINISH'])
                self.assertIn('长横移',route.reason)

    def test_default_short_qr_settle_and_raw_100mm_departure_survive(self):
        for start in ((165,170),(2235,170)):
            route=plan_task_route(make_default_map(),start)
            scan=next(p for p in route.execution_waypoints if p.action=='SCAN_QR')
            from path_planner.planner_config import MISSION_DEBUG_QR_APPROACH_POINT_MM
            self.assertEqual(scan.point_mm,MISSION_DEBUG_QR_APPROACH_POINT_MM)
            self.assertEqual(sum(p.stage_id==1 and 'TURN_IN_PLACE' in p.flags
                                 for p in route.execution_waypoints),0)
            for i,p in enumerate(route.execution_waypoints):
                if p.action=='PICK_RAW':
                    depart=route.execution_waypoints[i+1]
                    self.assertEqual(depart.point_mm,(1990,1155))
                    self.assertEqual(depart.yaw_deg,90)
                    self.assertIn('STOP_ACTION',depart.flags)
