"""正式入口采用到点转向，机械预备和原料离场仍有独立业务边界。"""
import unittest
from math import radians,cos,sin
from path_planner.map_config import make_default_map
from path_planner.mission import plan_task_route
from path_planner.route_transfer import decode_route_frames,encode_route_frames
from path_planner.export import build_route_document

class ServiceEntryPolicyTests(unittest.TestCase):
    def test_qr_turn_aligns_before_narrow_approach_and_large_corners_cover_dynamic_reserve(self):
        from path_planner.corners import corner_poses,line_poses
        from path_planner.planner_config import MISSION_TRANSIT_CORNER_TRACK_RESERVE_MM, MISSION_TRANSIT_CORNER_YAW_RESERVE_DEG
        for start in ((165,170),(2235,170)):
            r=plan_task_route(make_default_map(),start)
            points=r.execution_waypoints
            scan=next(i for i,p in enumerate(points) if p.action=='SCAN_QR')
            self.assertEqual(points[scan].acceptance_mm,10)
            self.assertEqual(points[scan+1].acceptance_mm,10)
            self.assertEqual(points[scan+1].point_mm,points[scan].point_mm)
            m=make_default_map()
            for p in points:
                if not p.corner_radius_mm or p.stage_id==2:continue
                poses=corner_poses(p.point_mm,p.yaw_deg,p.corner_radius_mm,p.corner_sweep_deg,p.motion=='REVERSE')
                from math import radians,cos,sin
                offset=180 if p.motion=='REVERSE' else 0
                v=(cos(radians(p.yaw_deg+offset)),sin(radians(p.yaw_deg+offset)))
                end=(p.point_mm[0]+300*v[0],p.point_mm[1]+300*v[1])
                poses+=line_poses(p.point_mm,end,p.yaw_deg)
                for xy,yaw in poses:
                    for d in (-MISSION_TRANSIT_CORNER_YAW_RESERVE_DEG,0,MISSION_TRANSIT_CORNER_YAW_RESERVE_DEG):
                        self.assertTrue(m.can_place_oriented_robot(xy,yaw+d,
                            5+MISSION_TRANSIT_CORNER_TRACK_RESERVE_MM,safety_margin_mm=0),(p.stage,xy,yaw,d))

    def test_both_docks_preserve_large_corners_and_rotate_before_preparation(self):
        for start in ((165,170),(2235,170)):
            with self.subTest(start=start):
                route=plan_task_route(make_default_map(),start)
                self.assertTrue(route.success,route.reason)
                points=decode_route_frames(encode_route_frames(build_route_document(route))).waypoints
                self.assertFalse(any(p['entry_length_mm'] for p in points))
                self.assertGreaterEqual(sum(p['corner_radius_mm']>0 for p in points),5)
                self.assertIn('耗时更长',route.reason)
                for stage,action in ((2,'PICK_RAW'),(3,'PLACE_ROUGH'),(6,'PLACE_ROUGH')):
                    index=next(i for i,p in enumerate(points) if p['stage_id']==stage and p['action']==action)
                    before,turn=points[index-2:index]
                    self.assertIn('TURN_IN_PLACE',turn['flags'])
                    self.assertIn('APPROACH',turn['flags'])
                    self.assertNotIn('APPROACH',before['flags'])
                    self.assertEqual(turn['yaw_deg'],points[index]['yaw_deg'])
                    if stage==2:
                        from path_planner.mission import _raw_entry_staging_point
                        self.assertEqual((turn['x_mm'],turn['y_mm']),_raw_entry_staging_point((2090,1155)))
                        self.assertLessEqual(before['acceptance_mm'],10)
                        self.assertLessEqual(turn['acceptance_mm'],10)
                self.assertEqual([p['action'] for p in points if p['action']!='NONE'],
                    ['SCAN_QR','PICK_RAW','PLACE_ROUGH','PLACE_STORAGE','PICK_RAW','PLACE_ROUGH','PLACE_STORAGE','FINISH'])

    def test_raw_turn_sweep_covers_ten_mm_radial_arrival_error(self):
        m=make_default_map();r=plan_task_route(m,(165,170))
        turn=next(p for p in r.execution_waypoints if p.stage_id==2 and 'TURN_IN_PLACE' in p.flags and 'APPROACH' in p.flags)
        for angle in range(0,360,30):
            pos=(turn.point_mm[0]+10*cos(radians(angle)),turn.point_mm[1]+10*sin(radians(angle)))
            for yaw in range(91):
                self.assertTrue(m.can_place_oriented_robot(pos,yaw,5,safety_margin_mm=0),(pos,yaw))
