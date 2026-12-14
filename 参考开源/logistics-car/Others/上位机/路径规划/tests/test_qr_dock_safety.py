"""QR docking tolerance and complete corner approach envelopes."""
from dataclasses import replace
from pathlib import Path
import re
import unittest
from unittest.mock import patch

from path_planner import planner_config as config
from path_planner.corners import corner_geometry, line_poses
from path_planner.export import build_route_document
from path_planner.map_config import make_default_map
from path_planner.mission import ExecutionWaypoint, _apply_transit_corners, plan_task_route
from path_planner.route_transfer import encode_route_frames, decode_route_frames


class QrDockSafetyTests(unittest.TestCase):
    def test_planner_and_firmware_tolerances_match(self):
        root = Path(__file__).resolve().parents[4]
        def value(filename, name):
            source = (root/'User/Config'/filename).read_text(encoding='utf-8')
            match = re.search(r'^#define\s+'+name+r'\s+([\d.]+)', source, re.M)
            self.assertIsNotNone(match, name)
            return float(match[1])
        self.assertEqual(config.MISSION_QR_STOP_ACCEPTANCE_MM,
                         value('mission_config.h','MISSION_QR_DOCK_ACCEPTANCE_MM'))
        self.assertEqual(config.MISSION_CORNER_APPROACH_TRACK_RESERVE_MM,
                         value('navigation_config.h','FIELD_NAV_CORNER_ALIGN_ENTER_MM'))
        self.assertEqual(config.MISSION_CORNER_APPROACH_YAW_RESERVE_DEG,
                         value('navigation_config.h','FIELD_NAV_CORNER_ALIGN_YAW_DEG'))
        self.assertEqual(config.MISSION_CORNER_PRESTEER_MAX_MM,
                         value('navigation_config.h','FIELD_NAV_CORNER_PRESTEER_MAX_MM'))
        self.assertEqual(config.MISSION_CORNER_PRESTEER_YAW_DEG,
                         value('navigation_config.h','FIELD_NAV_CORNER_PRESTEER_YAW_DEG'))

    def test_raw_turntable_rectangle_checks_include_circle(self):
        from path_planner.mission import _qr_raw_pivot_obstacles_clear
        m=make_default_map()
        self.assertFalse(_qr_raw_pivot_obstacles_clear(m,(2320,1155),90,5))
        self.assertTrue(_qr_raw_pivot_obstacles_clear(m,(2110,1155),90,5))

    def test_wide_prior_dock_is_rejected_but_precise_dock_keeps_early_corner(self):
        def point(xy,yaw,flags,acceptance=10):
            return ExecutionWaypoint(xy,yaw,12000,acceptance,flags,'NONE',0,2,'BATCH1_RAW','FORWARD')
        points = [point((1160,375),0,('STOP_ACTION',)),
                  point((2110,375),0,('PASS_THROUGH',)),
                  point((2110,375),90,('TURN_IN_PLACE',)),
                  point((2110,1075),90,('PASS_THROUGH','APPROACH'))]
        with patch('path_planner.mission.MISSION_TRANSIT_CORNER_RADII_MM',(120,)), \
             patch('path_planner.mission.MISSION_CORNER_VERTEX_SHIFTS_MM',(-10,)):
            precise,reason = _apply_transit_corners(make_default_map(),points)
            self.assertTrue(any(p.corner_radius_mm for p in precise),reason)
            wide = [replace(points[0],acceptance_mm=40),*points[1:]]
            result,reason = _apply_transit_corners(make_default_map(),wide)
            self.assertEqual(result,wide)
            self.assertIn('接近段实体扫掠受阻',reason)

    def test_both_scan_sides_encoded_tolerance_and_full_departure_error_band(self):
        # Check default central pivot and bottom-right detour with actual wire points.
        for start in ((165,170),(2235,170)):
            for closure in (None,(1200,1200),(1700,1200)):
                with self.subTest(start=start,closure=closure):
                    m=make_default_map()
                    if closure:m.add_channel_closure(closure)
                    route=plan_task_route(m,start)
                    self.assertTrue(route.success,route.reason)
                    wire=decode_route_frames(encode_route_frames(build_route_document(route))).waypoints
                    scan=next(p for p in wire if p['action']=='SCAN_QR')
                    self.assertEqual(scan['acceptance_mm'],config.MISSION_QR_STOP_ACCEPTANCE_MM)
                    self.assertEqual((scan['x_mm'],scan['y_mm']),config.MISSION_DEBUG_QR_APPROACH_POINT_MM)
                    self.assertIn('STOP_ACTION',scan['flags'])
                    self.assertNotIn('PASS_THROUGH',scan['flags'])
                    if closure is None:
                        self.assertTrue(any(p.corner_radius_mm for p in route.execution_waypoints))
                        continue
                    points=route.execution_waypoints
                    qr=next(i for i,p in enumerate(points) if p.action=='SCAN_QR')
                    arc=points[qr+1]
                    self.assertGreater(arc.corner_radius_mm,0)
                    entry,_,_,_=corner_geometry(arc.point_mm,arc.yaw_deg,arc.corner_radius_mm,
                                                arc.corner_sweep_deg,arc.motion=='REVERSE')
                    self.assertLess(entry[0],1990)
                    margin=(config.MISSION_QR_RAW_PIVOT_BODY_MARGIN_MM+
                            config.MISSION_QR_RAW_PIVOT_SAMPLE_MM/2)
                    collision_map=replace(m,closures=[])
                    # Actual accepted scan square, both signs of cross/yaw error.
                    a=scan['acceptance_mm']
                    for dx,dy in ((-a,-a),(-a,a),(a,-a),(a,a)):
                        for yaw in (-config.MISSION_CORNER_APPROACH_YAW_RESERVE_DEG,0,
                                     config.MISSION_CORNER_APPROACH_YAW_RESERVE_DEG):
                            for xy,_ in line_poses(points[qr].point_mm,entry,0,step_mm=2):
                                self.assertTrue(collision_map.can_place_oriented_robot(
                                    (xy[0]+dx,xy[1]+dy),yaw,margin,safety_margin_mm=0))
                    # Retain the evidence that the legacy error band really is unsafe.
                    self.assertFalse(collision_map.can_place_oriented_robot(
                        (1500,415),2,config.MISSION_QR_RAW_PIVOT_BODY_MARGIN_MM,safety_margin_mm=0))


if __name__ == '__main__':
    unittest.main()
