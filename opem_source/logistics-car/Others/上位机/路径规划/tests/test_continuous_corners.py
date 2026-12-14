"""正式任务通行圆角；验证真实执行路线及业务边界。"""
from dataclasses import replace
from math import hypot, cos, sin, radians
import unittest
from path_planner.map_config import make_default_map
from path_planner.mission import plan_task_route, ExecutionWaypoint
from path_planner.corners import corner_geometry, corner_poses


class ContinuousCornersTests(unittest.TestCase):
    def _bottom_right_fixture(self):
        def point(xy, yaw, flags):
            return ExecutionWaypoint(xy, yaw, 12000, 10, flags, 'NONE', 0, 2,
                                     'BATCH1_RAW', 'FORWARD')
        return [point((1160,375),0,('STOP_ACTION',)),
                point((2110,375),0,('PASS_THROUGH',)),
                point((2110,375),90,('TURN_IN_PLACE',)),
                point((2110,1075),90,('PASS_THROUGH','APPROACH'))]

    def test_boundary_rejects_late_wide_arc_in_all_four_corners_and_reverse(self):
        from unittest.mock import patch
        from path_planner.mission import _apply_transit_corners
        from path_planner.planner_config import MISSION_TRANSIT_CORNER_BOUNDARY_RESERVE_MM
        for angle in (0,90,180,270):
            a = radians(angle)
            for reverse in (False,True):
                with self.subTest(angle=angle, reverse=reverse):
                    points=[]
                    for p in self._bottom_right_fixture():
                        x,y=p.point_mm[0]-1200,p.point_mm[1]-1200
                        points.append(replace(p,
                            point_mm=(1200+x*cos(a)-y*sin(a),1200+x*sin(a)+y*cos(a)),
                            yaw_deg=p.yaw_deg+angle+(180 if reverse else 0),
                            motion='REVERSE' if reverse else 'FORWARD',
                            flags=p.flags+(('REVERSE',) if reverse else ())))
                    # 旧R200/+80方案名义扫掠通过，却把实体纠偏空间推到场外。
                    m=make_default_map()
                    # 暂存长条不具备四向对称性，此处只核对四角共有的场界和黄块。
                    # 保留固件兼容尺寸检查，以此对称地图作为本次参考场地。
                    m.forbidden_rects=[r for r in m.forbidden_rects if r.y_min_mm!=2250]
                    with patch('path_planner.mission.MISSION_TRANSIT_CORNER_RADII_MM',(200,)), \
                         patch('path_planner.mission.MISSION_CORNER_VERTEX_SHIFTS_MM',(80,)), \
                         patch('path_planner.map_config.make_default_map',return_value=m):
                        with patch('path_planner.mission.MISSION_TRANSIT_CORNER_BOUNDARY_RESERVE_MM',0):
                            unsafe,_ = _apply_transit_corners(m,points)
                        self.assertTrue(any(p.corner_radius_mm for p in unsafe))
                        result,reason = _apply_transit_corners(m,points)
                    self.assertEqual(result,points)
                    self.assertIn('场界纠偏余量不足',reason)
                    self.assertGreaterEqual(MISSION_TRANSIT_CORNER_BOUNDARY_RESERVE_MM,90)

    def test_actual_entry_priority_avoids_later_shift_for_same_radius(self):
        from unittest.mock import patch
        from path_planner.mission import _apply_transit_corners
        with patch('path_planner.mission.MISSION_TRANSIT_CORNER_RADII_MM',(120,)), \
             patch('path_planner.mission.MISSION_CORNER_VERTEX_SHIFTS_MM',(0,-10)):
            result,reason = _apply_transit_corners(make_default_map(),self._bottom_right_fixture())
        arc=next(p for p in result if p.corner_radius_mm)
        entry,_,_,_=corner_geometry(arc.point_mm,arc.yaw_deg,arc.corner_radius_mm,arc.corner_sweep_deg)
        self.assertAlmostEqual(entry[0],1980)
        self.assertLess(entry[0],1990)  # 旧R200/+80方案入口X=1990。
        self.assertLess(arc.point_mm[0],2110)

    def test_qr_detour_both_starts_and_all_transit_arcs_keep_boundary_recovery_room(self):
        from path_planner.export import build_route_document
        from path_planner.route_transfer import encode_route_frames, decode_route_frames
        from path_planner.corners import line_poses
        from path_planner.planner_config import (
            MISSION_TRANSIT_CORNER_BOUNDARY_RESERVE_MM,
            MISSION_QR_RAW_PIVOT_BODY_MARGIN_MM,
            MISSION_QR_RAW_PIVOT_EXIT_LIMIT_MM,
        )
        for start in ((165,170),(2235,170)):
            for closure in ((1200,1200),(1700,1200)):
                with self.subTest(start=start, closure=closure):
                    m=make_default_map();m.add_channel_closure(closure)
                    route=plan_task_route(m,start)
                    self.assertTrue(route.success,route.reason)
                    wire=decode_route_frames(encode_route_frames(build_route_document(route))).waypoints
                    qr=next(i for i,p in enumerate(wire) if p['action']=='SCAN_QR')
                    raw=next(i for i,p in enumerate(wire) if p['action']=='PICK_RAW')
                    arc=next(p for p in route.execution_waypoints[qr+1:raw] if p.corner_radius_mm)
                    self.assertLessEqual(arc.corner_radius_mm,120)
                    entry,_,_,_=corner_geometry(arc.point_mm,arc.yaw_deg,arc.corner_radius_mm,arc.corner_sweep_deg,arc.motion=='REVERSE')
                    self.assertLess(entry[0],1990)
                    self.assertLessEqual(arc.point_mm[0],2110)
                    body_radius=hypot(m.config.robot_length_mm,m.config.robot_width_mm)/2
                    reserve=MISSION_TRANSIT_CORNER_BOUNDARY_RESERVE_MM+MISSION_QR_RAW_PIVOT_BODY_MARGIN_MM
                    # 顺着整条真实执行航点核对，出口延长与合流都不重置到原折角。
                    for i,p in enumerate(route.execution_waypoints):
                        if not p.corner_radius_mm:
                            continue
                        poses=corner_poses(p.point_mm,p.yaw_deg,p.corner_radius_mm,p.corner_sweep_deg,p.motion=='REVERSE')
                        _,_,_,v=corner_geometry(p.point_mm,p.yaw_deg,p.corner_radius_mm,p.corner_sweep_deg,p.motion=='REVERSE')
                        exit_end=tuple(p.point_mm[j]+v[j]*MISSION_QR_RAW_PIVOT_EXIT_LIMIT_MM for j in (0,1))
                        poses+=line_poses(p.point_mm,exit_end,p.yaw_deg)
                        after=route.execution_waypoints[i+1]
                        if ('APPROACH' not in after.flags and 'STOP_ACTION' not in after.flags
                                and after.action=='NONE' and not after.corner_radius_mm
                                and hypot(after.point_mm[0]-p.point_mm[0],
                                          after.point_mm[1]-p.point_mm[1])<=410):
                            poses+=line_poses(p.point_mm,after.point_mm,p.yaw_deg)
                        for (x,y),_ in poses:
                            self.assertGreater(min(x,y,m.config.width_mm-x,m.config.height_mm-y),body_radius+reserve)
                    self.assertEqual([p['action'] for p in wire if p['action']!='NONE'],
                                     ['SCAN_QR','PICK_RAW','PLACE_ROUGH','PLACE_STORAGE',
                                      'PICK_RAW','PLACE_ROUGH','PLACE_STORAGE','FINISH'])
                    self.assertAlmostEqual(wire[qr+1]['x_mm'],arc.point_mm[0])
                    self.assertEqual(wire[qr+1]['corner_radius_mm'],arc.corner_radius_mm)

    def test_shifted_exit_checks_early_handoff_merge_as_well_as_300mm_correction(self):
        from unittest.mock import patch
        from path_planner.mission import _apply_transit_corners
        from path_planner.model import Rect
        def point(xy, yaw, flags):
            return ExecutionWaypoint(xy, yaw, 12000, 50, flags, 'NONE', 0, 8,
                                     'FINISH', 'REVERSE')
        points = [point((1030,2010),180,('PASS_THROUGH','REVERSE')),
                  point((2000,2010),180,('PASS_THROUGH','REVERSE')),
                  point((2000,2010),90,('TURN_IN_PLACE','REVERSE')),
                  point((2000,900),90,('PASS_THROUGH','REVERSE'))]
        m = make_default_map()
        # 最迟交接的合流线安全，但较早交接的斜线会扫到这块附加实体。
        m.forbidden_rects.append(Rect(1870,1540,1872,1542))
        with patch('path_planner.mission.MISSION_TRANSIT_CORNER_RADII_MM',(240,)), \
             patch('path_planner.mission.MISSION_CORNER_VERTEX_SHIFTS_MM',(40,)), \
             patch('path_planner.mission.MISSION_TRANSIT_CORNER_TRACK_RESERVE_MM',0), \
             patch('path_planner.mission.MISSION_TRANSIT_CORNER_YAW_RESERVE_DEG',10):
            result, reason = _apply_transit_corners(m, points)
        self.assertEqual(result, points)
        self.assertIn('出口修正或合流段实体扫掠受阻', reason)

    def _corner_fixture(self):
        def p(xy,yaw,flags,motion='REVERSE'):
            return ExecutionWaypoint(xy,yaw,12000,50,flags,'NONE',0,4,'BATCH1_STORAGE',motion)
        return [p((300,1200),-90,('PASS_THROUGH','REVERSE')),
                p((300,2010),-90,('REVERSE','STOP_ACTION')),
                p((300,2010),180,('TURN_IN_PLACE',)),
                p((1030,2010),180,('PASS_THROUGH','APPROACH','REVERSE'))]

    def test_short_segment_collision_and_heading_mismatch_report_reason_and_preserve_points(self):
        from path_planner.mission import _apply_transit_corners
        from path_planner.model import Rect
        for mode in ('short','collision','heading','action'):
            with self.subTest(mode=mode):
                m=make_default_map();points=self._corner_fixture()
                if mode=='short':points[-1]=replace(points[-1],point_mm=(600,2010))
                elif mode=='collision':m.forbidden_rects.append(Rect(310,1800,330,1820))
                elif mode=='heading':points[2]=replace(points[2],yaw_deg=-90)
                else:points[1]=replace(points[1],action='PICK_RAW')
                result,reason=_apply_transit_corners(m,points)
                self.assertEqual(result,points)
                self.assertIn('保留停车转向',reason)
                self.assertIn({'short':'直段不足','collision':'扫掠受阻',
                               'heading':'航向','action':'业务'}[mode],reason)

    def test_closures_keep_global_channel_bans_and_never_mutate_map(self):
        from path_planner.corners import execution_path
        for center in ((1200,1200),(1200,1650),(650,1200),(1700,1200),(1200,650)):
            with self.subTest(center=center):
                m=make_default_map();closure=m.add_channel_closure(center)
                self.assertIsNotNone(closure)
                blockers=list(m.all_blocking_rects())
                route=plan_task_route(m,(165,170))
                if center == (1200,650):
                    self.assertFalse(route.success)
                    self.assertIn('无法完整容纳底盘',route.reason)
                    self.assertFalse(route.execution_waypoints)
                    continue
                self.assertTrue(route.success,route.reason)
                self.assertEqual(m.all_blocking_rects(),blockers)
                # 全局选路依旧避开整个封路矩形；不能以圆形实物代替通道封闭。
                for leg in route.legs:
                    self.assertFalse(any(closure.barrier.contains(p) for p in leg.path_mm))
                self.assertTrue(any('PIVOT_BR_CW' in p.flags for p in route.execution_waypoints))

    def test_real_routes_both_origins_and_destinations_keep_actions_and_multiple_arcs(self):
        for start in ((165, 170), (2235, 170)):
            for goal in ((165, 170), (2235, 170)):
                with self.subTest(start=start, goal=goal):
                    route = plan_task_route(make_default_map(), start, None, goal)
                    self.assertTrue(route.success, route.reason)
                    arcs = [p for p in route.execution_waypoints if 'PIVOT_BR_CW' in p.flags]
                    self.assertGreaterEqual(len(arcs), 5)
                    self.assertEqual([p.action for p in route.execution_waypoints if p.action != 'NONE'],
                                     ['SCAN_QR', 'PICK_RAW', 'PLACE_ROUGH', 'PLACE_STORAGE',
                                      'PICK_RAW', 'PLACE_ROUGH', 'PLACE_STORAGE', 'FINISH'])
                    from path_planner.planner_config import (
                        MISSION_DEBUG_QR_APPROACH_POINT_MM,
                        MISSION_QR_RAW_PIVOT_LANE_SHIFT_MM,
                        MISSION_QR_RAW_PIVOT_RADIUS_MM,
                    )
                    self.assertEqual(arcs[0].point_mm,
                        (MISSION_DEBUG_QR_APPROACH_POINT_MM[0]+
                         MISSION_QR_RAW_PIVOT_LANE_SHIFT_MM+MISSION_QR_RAW_PIVOT_RADIUS_MM,1200))
                    self.assertEqual(arcs[0].corner_radius_mm, 240)
                    for p in arcs:
                        self.assertEqual(p.action, 'NONE')
                        self.assertNotIn('APPROACH', p.flags)
                        self.assertNotIn('TURN_IN_PLACE', p.flags)
                        self.assertNotIn('STOP_ACTION', p.flags)
                    for stage in ('BATCH1_STORAGE', 'BATCH2_STORAGE'):
                        self.assertTrue(any(p.stage == stage and p.motion == 'REVERSE' for p in arcs))
                    for i,p in enumerate(route.execution_waypoints):
                        if p.action == 'PICK_RAW':
                            leave = route.execution_waypoints[i+1]
                            self.assertEqual(leave.point_mm, (p.point_mm[0]-100, p.point_mm[1]))
                            self.assertEqual(leave.yaw_deg, p.yaw_deg)
                            self.assertIn('STOP_ACTION', leave.flags)
                            self.assertIn('TURN_IN_PLACE', route.execution_waypoints[i+2].flags)

    def test_top_anchors_are_bypassed_and_corner_sweep_uses_actual_reverse_yaw(self):
        route = plan_task_route(make_default_map(), (165,170))
        for stage in ('BATCH1_STORAGE', 'BATCH2_STORAGE', 'BATCH2_RAW', 'FINISH'):
            points = [p for p in route.execution_waypoints if p.stage == stage]
            self.assertTrue(any('PIVOT_BR_CW' in p.flags for p in points), stage)
            self.assertFalse(any(p.point_mm in ((300,1950),(2000,1950)) for p in points))
        for p in route.execution_waypoints:
            if 'PIVOT_BR_CW' not in p.flags:
                continue
            entry, center, u, v = corner_geometry(p.point_mm,p.yaw_deg,p.corner_radius_mm,
                                                  p.corner_sweep_deg,p.motion == 'REVERSE')
            poses = corner_poses(p.point_mm,p.yaw_deg,p.corner_radius_mm,p.corner_sweep_deg,p.motion == 'REVERSE')
            self.assertLess(hypot(poses[0][0][0]-entry[0],poses[0][0][1]-entry[1]),1e-6)
            self.assertTrue(all(make_default_map().can_place_oriented_robot(xy,yaw,safety_margin_mm=0)
                                for xy,yaw in poses))

    def test_new_json_and_binary_semantics_roundtrip_reject_ambiguous_old_corner(self):
        from path_planner.export import build_route_document
        from path_planner.route_transfer import encode_route_frames, decode_route_frames, RouteTransferError
        doc = build_route_document(plan_task_route(make_default_map(), (165,170)))
        self.assertEqual(doc['version'],3)
        frames = encode_route_frames(doc)
        self.assertEqual(frames[0].payload[0],4)
        self.assertTrue(all(len(f.payload)+7 <= 128 for f in frames))
        decoded = decode_route_frames(frames)
        self.assertEqual([p['corner_radius_mm'] for p in decoded.waypoints],
                         [p['corner_radius_mm'] for p in doc['waypoints']])
        doc['version'] = 2
        with self.assertRaises(RouteTransferError):
            encode_route_frames(doc)


if __name__ == '__main__':
    unittest.main()
