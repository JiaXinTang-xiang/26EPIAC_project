import unittest
from math import atan2, degrees, hypot


class QrPivotTrialTests(unittest.TestCase):
    def setUp(self):
        # 本组只验证扫码稳定弯；通行圆角由独立全程测试覆盖。
        from unittest.mock import patch
        switch=patch('path_planner.mission.MISSION_TRANSIT_CORNER_ENABLE',False)
        switch.start()
        self.addCleanup(switch.stop)

    def test_remote_closures_do_not_disable_qr_corner_for_either_start(self):
        """复现截图的北通道及右下封路；它们不侵入扫码后右弯范围。"""
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        for start in ((165.0, 170.0), (2235.0, 170.0)):
            with self.subTest(start=start):
                plan_map = make_default_map()
                for center in ((1200.0, 1650.0), (1690.0, 340.0)):
                    self.assertIsNotNone(plan_map.add_channel_closure(center))
                result = plan_task_route(plan_map, start, None, start)
                self.assertTrue(result.success, result.reason)
                self.assertEqual(sum("PIVOT_BR_CW" in p.flags
                                     for p in result.execution_waypoints), 1, result.reason)
                self.assertIn("启用", result.reason)

    def test_obstacles_outside_actual_body_sweep_do_not_reject_corner(self):
        from unittest.mock import patch
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route, _apply_qr_raw_pivot
        from path_planner.model import Rect
        plan_map = make_default_map()
        with patch("path_planner.mission.MISSION_QR_RAW_PIVOT_ENABLE", False):
            original = plan_task_route(plan_map, (165., 170.), None, (165., 170.)).execution_waypoints
        # 远端新增实体不改变下位机固定实体保护的局部适用性。
        plan_map.forbidden_rects.append(Rect(1550, 200, 1800, 450))
        points, reason = _apply_qr_raw_pivot(plan_map, original)
        self.assertTrue(any("PIVOT_BR_CW" in p.flags for p in points), reason)
        # 仅靠近原90mm纠偏范围，未触及名义车身；按用户要求仍生成圆角。
        plan_map.forbidden_rects.append(Rect(1200, 1450, 1250, 1470))
        points, reason = _apply_qr_raw_pivot(plan_map, original)
        self.assertTrue(any("PIVOT_BR_CW" in p.flags for p in points), reason)

    def test_channel_marker_uses_fifty_mm_circle_for_corner_only(self):
        """红块仍用于整通道绕行，圆角碰撞只看中心直径50mm圆形实物。"""
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        for start in ((165., 170.), (2235., 170.)):
            with self.subTest(start=start):
                plan_map = make_default_map()
                closure = plan_map.add_channel_closure((1200, 1500))
                self.assertIsNotNone(closure)
                self.assertEqual(closure.barrier.x_max_mm - closure.barrier.x_min_mm, 400)
                self.assertEqual(closure.barrier.y_max_mm - closure.barrier.y_min_mm, 300)
                blockers = list(plan_map.all_blocking_rects())
                result = plan_task_route(plan_map, start, None, start)
                self.assertTrue(result.success, result.reason)
                self.assertTrue(any("PIVOT_BR_CW" in p.flags for p in result.execution_waypoints), result.reason)
                self.assertEqual(plan_map.all_blocking_rects(), blockers)
                # 暂存行程仍绕过被标记的北通道，不能因为实物很小就重新开放。
                storage_leg = result.legs[3].path_mm
                self.assertFalse(any(closure.barrier.contains(p) for p in storage_leg))

    def test_physical_circle_on_corner_sweep_still_rejects(self):
        from unittest.mock import patch
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route, _apply_qr_raw_pivot
        plan_map = make_default_map()
        with patch("path_planner.mission.MISSION_QR_RAW_PIVOT_ENABLE", False):
            original = plan_task_route(plan_map, (165., 170.), None, (165., 170.)).execution_waypoints
        self.assertIsNotNone(plan_map.add_channel_closure((1200, 1150)))
        points, reason = _apply_qr_raw_pivot(plan_map, original)
        self.assertEqual(points, original)
        self.assertIn("受阻", reason)

    def test_round_obstacle_checks_true_circle_edges_corners_and_rotated_body(self):
        """直径50mm圆与车边相切须拒绝，角外留隙可过，不能用50mm方块误拒。"""
        from math import cos, sin, radians
        from path_planner.map_config import make_default_map
        from path_planner.mission import _qr_raw_pivot_obstacles_clear
        from path_planner.model import ChannelClosure, Rect
        plan_map = make_default_map()
        center = (1500., 1200.)
        # 局部坐标：车长半长135mm、车宽半宽130mm；圆半径25mm。
        for yaw in (0., 45., 90.):
            a = radians(yaw)
            for dx, dy, margin, clear in ((160., 0., 0., False), (160.1, 0., 0., True),
                    (160.1, 0., 1., False), (155., 150., 0., True), (152., 147., 0., False)):
                with self.subTest(yaw=yaw, offset=(dx, dy), margin=margin):
                    obstacle = (center[0]+dx*cos(a)-dy*sin(a), center[1]+dx*sin(a)+dy*cos(a))
                    # 大红块只作封路标记；此测试单独核对标记中心圆形与车身的几何关系。
                    plan_map.closures = [ChannelClosure("test", obstacle, Rect(0, 0, 400, 300))]
                    self.assertEqual(_qr_raw_pivot_obstacles_clear(plan_map, center, yaw, margin), clear)

    def test_changed_fixed_map_or_body_dimensions_still_rejects_corner(self):
        from dataclasses import replace
        from unittest.mock import patch
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route, _apply_qr_raw_pivot
        plan_map = make_default_map()
        with patch("path_planner.mission.MISSION_QR_RAW_PIVOT_ENABLE", False):
            original = plan_task_route(plan_map, (165., 170.), None, (165., 170.)).execution_waypoints
        plan_map.forbidden_rects.pop(0)
        points, reason = _apply_qr_raw_pivot(plan_map, original)
        self.assertEqual(points, original)
        self.assertIn("固定禁行区", reason)
        plan_map = make_default_map()
        plan_map.config = replace(plan_map.config, robot_length_mm=280)
        points, reason = _apply_qr_raw_pivot(plan_map, original)
        self.assertEqual(points, original)
        self.assertIn("尺寸", reason)

    def test_closure_on_qr_corner_still_routes_around_without_arc(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        plan_map = make_default_map()
        self.assertIsNotNone(plan_map.add_channel_closure((1200, 1200)))
        result = plan_task_route(plan_map, (165., 170.), None, (165., 170.))
        self.assertTrue(result.success, result.reason)
        self.assertFalse(any("PIVOT_BR_CW" in p.flags for p in result.execution_waypoints))
        self.assertIn("保留", result.reason)

    def test_controller_and_planner_share_round_geometry_and_entity_guard(self):
        from pathlib import Path
        import re
        from path_planner import planner_config as config
        root=Path(__file__).resolve().parents[4]
        nav=(root/"User/Config/navigation_config.h").read_text(encoding="utf-8")
        for upper,lower in ((config.MISSION_QR_RAW_PIVOT_RADIUS_MM,"FIELD_NAV_QR_PIVOT_RADIUS_MM"),
            (config.MISSION_QR_RAW_PIVOT_LANE_SHIFT_MM,"FIELD_NAV_QR_PIVOT_LANE_SHIFT_MM"),
            (config.MISSION_QR_RAW_PIVOT_ROW_SHIFT_MM,"FIELD_NAV_QR_PIVOT_ROW_SHIFT_MM"),
            (config.MISSION_QR_RAW_PIVOT_HARD_ERROR_MM,"FIELD_NAV_QR_PIVOT_HARD_ERROR_MM"),
            (config.MISSION_QR_RAW_PIVOT_BODY_MARGIN_MM,"FIELD_NAV_QR_PIVOT_BODY_MARGIN_MM"),
            (config.MISSION_QR_RAW_PIVOT_YAW_ENVELOPE_DEG,"FIELD_NAV_QR_PIVOT_YAW_ENVELOPE_DEG"),
            (config.MISSION_QR_RAW_PIVOT_EXIT_LIMIT_MM,"FIELD_NAV_QR_PIVOT_EXIT_LIMIT_MM")):
            value=re.search(r"^#define\s+"+lower+r"\s+([\d.]+)f",nav,re.MULTILINE)
            self.assertIsNotNone(value,lower)
            self.assertAlmostEqual(upper,float(value[1]),msg=lower)
        from path_planner.map_config import make_default_map
        from path_planner.mission import qr_raw_pivot_poses
        m=make_default_map()
        poses=qr_raw_pivot_poses((1160,1155))
        self.assertEqual(poses[0],((1200.,960.),90.))
        self.assertEqual(poses[-1],((1440.,1200.),0.))
        for p,yaw in poses:
            for delta in (-10,0,10):
                self.assertTrue(m.can_place_oriented_robot(p,yaw+delta,25,safety_margin_mm=0),(p,yaw,delta))

    def test_retuned_corner_gives_fixed_blocks_more_body_clearance(self):
        """入口回调后，默认名义圆角全程应留40mm实体间距；不增加生成时的硬门槛。"""
        from path_planner.map_config import make_default_map
        from path_planner.mission import qr_raw_pivot_poses
        plan_map = make_default_map()
        for point, yaw in qr_raw_pivot_poses((1160., 1155.)):
            self.assertTrue(plan_map.can_place_oriented_robot(point, yaw, 40, safety_margin_mm=0), (point, yaw))

    def test_trial_accepts_obstacle_clear_of_body_without_old_tracking_margin(self):
        from unittest.mock import patch
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route, _apply_qr_raw_pivot
        from path_planner.model import Rect
        plan_map = make_default_map()
        with patch("path_planner.mission.MISSION_QR_RAW_PIVOT_ENABLE", False):
            old = plan_task_route(plan_map, (165.,170.), None, (165.,170.)).execution_waypoints
        # 名义接近车身外侧的障碍仍可能侵入停车/航向误差带，必须拒绝。
        plan_map.forbidden_rects.append(Rect(1335,700,1340,720))
        result, reason = _apply_qr_raw_pivot(plan_map, old)
        self.assertEqual(result,old)
        self.assertIn("接近走廊受阻",reason)
        # 离开整个接近误差带后恢复可行；不把弧段旧跟踪预算套在接近段。
        plan_map.forbidden_rects[-1]=Rect(1370,700,1375,720)
        result, reason = _apply_qr_raw_pivot(plan_map, old)
        self.assertTrue(any("PIVOT_BR_CW" in p.flags for p in result), reason)

    def test_trial_incomplete_qr_turn_geometry_keeps_original_route(self):
        from dataclasses import replace
        from unittest.mock import patch
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route, _apply_qr_raw_pivot
        plan_map = make_default_map()
        with patch("path_planner.mission.MISSION_QR_RAW_PIVOT_ENABLE", False):
            points = plan_task_route(plan_map, (165.,170.), None, (165.,170.)).execution_waypoints
        qr_index = next(i for i, p in enumerate(points) if p.action == "SCAN_QR")
        points[qr_index+1] = replace(points[qr_index+1], point_mm=(1180.,375.))
        result, reason = _apply_qr_raw_pivot(plan_map, points)
        self.assertEqual(result, points)
        self.assertIn("不满足", reason)

    def test_trial_rejects_blocked_sweep_without_changing_rest_of_route(self):
        from unittest.mock import patch
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route, _apply_qr_raw_pivot
        from path_planner.model import Rect
        plan_map = make_default_map()
        with patch("path_planner.mission.MISSION_QR_RAW_PIVOT_ENABLE", False):
            old = plan_task_route(plan_map, (165.,170.), None, (165.,170.)).execution_waypoints
        plan_map.forbidden_rects.append(Rect(1260,1200,1280,1220))
        result, reason = _apply_qr_raw_pivot(plan_map, old)
        self.assertEqual(result, old)
        self.assertIn("受阻", reason)

    def test_trial_uses_relaxed_margin_but_never_crosses_real_forbidden_rect(self):
        from path_planner.map_config import make_default_map
        plan_map = make_default_map()
        # 黄区下沿y=1400：车体上沿1380，进入30mm边界但尚未碰禁行区。
        self.assertFalse(plan_map.can_place_oriented_robot((1500,1250),0))
        self.assertTrue(plan_map.can_place_oriented_robot((1500,1250),0,safety_margin_mm=0))
        self.assertFalse(plan_map.can_place_oriented_robot((1500,1271),0,safety_margin_mm=0))

    def test_trial_modifies_only_the_center_pair_and_checks_geometry_contract(self):
        from unittest.mock import patch
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        m=make_default_map()
        # 单独检查扫码圆角替换合同，入口移动旋转另有真实任务/帧场景覆盖。
        with patch("path_planner.mission.MISSION_ENTRY_ROTATE_ENABLE",False):
            with patch("path_planner.mission.MISSION_QR_RAW_PIVOT_ENABLE",False):
                old=plan_task_route(m,(165.,170.),None,(165.,170.)).execution_waypoints
            new=plan_task_route(m,(165.,170.),None,(165.,170.)).execution_waypoints
        index=next(i for i,p in enumerate(new) if "PIVOT_BR_CW" in p.flags)
        from dataclasses import replace
        self.assertEqual(old[:index-1],new[:index-1])
        self.assertEqual(replace(old[index-1],acceptance_mm=10),new[index-1])
        self.assertEqual(old[index+2:],new[index+1:])
        from path_planner.planner_config import (
            MISSION_DEBUG_QR_APPROACH_POINT_MM, MISSION_QR_RAW_PIVOT_LANE_SHIFT_MM,
            MISSION_QR_RAW_PIVOT_RADIUS_MM,
        )
        self.assertAlmostEqual(new[index].point_mm[0],MISSION_DEBUG_QR_APPROACH_POINT_MM[0]
            +MISSION_QR_RAW_PIVOT_LANE_SHIFT_MM+MISSION_QR_RAW_PIVOT_RADIUS_MM)
        self.assertAlmostEqual(new[index].point_mm[1],1200.0)

    def test_trial_replaces_only_first_qr_raw_corner_for_both_starts(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        for start in ((165.0, 170.0), (2235.0, 170.0)):
            result = plan_task_route(make_default_map(), start, None, start)
            self.assertTrue(result.success, result.reason)
            pivots = [p for p in result.execution_waypoints if "PIVOT_BR_CW" in p.flags]
            self.assertEqual(len(pivots), 1)
            self.assertEqual(pivots[0].action, "NONE")
            self.assertEqual(pivots[0].yaw_deg, 0.0)
            self.assertNotIn("APPROACH", pivots[0].flags)
            raw = next(p for p in result.execution_waypoints if p.action == "PICK_RAW")
            self.assertEqual(raw.point_mm, (2090.0, 1155.0))
            self.assertEqual(raw.yaw_deg, 90.0)

    def test_early_corner_does_not_require_original_center_waypoint(self):
        """扫码后直接进入提前圆角，原中心点不作为执行到位或转向条件。"""
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route, qr_raw_pivot_poses
        center = (1160.0, 1155.0)
        poses = qr_raw_pivot_poses(center)
        self.assertLess(poses[0][0][1], 1000.0)
        for start in ((165.0, 170.0), (2235.0, 170.0)):
            with self.subTest(start=start):
                result = plan_task_route(make_default_map(), start, None, start)
                execution = result.execution_waypoints
                qr = next(i for i, p in enumerate(execution) if p.action == "SCAN_QR")
                raw = next(i for i, p in enumerate(execution) if p.action == "PICK_RAW")
                leg = execution[qr + 1:raw]
                self.assertFalse(any(p.point_mm == center for p in leg))
                pivot = next(i for i in range(qr + 1, raw)
                             if "PIVOT_BR_CW" in execution[i].flags)
                self.assertEqual(pivot, qr + 2)
                self.assertEqual(execution[pivot - 1].point_mm, execution[qr].point_mm)

    def test_trial_can_be_disabled_without_changing_other_waypoints(self):
        from unittest.mock import patch
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        with patch("path_planner.mission.MISSION_QR_RAW_PIVOT_ENABLE", False, create=True):
            result = plan_task_route(make_default_map(), (165.0, 170.0), None, (165.0, 170.0))
        self.assertTrue(result.success, result.reason)
        self.assertFalse(any("PIVOT_BR_CW" in p.flags for p in result.execution_waypoints))
        from path_planner.planner_config import MISSION_DEBUG_QR_APPROACH_POINT_MM
        self.assertTrue(any(p.point_mm == (MISSION_DEBUG_QR_APPROACH_POINT_MM[0], 1155.0) and "TURN_IN_PLACE" in p.flags
                            for p in result.execution_waypoints))


class MissionRouteTests(unittest.TestCase):
    def test_long_straight_path_has_only_one_destination(self):
        from path_planner.mission import _resample_path

        for path in (
            [(0.0, 0.0), (2400.0, 0.0)],
            [(0.0, 0.0), (600.0, 0.0), (1200.0, 0.0), (2400.0, 0.0)],
        ):
            with self.subTest(path=path):
                self.assertEqual(_resample_path(path),
                                 [(0.0, 0.0), (2400.0, 0.0)])

    def test_long_path_preserves_corner_and_protected_approach(self):
        from path_planner.mission import _resample_path

        path = [(0.0, 0.0), (1200.0, 0.0), (2400.0, 0.0),
                (2400.0, 1200.0), (2400.0, 2300.0), (2400.0, 2400.0)]
        self.assertEqual(
            _resample_path(path, ((2400.0, 2300.0),)),
            [(0.0, 0.0), (2400.0, 0.0), (2400.0, 2300.0), (2400.0, 2400.0)],
        )

    def test_path_compression_preserves_reversals_and_handles_duplicates(self):
        from path_planner.mission import _resample_path

        for path, expected in (
            ([], []),
            ([(0.0, 0.0)], [(0.0, 0.0)]),
            ([(0.0, 0.0), (0.0, 0.0)], [(0.0, 0.0)]),
            ([(0.0, 0.0), (1200.0, 0.0), (1200.0, 0.0), (600.0, 0.0)],
             [(0.0, 0.0), (1200.0, 0.0), (600.0, 0.0)]),
        ):
            with self.subTest(path=path):
                self.assertEqual(_resample_path(path), expected)

    def test_long_execution_leg_keeps_approach_and_action_after_single_transit(self):
        from path_planner.mission import MissionWaypoint, _build_execution_waypoints
        from path_planner.planner import PlanningResult

        stage = MissionWaypoint("finish", (2400.0, 0.0), action="FINISH")
        leg = PlanningResult(True, [(0.0, 0.0), (2400.0, 0.0)], 2400.0, "")
        execution = _build_execution_waypoints((0.0, 0.0), 0.0, [stage], [leg])

        approach = next(point for point in execution if "APPROACH" in point.flags)
        action = next(point for point in execution if point.action == "FINISH")
        self.assertEqual(approach.point_mm, (2300.0, 0.0))
        self.assertIn("PASS_THROUGH", approach.flags)
        self.assertEqual(approach.action, "NONE")
        self.assertGreaterEqual(approach.timeout_ms, 13000)
        self.assertIn("STOP_ACTION", action.flags)
        self.assertEqual(action.point_mm, (2400.0, 0.0))
        self.assertEqual(action.acceptance_mm, 40)

    def test_approach_marker_is_100mm_from_action_target(self):
        from path_planner.mission import _insert_approach_point

        path, approach = _insert_approach_point([(0.0, 0.0), (1000.0, 0.0)])

        self.assertEqual(approach, (900.0, 0.0))
        self.assertEqual(path[-2:], [(900.0, 0.0), (1000.0, 0.0)])

    def test_small_heading_change_keeps_previous_heading_for_translation(self):
        from path_planner.mission import _apply_heading_deadband

        self.assertEqual(_apply_heading_deadband(0.0, 18.0), 0.0)
        self.assertEqual(_apply_heading_deadband(0.0, 25.0), 25.0)
        self.assertEqual(_apply_heading_deadband(180.0, -175.0), 180.0)

    def test_fixed_start_points_follow_left_bottom_map_mapping(self):
        from path_planner.mission import fixed_zone_pose
        from path_planner.map_config import make_default_map

        plan_map = make_default_map()
        self.assertEqual(fixed_zone_pose(plan_map, "启停区2").point_mm,
                         (165.0, 170.0))
        self.assertEqual(fixed_zone_pose(plan_map, "启停区1").point_mm,
                         (2235.0, 170.0))

    def test_finish_waypoint_does_not_require_heading(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (165.0, 170.0), "156+123+516+231", (165.0, 170.0)
        )
        self.assertTrue(result.success)
        self.assertIn("IGNORE_YAW", result.execution_waypoints[-1].flags)

    def test_start_zone_poses_are_fixed_at_upper_right_corner(self):
        from path_planner.mission import fixed_zone_pose
        from path_planner.map_config import make_default_map

        plan_map = make_default_map()
        self.assertEqual(fixed_zone_pose(plan_map, "启停区2").point_mm,
                         (165.0, 170.0))
        self.assertEqual(fixed_zone_pose(plan_map, "启停区2").yaw_deg, 0.0)
        self.assertEqual(fixed_zone_pose(plan_map, "启停区1").point_mm,
                         (2235.0, 170.0))
        self.assertEqual(fixed_zone_pose(plan_map, "启停区1").yaw_deg, 180.0)
    def test_qr_approach_does_not_create_tiny_heading_correction(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(make_default_map(), (165.0, 170.0))
        self.assertTrue(result.success)
        qr_waypoints = [waypoint for waypoint in result.execution_waypoints
                        if waypoint.stage_id == 1]
        self.assertTrue(qr_waypoints)
        self.assertEqual(qr_waypoints[0].yaw_deg, 0.0)

    def test_crossing_route_uses_west_anchor_when_departing_from_west(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (165.0, 170.0), None, (165.0, 170.0)
        )

        self.assertTrue(result.success, result.reason)
        crossing_points = result.legs[1].path_mm + result.legs[3].path_mm
        self.assertIn((300.0, 1950.0), crossing_points)
        self.assertNotIn((1190.0, 1190.0), crossing_points)

    def test_qr_dock_stays_on_start_dock_centerline_without_extra_up_step(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        from path_planner.planner_config import MISSION_DEBUG_QR_APPROACH_POINT_MM

        result = plan_task_route(make_default_map(), (2250.0, 150.0))
        self.assertEqual(result.waypoints[0].point_mm,
                         MISSION_DEBUG_QR_APPROACH_POINT_MM)
        self.assertEqual(result.legs[0].path_mm[-1],
                         MISSION_DEBUG_QR_APPROACH_POINT_MM)

    def test_qr_scan_point_is_derived_from_qr_zone_boundary(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        from path_planner.planner_config import MISSION_DEBUG_QR_APPROACH_POINT_MM

        result = plan_task_route(
            make_default_map(), (165.0, 170.0), None, (165.0, 170.0)
        )

        self.assertEqual(result.waypoints[0].point_mm,
                         MISSION_DEBUG_QR_APPROACH_POINT_MM)
        self.assertTrue(result.start_pose.point_mm[1] <
                        result.waypoints[0].point_mm[1])

    def test_qr_detour_keeps_safe_alignment_for_service_heading_restore(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route, QR_TARGET_OUTWARD_OFFSET_MM
        from path_planner.planner_config import MISSION_DEBUG_QR_APPROACH_POINT_MM

        plan_map = make_default_map()
        plan_map.add_channel_closure((650,150))
        result = plan_task_route(plan_map, (165.0,170.0))

        qr_path = result.legs[0].path_mm
        self.assertGreaterEqual(len(qr_path), 3)
        target = MISSION_DEBUG_QR_APPROACH_POINT_MM
        self.assertEqual(qr_path[-2:],
                         [(target[0], target[1] - QR_TARGET_OUTWARD_OFFSET_MM),
                          target])
        self.assertTrue(all(
            start[0] == end[0] or start[1] == end[1]
            for start, end in zip(qr_path[-3:], qr_path[-2:])
        ))

    def test_qr_approach_merges_safe_short_lateral_corrections(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(make_default_map(), (165.0, 170.0))
        qr_path = result.legs[0].path_mm
        self.assertNotIn((1125.0, 225.0), qr_path)
        self.assertEqual(qr_path, [(165.0,170.0),(1160.0,375.0)])
        qr = [p for p in result.execution_waypoints if p.stage_id==1]
        self.assertEqual(len(qr),1)
        self.assertEqual(qr[0].action,'SCAN_QR')

    def test_qr_shallow_diagonal_translates_without_turning(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import fixed_start_point_pose, plan_task_route

        plan_map = make_default_map()
        for start_id in (1, 2):
            with self.subTest(start_id=start_id):
                start = fixed_start_point_pose(plan_map, start_id)
                result = plan_task_route(plan_map, start.point_mm)
                qr = [waypoint for waypoint in result.execution_waypoints
                      if waypoint.stage_id == 1]
                self.assertFalse(any("TURN_IN_PLACE" in waypoint.flags
                                     for waypoint in qr))
                self.assertTrue(all(waypoint.yaw_deg == start.yaw_deg
                                    for waypoint in qr))

    def test_raw_pick_point_is_closer_to_turntable_but_clear_of_right_yellow_block(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(make_default_map(), (165.0, 170.0))
        raw = next(waypoint for waypoint in result.execution_waypoints
                   if waypoint.action == "PICK_RAW")
        from path_planner import planner_config as config
        self.assertEqual(raw.point_mm, config.MISSION_DEBUG_RAW_APPROACH_POINT_MM)
        self.assertTrue(make_default_map().can_place_robot(raw.point_mm))

    def test_both_raw_batches_use_the_same_nominal_geometry_target(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(make_default_map(), (165.0, 170.0))
        raw_points = [waypoint.point_mm for waypoint in result.execution_waypoints
                      if waypoint.action == "PICK_RAW"]
        from path_planner import planner_config as config
        self.assertEqual(raw_points, [config.MISSION_DEBUG_RAW_APPROACH_POINT_MM] * 2)

    def test_second_raw_point_has_no_unmeasured_site_offset(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(make_default_map(), (165.0, 170.0))
        raw_points = [waypoint.point_mm for waypoint in result.execution_waypoints
                      if waypoint.action == "PICK_RAW"]
        self.assertTrue(result.success, result.reason)
        from path_planner import planner_config as config
        self.assertEqual(raw_points[1], config.MISSION_DEBUG_RAW_APPROACH_POINT_MM)

    def test_second_raw_approach_uses_east_lane_before_entering_shifted_dock(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        plan_map = make_default_map()
        result = plan_task_route(plan_map, (165.0, 170.0))
        self.assertTrue(result.success, result.reason)
        approach = result.legs[4].path_mm
        from path_planner import planner_config as config
        self.assertEqual(approach[-1], config.MISSION_DEBUG_RAW_APPROACH_POINT_MM)
        for start, end in zip(approach, approach[1:]):
            distance = hypot(end[0] - start[0], end[1] - start[1])
            steps = max(1, int(distance / 10.0))
            for index in range(steps + 1):
                point = (start[0] + (end[0] - start[0]) * index / steps,
                         start[1] + (end[1] - start[1]) * index / steps)
                self.assertTrue(plan_map.can_place_robot(point), point)

    def test_raw_approach_precedes_intermediate_turn_for_parallel_action_start(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        raw = [waypoint for waypoint in result.execution_waypoints
               if waypoint.stage == "BATCH1_RAW"]
        approach_index = next(index for index, waypoint in enumerate(raw)
                              if "APPROACH" in waypoint.flags)
        action_index = next(index for index, waypoint in enumerate(raw)
                            if waypoint.action == "PICK_RAW")
        self.assertLess(approach_index, action_index)
        self.assertTrue(any('TURN_IN_PLACE' in p.flags for p in raw[:approach_index+1]))
        self.assertFalse(any('ENTRY_ROTATE' in p.flags for p in raw))
        self.assertFalse(any('TURN_IN_PLACE' in p.flags for p in raw[approach_index+1:action_index]))

    def test_second_raw_to_rough_uses_direct_safe_corridor_without_center_dwell(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        from path_planner.planner_config import MISSION_DEBUG_RAW_APPROACH_POINT_MM
        from path_planner.planner_config import MISSION_RAW_DEPARTURE_DISTANCE_MM

        result = plan_task_route(make_default_map(), (165.0, 170.0))
        raw_to_rough = result.legs[5].path_mm
        raw_x, raw_y = MISSION_DEBUG_RAW_APPROACH_POINT_MM
        exit_x = raw_x - MISSION_RAW_DEPARTURE_DISTANCE_MM
        self.assertEqual(raw_to_rough, [
            (raw_x, raw_y), (exit_x, raw_y), (exit_x, 1200.0), (285.0, 1200.0),
        ])
        self.assertTrue(all(
            abs(start[0] - end[0]) <= 1e-6 or
            abs(start[1] - end[1]) <= 1e-6
            for start, end in zip(raw_to_rough, raw_to_rough[1:])
        ))

    def test_rough_to_storage_prefers_west_anchor_when_departing_from_west(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(make_default_map(), (165.0, 170.0))
        rough_to_storage = result.legs[3].path_mm
        self.assertIn((300.0, 1950.0), rough_to_storage)
        self.assertNotIn((1190.0, 1190.0), rough_to_storage)
        self.assertEqual(rough_to_storage[-1], result.waypoints[3].point_mm)

    def test_storage_strip_is_never_used_as_a_transit_area(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        plan_map = make_default_map()
        result = plan_task_route(plan_map, (165.0, 170.0))
        strip = plan_map.forbidden_rects[-1]
        for leg in result.legs:
            for start, end in zip(leg.path_mm, leg.path_mm[1:]):
                steps = max(1, int(hypot(end[0] - start[0], end[1] - start[1]) / 10.0))
                for index in range(steps + 1):
                    point = (
                        start[0] + (end[0] - start[0]) * index / steps,
                        start[1] + (end[1] - start[1]) * index / steps,
                    )
                    self.assertFalse(strip.contains(point), point)

    def test_finish_to_left_start_uses_left_turn_and_clears_rough_area(self):
        from math import hypot

        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        from path_planner.planner_config import MISSION_DEBUG_NAVIGATION_POINTS

        plan_map = make_default_map()
        result = plan_task_route(plan_map, (165.0, 170.0))
        self.assertTrue(result.success, result.reason)
        finish = result.legs[-1].path_mm
        left_turn = MISSION_DEBUG_NAVIGATION_POINTS["LEFT_TURN"][0]
        self.assertIn(left_turn, finish)

        # The rough station must be treated as a no-transit area for the
        # chassis footprint on the final return leg.
        rough = plan_map.station_regions["粗加工区"]
        half_width = plan_map.config.robot_width_mm / 2.0
        half_length = plan_map.config.robot_length_mm / 2.0
        # The measured left-turn lane is the physical clearance reference;
        # the generic map margin is already accounted for by the anchor
        # calibration and would reject that calibrated lane itself.
        x_limit = rough.x_max_mm + half_width
        y_min = rough.y_min_mm - half_length
        y_max = rough.y_max_mm + half_length
        for start, end in zip(finish, finish[1:]):
            steps = max(1, int(hypot(end[0] - start[0], end[1] - start[1]) / 10.0))
            for index in range(steps + 1):
                point = (
                    start[0] + (end[0] - start[0]) * index / steps,
                    start[1] + (end[1] - start[1]) * index / steps,
                )
                inside_x = point[0] <= x_limit and point[0] >= rough.x_min_mm - half_width
                inside_y = y_min <= point[1] <= y_max
                self.assertFalse(inside_x and inside_y, point)

    def test_left_anchor_is_preserved_and_storage_entry_keeps_work_heading(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        result=plan_task_route(make_default_map(),(165,170))
        for stage in (4,7):
            points=[p for p in result.execution_waypoints if p.stage_id==stage]
            arc=next(p for p in points if 'PIVOT_BR_CW' in p.flags)
            self.assertEqual(arc.yaw_deg,180)
            self.assertEqual(arc.motion,'REVERSE')
            self.assertFalse(any(p.point_mm==(300,1950) for p in points))
            self.assertEqual(points[-1].yaw_deg,180)

    def test_storage_approach_uses_configured_turn_anchor_when_center_is_closed(self):
        from path_planner import planner_config as config
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        plan_map = make_default_map()
        self.assertIsNotNone(plan_map.add_channel_closure((1200.0, 1200.0)))
        result = plan_task_route(plan_map, (165.0, 170.0))
        self.assertTrue(result.success, result.reason)
        storage_path = result.legs[3].path_mm
        anchor = config.MISSION_DEBUG_NAVIGATION_POINTS["LEFT_TURN"][0]
        self.assertIn(anchor, storage_path)
        anchor_index = storage_path.index(anchor)
        # The chassis must clear the rough-area blocker before crossing to the
        # storage approach point; a direct y=1950 horizontal segment is unsafe.
        self.assertEqual(storage_path[anchor_index + 1][0], anchor[0])
        self.assertGreater(storage_path[anchor_index + 1][1], anchor[1])
        self.assertEqual(storage_path[-2],
                         (config.MISSION_DEBUG_STORAGE_APPROACH_POINTS_MM[1][0],
                          storage_path[anchor_index + 1][1]))

    def test_closed_center_anchor_falls_back_to_safe_route(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        plan_map = make_default_map()
        self.assertIsNotNone(plan_map.add_channel_closure((1200.0, 1200.0)))
        result = plan_task_route(plan_map, (165.0, 170.0))
        self.assertTrue(result.success, result.reason)
        self.assertNotIn((1190.0, 1190.0), result.legs[2].path_mm)
        self.assertNotIn((1190.0, 1190.0), result.legs[3].path_mm)

    def test_rough_pick_point_is_shifted_outward_from_the_yellow_zone(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(make_default_map(), (165.0, 170.0))
        rough = next(waypoint for waypoint in result.execution_waypoints
                     if waypoint.action == "PLACE_ROUGH")
        from path_planner import planner_config as config
        self.assertEqual(rough.point_mm, config.MISSION_DEBUG_ROUGH_APPROACH_POINTS_MM[1])

    def test_nominal_service_targets_use_map_geometry_without_site_offsets(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import (
            _qr_target,
            _raw_target,
            _rough_target,
            _storage_target,
        )
        from path_planner import planner_config as config

        plan_map = make_default_map()
        for ring in (1, 2, 3):
            self.assertEqual(
                _rough_target(plan_map, ring),
                config.MISSION_DEBUG_ROUGH_APPROACH_POINTS_MM[ring - 1],
            )
        self.assertEqual(_storage_target(plan_map, 2),
                         config.MISSION_DEBUG_STORAGE_APPROACH_POINTS_MM[1])
        self.assertEqual(_raw_target(plan_map, 1),
                         config.MISSION_DEBUG_RAW_APPROACH_POINT_MM)
        self.assertEqual(_raw_target(plan_map, 2),
                         config.MISSION_DEBUG_RAW_APPROACH_POINT_MM)
        self.assertEqual(_qr_target(plan_map), config.MISSION_DEBUG_QR_APPROACH_POINT_MM)

    def test_both_rough_visits_use_the_same_nominal_geometry_target(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(make_default_map(), (165.0, 170.0))
        rough_points = [waypoint.point_mm for waypoint in result.execution_waypoints
                        if waypoint.action == "PLACE_ROUGH"]

        self.assertTrue(result.success, result.reason)
        from path_planner import planner_config as config
        self.assertEqual(rough_points, [config.MISSION_DEBUG_ROUGH_APPROACH_POINTS_MM[1]] * 2)

    def test_rough_turn_is_done_at_the_safe_action_point(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(make_default_map(), (165.0, 170.0))
        rough_index = next(index for index, waypoint
                           in enumerate(result.execution_waypoints)
                           if waypoint.action == "PLACE_ROUGH")
        rough = result.execution_waypoints[rough_index]
        self.assertNotIn("TURN_IN_PLACE", rough.flags)
        from path_planner import planner_config as config
        self.assertEqual(rough.point_mm, config.MISSION_DEBUG_ROUGH_APPROACH_POINTS_MM[1])
        self.assertEqual(rough.motion, "FORWARD")

    def test_first_rough_action_follows_safe_turn_and_terminal_translation(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(make_default_map(), (165.0, 170.0))
        rough_index = next(index for index, waypoint
                           in enumerate(result.execution_waypoints)
                           if waypoint.action == "PLACE_ROUGH")
        rough = result.execution_waypoints[rough_index]
        self.assertEqual(rough.yaw_deg, -90.0)
        self.assertIn("STOP_ACTION", rough.flags)
        turn = result.execution_waypoints[rough_index - 1]
        self.assertNotIn("ENTRY_ROTATE", result.execution_waypoints[rough_index-2].flags)
        self.assertIn("TURN_IN_PLACE", turn.flags)
        self.assertIn("APPROACH", turn.flags)
        self.assertEqual(turn.point_mm, (rough.point_mm[0] + 100.0, rough.point_mm[1]))
        self.assertEqual(turn.yaw_deg, rough.yaw_deg)

    def test_qr_code_is_parsed_into_two_color_and_ring_batches(self):
        from path_planner.mission import parse_task_code

        task = parse_task_code("156+123+516+231")
        self.assertEqual(task.batch1_colors, (1, 5, 6))
        self.assertEqual(task.batch1_rings, (1, 2, 3))
        self.assertEqual(task.batch2_colors, (5, 1, 6))
        self.assertEqual(task.batch2_rings, (2, 3, 1))

    def test_invalid_qr_code_is_rejected(self):
        from path_planner.mission import parse_task_code

        with self.assertRaises(ValueError):
            parse_task_code("156+124+516+231")

    def test_task_route_contains_all_stages_in_task_order(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        goal = (2250.0, 150.0)
        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", goal
        )
        self.assertTrue(result.success)
        self.assertEqual(len(result.waypoints), 8)
        self.assertEqual(
            [waypoint.stage for waypoint in result.waypoints],
            [
                "QR_SCAN", "BATCH1_RAW", "BATCH1_ROUGH", "BATCH1_STORAGE",
                "BATCH2_RAW", "BATCH2_ROUGH", "BATCH2_STORAGE", "FINISH",
            ],
        )
        self.assertEqual(result.waypoints[-1].point_mm, (2235.0, 170.0))
        self.assertEqual(result.path_mm[-1], (2235.0, 170.0))

    def test_task_route_uses_second_batch_ring_order_and_reaches_storage(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(),
            (150.0, 150.0),
            "156+123+516+231",
            (2250.0, 150.0),
        )
        storage = result.waypoints[-2]
        self.assertEqual(storage.stage, "BATCH2_STORAGE")
        self.assertIsNone(storage.ring)
        self.assertIsNone(storage.color)
        self.assertGreater(result.length_mm, 0.0)

    def test_service_yaw_keeps_work_areas_on_requested_chassis_side(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(),
            (150.0, 150.0),
            "156+123+516+231",
            (2250.0, 150.0),
        )

        self.assertEqual(result.start_pose.yaw_deg, 0.0)
        self.assertEqual(result.goal_pose.yaw_deg, 180.0)
        self.assertEqual(result.waypoints[0].yaw_deg, 0.0)
        self.assertEqual(result.waypoints[1].yaw_deg, 90.0)
        self.assertTrue(all(
            waypoint.yaw_deg == -90.0
            for waypoint in result.waypoints
            if "粗加工区" in waypoint.stage
        ))
        self.assertTrue(all(
            waypoint.yaw_deg == 180.0
            for waypoint in result.waypoints
            if "暂存区" in waypoint.stage
        ))
        self.assertEqual(result.waypoints[-1].yaw_deg, 180.0)

    def test_qr_yaw_uses_left_side_when_starting_in_zone_one(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(),
            (2250.0, 150.0),
            "156+123+516+231",
            (150.0, 150.0),
        )

        self.assertEqual(result.start_pose.zone, "启停区1")
        self.assertEqual(result.start_pose.yaw_deg, 180.0)
        self.assertEqual(result.waypoints[0].yaw_deg, 180.0)
        self.assertEqual(result.goal_pose.zone, "启停区2")
        self.assertEqual(result.goal_pose.yaw_deg, 0.0)

    def test_execution_waypoints_keep_approaches_and_task_stops(self):
        from path_planner import planner_config as config
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(),
            (150.0, 150.0),
            "156+123+516+231",
            (2250.0, 150.0),
        )

        points = [result.start_pose.point_mm] + [
            waypoint.point_mm for waypoint in result.execution_waypoints
        ]
        distances = [hypot(b[0] - a[0], b[1] - a[1])
                     for a, b in zip(points, points[1:])]
        self.assertTrue(distances)
        self.assertTrue(any(
            "APPROACH" in waypoint.flags
            for waypoint in result.execution_waypoints
        ))
        stops = [
            waypoint for waypoint in result.execution_waypoints
            if "STOP_ACTION" in waypoint.flags and waypoint.action != "NONE"
        ]
        self.assertEqual(len(stops), len(result.waypoints))
        self.assertTrue(all(0 < waypoint.acceptance_mm <=
                            (10 if waypoint.action == "PLACE_STORAGE" and waypoint.action_arg == 2 else 40)
                            for waypoint in stops))
        # 横移及其起点会收紧到10mm，业务动作数量与停车语义仍完整保留。
        guarded_stops = [p for p in result.execution_waypoints
                         if "STOP_ACTION" in p.flags and p.action == "NONE"]
        self.assertGreaterEqual(len(guarded_stops), 1)
        self.assertTrue(all(
            point.acceptance_mm in (
                config.MISSION_STORAGE_SECOND_ACCEPTANCE_MM,
                config.MISSION_STORAGE_TURN_ACCEPTANCE_MM,
            )
            for point in guarded_stops
        ))

    def test_clear_long_corridor_uses_long_execution_segments(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        points = [result.start_pose.point_mm] + [
            waypoint.point_mm for waypoint in result.execution_waypoints
        ]
        distances = [hypot(b[0] - a[0], b[1] - a[1])
                     for a, b in zip(points, points[1:])]
        # Long corridors use a single destination while real turns and task
        # stops remain explicit targets.
        self.assertGreater(max(distances), 1000.0)
        self.assertTrue(any(
            "TURN_IN_PLACE" in waypoint.flags
            for waypoint in result.execution_waypoints
        ))
        self.assertEqual(
            len([waypoint for waypoint in result.execution_waypoints
                 if "STOP_ACTION" in waypoint.flags and waypoint.action != "NONE"]),
            len(result.waypoints),
        )

    def test_execution_heading_avoids_small_service_turns(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        execution = result.execution_waypoints
        # A small-angle service heading change is replaced by the travel
        # heading; large changes remain explicit service turns.
        qr = next(waypoint for waypoint in execution if waypoint.action == "SCAN_QR")
        raw = next(waypoint for waypoint in execution if waypoint.action == "PICK_RAW")
        self.assertEqual(qr.yaw_deg, 0.0)
        self.assertEqual(raw.yaw_deg, 90.0)
        self.assertTrue(all(
            abs(waypoint.yaw_deg) <= 180.0 for waypoint in execution
        ))

    def test_execution_waypoints_expose_motion_and_turn_delta(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        self.assertTrue(all(
            waypoint.motion in ("FORWARD", "REVERSE")
            for waypoint in result.execution_waypoints
        ))
        self.assertTrue(any(
            waypoint.motion == "REVERSE"
            for waypoint in result.execution_waypoints
        ))
        self.assertTrue(any(
            abs(waypoint.turn_deg) >= 80.0
            for waypoint in result.execution_waypoints
        ))

    def test_turn_delta_is_clockwise_positive(self):
        from path_planner.mission import _normalize_turn_delta, _select_segment_motion

        self.assertEqual(_normalize_turn_delta(0.0, -90.0), 90.0)
        self.assertEqual(_normalize_turn_delta(0.0, 90.0), -90.0)
        self.assertEqual(_normalize_turn_delta(170.0, -170.0), -20.0)
        # At an exact 90-degree tie, prefer the forward realization so the
        # next service-side turn remains deterministic.
        self.assertEqual(_select_segment_motion(90.0, 180.0), (180.0, "FORWARD"))

    def test_ninety_degree_segment_does_not_flip_forward_to_reverse(self):
        from path_planner.mission import _select_segment_motion

        heading, motion = _select_segment_motion(90.0, 0.0)
        self.assertEqual((heading, motion), (0.0, "FORWARD"))

    def test_motion_selection_ignores_short_correction_before_long_segment(self):
        from path_planner.mission import _segment_motion_for_path

        # A short eastward correction is followed by a long northbound leg.
        # The long leg should choose reverse when that preserves the current
        # -90-degree heading instead of turning the chassis around first.
        self.assertEqual(
            _segment_motion_for_path(
                [(0.0, 0.0), (40.0, 0.0), (40.0, 1000.0)], -90.0
            ),
            "REVERSE",
        )

    def test_turn_point_consumes_heading_change_once(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        turns = result.execution_waypoints
        for index, waypoint in enumerate(turns[:-1]):
            if "TURN_IN_PLACE" in waypoint.flags:
                following = turns[index + 1]
                if "PIVOT_BR_CW" in following.flags:
                    # 新目标自身包含下一次90度转弯，不能把其角度消费掉。
                    self.assertAlmostEqual(following.turn_deg, -90.0)
                    self.assertAlmostEqual(following.yaw_deg - waypoint.yaw_deg, -90.0)
                else:
                    self.assertAlmostEqual(following.turn_deg, 0.0)
            elif "PIVOT_BR_CW" in waypoint.flags:
                self.assertAlmostEqual(turns[index + 1].turn_deg, 0.0)

    def test_ninety_degree_turn_gets_rotation_timeout_budget(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        turns = [
            waypoint for previous, waypoint in zip(
                result.execution_waypoints, result.execution_waypoints[1:]
            )
            if abs(waypoint.yaw_deg - previous.yaw_deg) >= 70.0
        ]
        self.assertTrue(turns)
        self.assertTrue(all(waypoint.timeout_ms >= 10000 for waypoint in turns))

    def test_raw_material_exit_keeps_service_heading_until_outward_stop(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        raw_index = next(
            index for index, waypoint in enumerate(result.execution_waypoints)
            if waypoint.action == "PICK_RAW"
        )
        next_stage = result.execution_waypoints[raw_index + 1:]
        first_motion = next(
            waypoint for waypoint in next_stage
            if waypoint.point_mm != result.execution_waypoints[raw_index].point_mm
        )
        raw_point = result.execution_waypoints[raw_index].point_mm
        self.assertEqual(first_motion.point_mm, (raw_point[0] - 100.0, raw_point[1]))
        self.assertEqual(first_motion.yaw_deg, result.execution_waypoints[raw_index].yaw_deg)
        self.assertIn("STOP_ACTION", first_motion.flags)
        self.assertEqual(first_motion.motion, "FORWARD")

    def test_second_raw_leg_uses_axis_aligned_reverse_without_heading_bounce(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        raw_index = next(
            index for index, waypoint in enumerate(result.execution_waypoints)
            if waypoint.action == "PICK_RAW" and waypoint.stage_id == 5
        )
        raw_leg = result.execution_waypoints[raw_index - 5:raw_index + 1]
        turn_points = [waypoint for waypoint in raw_leg
                       if "TURN_IN_PLACE" in waypoint.flags]
        # The second raw approach must turn to the 90-degree service heading
        # before the final reverse leg, keeping the raw area on the right.
        # The configured storage dock is 20 mm west and 50 mm lower than the
        # former derived point, so the safe upper-corridor exit may require
        # one additional axis alignment turn before raw pickup.
        self.assertLessEqual(len(turn_points), 2)
        self.assertEqual(raw_leg[-1].yaw_deg, 90.0)
        self.assertTrue(all(
            'PIVOT_BR_CW' in end.flags or
            'PIVOT_BR_CW' in start.flags or
            abs(start.point_mm[0] - end.point_mm[0]) <= 1e-6 or
            abs(start.point_mm[1] - end.point_mm[1]) <= 1e-6
            for start, end in zip(raw_leg, raw_leg[1:])
        ))

    def test_storage_departure_prefers_reverse_over_uturn_for_long_exit(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        result=plan_task_route(make_default_map(),(165,170))
        points=[p for p in result.execution_waypoints if p.stage_id==5]
        arc=next(p for p in points if 'PIVOT_BR_CW' in p.flags)
        self.assertEqual(arc.motion,'REVERSE')
        self.assertFalse(any(abs(p.turn_deg)>=150 for p in points if 'TURN_IN_PLACE' in p.flags))

    def test_rough_departure_uses_west_corridor_without_uturn(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        result=plan_task_route(make_default_map(),(165,170))
        for stage in (4,7):
            points=[p for p in result.execution_waypoints if p.stage_id==stage]
            self.assertTrue(any('PIVOT_BR_CW' in p.flags for p in points))
            self.assertFalse(any(abs(p.turn_deg)>=150 for p in points if 'TURN_IN_PLACE' in p.flags))
            first=points[0]
            self.assertEqual((first.yaw_deg,first.motion),(-90,'REVERSE'))

    def test_rough_and_finish_departures_never_force_center_or_uturn(self):
        """粗加工离场和最终返回都沿侧向拐点走，不能插入 180 度掉头。"""
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(make_default_map(), (165.0, 170.0))
        rough_storage = [
            waypoint for waypoint in result.execution_waypoints
            if waypoint.stage_id in (4, 7)
        ]
        finish = result.legs[-1].path_mm

        self.assertIn((300.0, 1950.0), finish)
        self.assertNotIn((1190.0, 1190.0), finish)
        self.assertFalse(any(
            abs(waypoint.turn_deg) >= 150.0
            for waypoint in rough_storage
            if "TURN_IN_PLACE" in waypoint.flags
        ))
        for stage_id in (4, 7):
            departure = [
                waypoint for waypoint in result.execution_waypoints
                if waypoint.stage_id == stage_id
            ]
            west_entry = next(
                waypoint for waypoint in departure
                if waypoint.point_mm == (300.0, 1200.0)
            )
            self.assertEqual(west_entry.yaw_deg, -90.0)
            self.assertEqual(west_entry.motion, "REVERSE")

        self.assertFalse(any(
            abs(waypoint.turn_deg) >= 150.0
            for waypoint in result.execution_waypoints
            if waypoint.stage == "FINISH" and
            "TURN_IN_PLACE" in waypoint.flags
        ))

    def test_second_storage_departure_uses_same_west_route_mode_as_first(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        first_departure = [
            waypoint for waypoint in result.execution_waypoints
            if waypoint.stage_id == 4 and waypoint.point_mm == (300.0, 1200.0)
        ]
        second_departure = [
            waypoint for waypoint in result.execution_waypoints
            if waypoint.stage_id == 7 and waypoint.point_mm == (300.0, 1200.0)
        ]
        self.assertTrue(first_departure)
        self.assertTrue(second_departure)
        self.assertEqual(
            (second_departure[0].yaw_deg, second_departure[0].motion,
             second_departure[0].turn_deg),
            (first_departure[0].yaw_deg, first_departure[0].motion,
             first_departure[0].turn_deg),
        )
        center_turns = [
            waypoint for waypoint in result.execution_waypoints
            if waypoint.stage_id == 7
            and waypoint.point_mm == (1190.0, 1200.0)
            and "TURN_IN_PLACE" in waypoint.flags
        ]
        self.assertFalse(center_turns)

    def test_storage_anchor_departure_does_not_force_a_uturn(self):
        """锚点通道离场应按当前车头选择倒车，不能强制产生 180 度掉头。"""
        from path_planner.mission import (
            MissionWaypoint,
            _build_execution_waypoints,
        )
        from path_planner.planner import PlanningResult

        path = [
            (300.0, 1200.0),
            (300.0, 1950.0),
            (1190.0, 1950.0),
            (1190.0, 2050.0),
        ]
        stage = MissionWaypoint(
            "STORAGE", path[-1], batch=1, yaw_deg=180.0,
            action="PLACE_STORAGE",
        )
        execution = _build_execution_waypoints(
            path[0], -90.0, [stage],
            [PlanningResult(True, path, 0.0, "test")],
        )

        turns = [waypoint for waypoint in execution
                 if "TURN_IN_PLACE" in waypoint.flags]
        self.assertTrue(turns)
        self.assertTrue(all(abs(waypoint.turn_deg) < 150.0
                            for waypoint in turns))
        self.assertEqual(execution[0].motion, "REVERSE")
        self.assertEqual(execution[0].yaw_deg, -90.0)

    def test_second_storage_west_corridor_keeps_anchor_heading(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        result=plan_task_route(make_default_map(),(165,170))
        arc=next(p for p in result.execution_waypoints if p.stage_id==7 and 'PIVOT_BR_CW' in p.flags)
        self.assertEqual(arc.yaw_deg-arc.corner_sweep_deg,270)
        self.assertEqual(arc.motion,'REVERSE')

    def test_storage_action_approach_is_200mm_from_target(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        storage_actions = [
            index for index, waypoint in enumerate(result.execution_waypoints)
            if waypoint.action == "PLACE_STORAGE"
        ]
        self.assertEqual(len(storage_actions), 2)
        for index in storage_actions:
            target = result.execution_waypoints[index]
            approach_index = next(
                offset for offset, waypoint in reversed(
                    list(enumerate(result.execution_waypoints[:index]))
                ) if "APPROACH" in waypoint.flags
            )
            route_distance = sum(
                hypot(end.point_mm[0] - start.point_mm[0],
                      end.point_mm[1] - start.point_mm[1])
                for start, end in zip(
                    result.execution_waypoints[approach_index:index],
                    result.execution_waypoints[approach_index + 1:index + 1],
                )
            )
            self.assertAlmostEqual(route_distance, 200.0, delta=1e-6)

    def test_storage_terminal_turn_is_separate_from_final_translation(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route, _storage_transit_y

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        storage = [
            waypoint for waypoint in result.execution_waypoints
            if waypoint.stage_id == 4
        ]
        action_index = next(
            index for index, waypoint in enumerate(storage)
            if waypoint.action == "PLACE_STORAGE"
        )
        self.assertGreater(action_index, 0)
        turn = storage[action_index - 1]
        action = storage[action_index]
        self.assertIn("TURN_IN_PLACE", turn.flags)
        self.assertEqual(turn.point_mm, (1180.0, _storage_transit_y(make_default_map())))
        self.assertEqual(turn.yaw_deg, 180.0)
        self.assertEqual(action.point_mm, (1180.0, 2050.0))
        self.assertIn("STOP_ACTION", action.flags)

    def test_finish_corridors_align_with_axis_and_terminal_translation_keeps_heading(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        finish_leg = [waypoint for waypoint in result.execution_waypoints
                      if waypoint.stage_id == len(result.waypoints)]
        self.assertTrue(finish_leg)
        self.assertFalse(any(
            "TURN_IN_PLACE" in waypoint.flags for waypoint in finish_leg
        ))
        terminal_translation = finish_leg[-2:]
        self.assertEqual([p.yaw_deg for p in terminal_translation],[90.0,90.0])
        self.assertIn('STOP_ACTION',terminal_translation[-1].flags)
        previous = result.start_pose.point_mm
        finish_ids = {waypoint.stage_id for waypoint in finish_leg}
        for waypoint in result.execution_waypoints:
            distance = hypot(
                waypoint.point_mm[0] - previous[0],
                waypoint.point_mm[1] - previous[1],
            )
            if (waypoint.stage_id in finish_ids and distance > 100.0
                    and 'PIVOT_BR_CW' not in waypoint.flags and waypoint not in terminal_translation):
                travel_yaw = round(degrees(atan2(
                    waypoint.point_mm[1] - previous[1],
                    waypoint.point_mm[0] - previous[0],
                )))
                # 偏移圆角出口后的合流保持车头沿通道，以麦轮吸收小角度横偏。
                delta=abs((waypoint.yaw_deg-travel_yaw+180)%360-180)
                self.assertLessEqual(min(delta,abs(delta-180)),20)
            previous = waypoint.point_mm

    def test_long_lateral_leg_turns_to_travel_axis_before_moving(self):
        """长距离位移必须转车头后走前进/后退，不能持续横移。"""
        from path_planner.mission import MissionWaypoint, _build_execution_waypoints
        from path_planner.planner import PlanningResult

        path = [(0.0, 0.0), (0.0, 1000.0)]
        stage = MissionWaypoint("FINISH", path[-1], yaw_deg=0.0, action="FINISH")
        execution = _build_execution_waypoints(
            path[0], 0.0, [stage], [PlanningResult(True, path, 1000.0, "test")]
        )

        moving = [waypoint for waypoint in execution
                  if waypoint.point_mm != path[0]]
        self.assertTrue(moving)
        self.assertTrue(any("TURN_IN_PLACE" in waypoint.flags for waypoint in execution))
        long_moving = [waypoint for previous, waypoint in zip(
            [execution[0], *execution[:-1]], execution
        ) if hypot(waypoint.point_mm[0] - previous.point_mm[0],
                   waypoint.point_mm[1] - previous.point_mm[1]) > 100.0]
        self.assertTrue(long_moving)
        self.assertTrue(all(waypoint.yaw_deg in (90.0, -90.0)
                            for waypoint in long_moving))
        self.assertTrue(all(waypoint.motion in ("FORWARD", "REVERSE")
                            for waypoint in moving))

    def test_long_storage_terminal_turns_before_service_action(self):
        """暂存终点长靠近段先轴向到位，再原地转到工作朝向。"""
        from path_planner.mission import MissionWaypoint, _build_execution_waypoints
        from path_planner.planner import PlanningResult

        path = [(0.0, 0.0), (0.0, 1000.0)]
        stage = MissionWaypoint(
            "STORAGE", path[-1], batch=1, yaw_deg=180.0,
            action="PLACE_STORAGE",
        )
        execution = _build_execution_waypoints(
            path[0], 0.0, [stage], [PlanningResult(True, path, 1000.0, "test")]
        )

        action_index = next(index for index, waypoint in enumerate(execution)
                            if waypoint.action == "PLACE_STORAGE")
        action = execution[action_index]
        self.assertEqual(action.yaw_deg, 180.0)
        self.assertGreater(action_index, 0)
        self.assertIn("TURN_IN_PLACE", execution[action_index - 1].flags)
        self.assertEqual(execution[action_index - 1].point_mm, path[-1])
        approach = next(waypoint for waypoint in execution
                        if "APPROACH" in waypoint.flags)
        self.assertIn(approach.yaw_deg, (90.0, -90.0))

    def test_raw_to_rough_heading_sequence_is_planned_as_one_leg(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        raw_index = next(
            index for index, waypoint in enumerate(result.execution_waypoints)
            if waypoint.action == "PICK_RAW"
        )
        rough_index = next(
            index for index, waypoint in enumerate(result.execution_waypoints)
            if waypoint.action == "PLACE_ROUGH"
        )
        leg = result.execution_waypoints[raw_index + 1:rough_index + 1]
        headings = [round(waypoint.yaw_deg) for waypoint in leg]
        self.assertIn(180, headings[:3])
        # Long corridor segments use their travel axis; the service heading
        # is applied only at the rough action point.
        self.assertTrue(all(heading in (180, -90, 90)
                            for heading in headings[:-1]))
        self.assertEqual(headings[-1], -90)
        self.assertTrue(any(
            "TURN_IN_PLACE" in waypoint.flags for waypoint in leg
        ))

    def test_each_batch_uses_one_rough_and_one_storage_action(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        rough = [w for w in result.waypoints if w.action == "PLACE_ROUGH"]
        storage = [w for w in result.waypoints if w.action == "PLACE_STORAGE"]
        self.assertEqual(len(rough), 2)
        self.assertEqual(len(storage), 2)
        self.assertEqual([w.action_arg for w in rough], [1, 2])
        self.assertEqual([w.action_arg for w in storage], [1, 2])

    def test_rough_and_storage_action_points_are_batch_level(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        rough = [w for w in result.waypoints if w.action == "PLACE_ROUGH"]
        storage = [w for w in result.waypoints if w.action == "PLACE_STORAGE"]
        self.assertTrue(all(w.item_index is None and w.ring is None for w in rough + storage))

    def test_storage_entry_uses_nominal_geometry_without_site_offset(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        storage = [waypoint for waypoint in result.execution_waypoints
                   if waypoint.action == "PLACE_STORAGE"]
        self.assertEqual([waypoint.point_mm for waypoint in storage],
                         [(1180.0, 2050.0), (1180.0, 2050.0)])

    def test_storage_transit_and_turn_points_use_tighter_acceptance(self):
        from path_planner import planner_config as config
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        result=plan_task_route(make_default_map(),(165,170))
        points=[p for p in result.execution_waypoints if p.stage_id in (4,7)]
        self.assertTrue(points)
        for p in points:
            if 'PIVOT_BR_CW' in p.flags:
                self.assertEqual(p.acceptance_mm,config.MISSION_QR_RAW_PIVOT_TRACK_ERROR_MM)
            elif 'PASS_THROUGH' in p.flags:
                self.assertLessEqual(p.acceptance_mm,config.MISSION_STORAGE_PASS_THROUGH_ACCEPTANCE_MM)

    def test_storage_corners_pass_through_before_turn_in_place(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        m=make_default_map();m.add_channel_closure((1200,1200))
        result=plan_task_route(m,(165,170))
        for stage in (4,7):
            points=[p for p in result.execution_waypoints if p.stage_id==stage]
            arc=next(p for p in points if 'PIVOT_BR_CW' in p.flags)
            self.assertNotIn('STOP_ACTION',arc.flags)
            self.assertFalse(any(p.point_mm==(300,1950) for p in points))

    def test_finish_leg_does_not_switch_to_forward_before_final_docking(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        finish_leg = [
            waypoint for waypoint in result.execution_waypoints
            if waypoint.stage_id == len(result.waypoints)
            and waypoint.action == "NONE"
            and "TURN_IN_PLACE" not in waypoint.flags
        ]
        self.assertTrue(finish_leg)
        self.assertTrue(all(waypoint.motion == "REVERSE" for waypoint in finish_leg))

    def test_storage_transit_aligns_long_segments_with_travel_axis(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (165.0, 170.0), None, (165.0, 170.0)
        )
        storage_transit = [
            waypoint for waypoint in result.execution_waypoints
            if waypoint.stage_id in (4, 7)
            and waypoint.action == "NONE"
        ]
        previous = result.start_pose.point_mm
        storage_ids = {waypoint.stage_id for waypoint in storage_transit}
        for waypoint in result.execution_waypoints:
            distance = hypot(
                waypoint.point_mm[0] - previous[0],
                waypoint.point_mm[1] - previous[1],
            )
            if waypoint.stage_id in storage_ids and distance > 100.0 and 'PIVOT_BR_CW' not in waypoint.flags:
                dx = waypoint.point_mm[0] - previous[0]
                dy = waypoint.point_mm[1] - previous[1]
                self.assertTrue(
                    abs(dx) <= 1e-6 or abs(dy) <= 1e-6 or
                    any(p.corner_radius_mm and p.point_mm==previous for p in result.execution_waypoints),
                    waypoint,
                )
            previous = waypoint.point_mm

    def test_execution_route_has_no_redundant_zero_distance_pass_points(self):
        from math import hypot
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (165.0, 170.0), None, (165.0, 170.0)
        )
        previous = result.start_pose.point_mm
        for waypoint in result.execution_waypoints:
            distance = hypot(
                waypoint.point_mm[0] - previous[0],
                waypoint.point_mm[1] - previous[1],
            )
            if distance <= 1e-6:
                self.assertIn("TURN_IN_PLACE", waypoint.flags)
            previous = waypoint.point_mm


if __name__ == "__main__":
    unittest.main()
