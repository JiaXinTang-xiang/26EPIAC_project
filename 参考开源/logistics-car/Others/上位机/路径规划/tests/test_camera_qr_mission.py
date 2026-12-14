import unittest


class CameraQrMissionTests(unittest.TestCase):
    def test_route_can_be_planned_without_a_task_code(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (165.0, 170.0), None, (165.0, 170.0)
        )

        self.assertTrue(result.success)
        self.assertEqual(result.task.normalized, "camera-qr")
        self.assertEqual(
            [waypoint.action for waypoint in result.waypoints],
            [
                "SCAN_QR", "PICK_RAW", "PLACE_ROUGH", "PLACE_STORAGE",
                "PICK_RAW", "PLACE_ROUGH", "PLACE_STORAGE", "FINISH",
            ],
        )

    def test_gui_mission_planner_does_not_require_task_code_input(self):
        import inspect
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map

        gui_source = inspect.getsource(PathPlannerApp)
        self.assertNotIn("task_code_var", gui_source)

        class FakeVar:
            def __init__(self, value=""):
                self.value = value

            def set(self, value):
                self.value = value

            def get(self):
                return self.value

        class FakeDetails:
            def configure(self, **kwargs):
                pass

            def delete(self, *args):
                pass

            def insert(self, *args):
                pass

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.start_mm = (165.0, 170.0)
        app.goal_mm = (165.0, 170.0)
        app.start_point_id = 2
        app.last_result = None
        app.last_task_result = None
        app.status_var = FakeVar()
        app.details = FakeDetails()
        app._draw_map = lambda: None

        app._plan_task()

        self.assertIsNotNone(app.last_task_result)
        self.assertEqual(app.last_task_result.task.normalized, "camera-qr")

    def test_route_uses_middle_corridor_between_work_areas(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (165.0, 170.0), None, (165.0, 170.0)
        )

        raw_to_rough = result.legs[2].path_mm
        rough_to_storage = result.legs[3].path_mm
        self.assertTrue(any(abs(point[1] - 1200.0) < 100.0
                            for point in raw_to_rough))
        self.assertFalse(any(point[1] == 300.0 for point in raw_to_rough))
        self.assertTrue(any(1100.0 < point[0] < 1300.0
                            for point in rough_to_storage))

    def test_work_area_route_does_not_use_diagonal_corner_segments(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (165.0, 170.0), None, (165.0, 170.0)
        )
        # The chassis route is executed as cardinal corridor moves.  A
        # diagonal A* edge at a work-area corner becomes an uncommanded small
        # heading correction on the real vehicle.
        for leg in result.legs[1:2]:
            for start, end in zip(leg.path_mm, leg.path_mm[1:]):
                self.assertTrue(
                    abs(start[0] - end[0]) <= 10.0 or
                    abs(start[1] - end[1]) <= 10.0,
                    (start, end),
                )

    def test_qr_and_storage_transitions_keep_cardinal_segments(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        from path_planner.planner_config import MISSION_DEBUG_QR_APPROACH_POINT_MM
        from path_planner.mission import _storage_transit_y

        result = plan_task_route(
            make_default_map(), (165.0, 170.0), None, (165.0, 170.0)
        )

        # The QR approach first reaches the centerline, then moves outward
        # from the QR boundary as a dedicated axis-aligned segment.
        self.assertEqual(result.legs[0].path_mm[-1],
                         MISSION_DEBUG_QR_APPROACH_POINT_MM)
        self.assertTrue(all(
            abs(start[0] - end[0]) <= 1e-6 or
            abs(start[1] - end[1]) <= 1e-6
            for start, end in zip(result.legs[0].path_mm[-3:],
                                  result.legs[0].path_mm[-2:])
        ))

        # The second-batch raw leg leaves storage along the upper corridor;
        # it must not first drift to a diagonal grid centre and then return.
        storage_to_raw = result.legs[4].path_mm
        self.assertEqual(storage_to_raw[:2], [(1180.0, 2050.0),
                                              (1180.0, _storage_transit_y(make_default_map()))])
        self.assertTrue(all(
            abs(start[0] - end[0]) <= 1e-6 or
            abs(start[1] - end[1]) <= 1e-6
            for start, end in zip(storage_to_raw, storage_to_raw[1:])
        ))

    def test_both_storage_visits_use_the_same_nominal_geometry_target(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        from path_planner.mission import _storage_transit_y

        for task in (None, "534+312+543+213"):
            for start in ((165.0, 170.0), (2235.0, 170.0)):
                for goal in ((165.0, 170.0), (2235.0, 170.0)):
                    with self.subTest(task=task, start=start, goal=goal):
                        result = plan_task_route(make_default_map(), start, task, goal)
                        self.assertTrue(result.success, result.reason)
                        for waypoints in (result.waypoints, result.execution_waypoints):
                            self.assertEqual(
                                [point.point_mm for point in waypoints
                                 if point.action == "PLACE_STORAGE"],
                                [(1180.0, 2050.0), (1180.0, 2050.0)],
                            )

    def test_storage_route_does_not_depend_on_second_batch_site_offset(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        for blocked in (False, True):
            with self.subTest(blocked=blocked):
                plan_map = make_default_map()
                if blocked:
                    self.assertIsNotNone(plan_map.add_channel_closure((1200.0, 1650.0)))
                result = plan_task_route(plan_map, (165.0, 170.0))
                self.assertTrue(result.success, result.reason)
                path = result.legs[6].path_mm
                for start, end in zip(path, path[1:]):
                    for index in range(101):
                        point = tuple(a + (b-a) * index / 100 for a, b in zip(start, end))
                        self.assertTrue(plan_map.can_place_robot(point), point)

    def test_storage_entries_keep_cardinal_segments_in_route_and_execution(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route, _storage_transit_y

        plan_map = make_default_map()
        result = plan_task_route(plan_map, (165.0, 170.0), None, (165.0, 170.0))
        self.assertTrue(result.success, result.reason)
        for stage_id, (stage, leg) in enumerate(zip(result.waypoints, result.legs), 1):
            if stage.action != "PLACE_STORAGE":
                continue
            with self.subTest(batch=stage.batch):
                self.assertEqual(leg.path_mm, [
                    (305.0, 1200.0),
                    (1190.0, 1200.0),
                    (1190.0, 1190.0),
                    (1190.0, _storage_transit_y(plan_map)),
                    (1180.0, _storage_transit_y(plan_map)),
                    (1180.0, 2050.0),
                ])
                execution_path = [leg.path_mm[0]] + [
                    point.point_mm for point in result.execution_waypoints
                    if point.stage_id == stage_id
                ]
                for path in (leg.path_mm, execution_path):
                    for start, end in zip(path, path[1:]):
                        self.assertTrue(
                            abs(start[0] - end[0]) <= 1e-6 or
                            abs(start[1] - end[1]) <= 1e-6, (start, end),
                        )
                        for index in range(101):
                            point = tuple(a + (b - a) * index / 100
                                          for a, b in zip(start, end))
                            self.assertTrue(plan_map.can_place_robot(point), point)

    def test_closed_north_corridor_does_not_force_storage_detour_through_middle(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        plan_map = make_default_map()
        self.assertIsNotNone(plan_map.add_channel_closure((1200.0, 1600.0)))
        result = plan_task_route(plan_map, (165.0, 170.0), None, (165.0, 170.0))
        self.assertTrue(result.success, result.reason)
        for stage_id, (stage, leg) in enumerate(zip(result.waypoints, result.legs), 1):
            if stage.action != "PLACE_STORAGE":
                continue
            with self.subTest(batch=stage.batch):
                # The west perimeter is open: taking the east perimeter
                # after a mandatory midpoint nearly doubles this leg.
                self.assertTrue(all(point[0] <= 1200.0 for point in leg.path_mm))
                execution_path = [leg.path_mm[0]] + [
                    point.point_mm for point in result.execution_waypoints
                    if point.stage_id == stage_id
                ]
                for path in (leg.path_mm, execution_path):
                    self.assertEqual(path[-1], (1180.0, 2050.0))
                    for start, end in zip(path, path[1:]):
                        self.assertTrue(
                            abs(start[0] - end[0]) <= 1e-6 or
                            abs(start[1] - end[1]) <= 1e-6, (start, end),
                        )
                        for index in range(101):
                            point = tuple(a + (b - a) * index / 100
                                          for a, b in zip(start, end))
                            self.assertTrue(plan_map.can_place_robot(point), point)

    def test_storage_transit_stays_at_action_height_instead_of_docking_afterwards(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route, _storage_transit_y

        for goal in ((165.0, 170.0), (2235.0, 170.0)):
            with self.subTest(goal=goal):
                plan_map = make_default_map()
                self.assertIsNotNone(plan_map.add_channel_closure((1200.0, 1650.0)))
                result = plan_task_route(plan_map, (165.0, 170.0), None, goal)
                self.assertTrue(result.success, result.reason)
                for stage_id in (4, 5, 7, 8):
                    leg = result.legs[stage_id - 1]
                    transit_points = leg.path_mm[1:-1]
                    self.assertLessEqual(max(point[1] for point in transit_points),
                                         _storage_transit_y(plan_map))
                    # 圆角可移动虚拟顶点并抬高出口，不能用旧通行线高度代替实体检查。
                    self.assertTrue(all(plan_map.can_place_oriented_robot(
                        point.point_mm,point.yaw_deg,5,safety_margin_mm=0)
                        for point in result.execution_waypoints if point.stage_id == stage_id))
                    # Check the complete body along the lowered transit,
                    # including the yellow obstacle edges and the storage area.
                    for start, end in zip(leg.path_mm, leg.path_mm[1:]):
                        for index in range(101):
                            point = tuple(a + (b - a) * index / 100
                                          for a, b in zip(start, end))
                            self.assertTrue(plan_map.can_place_robot(point), point)
                            self.assertFalse(plan_map.robot_footprint(point).intersects(
                                plan_map.station_regions["暂存区"]
                            ), point)

    def test_storage_return_uses_the_nominal_geometry_target(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        plan_map = make_default_map()
        result = plan_task_route(plan_map, (165.0, 170.0), None, (165.0, 170.0))
        self.assertTrue(result.success, result.reason)
        self.assertEqual(result.waypoints[3].point_mm, (1180.0, 2050.0))
        return_leg = result.legs[-1]
        from path_planner.mission import _storage_transit_y
        self.assertLessEqual(max(point[1] for point in return_leg.path_mm[1:-1]),
                             _storage_transit_y(plan_map))
        for start, end in zip(return_leg.path_mm, return_leg.path_mm[1:]):
            for index in range(101):
                point = tuple(a + (b - a) * index / 100 for a, b in zip(start, end))
                self.assertTrue(plan_map.can_place_robot(point), point)
                self.assertFalse(plan_map.robot_footprint(point).intersects(
                    plan_map.station_regions["暂存区"]
                ), point)

    def test_qr_to_first_raw_prefers_one_corner_north_corridor(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        from path_planner.planner_config import (
            MISSION_DEBUG_QR_APPROACH_POINT_MM,
            MISSION_DEBUG_RAW_APPROACH_POINT_MM,
        )

        result = plan_task_route(
            make_default_map(), (165.0, 170.0), None, (165.0, 170.0)
        )
        qr_to_raw = result.legs[1].path_mm
        qr_target = MISSION_DEBUG_QR_APPROACH_POINT_MM
        self.assertEqual(qr_to_raw, [
            qr_target,
            (qr_target[0], 1185.0),
            MISSION_DEBUG_RAW_APPROACH_POINT_MM,
        ])

    def test_qr_to_first_raw_falls_back_when_north_corridor_is_closed(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        plan_map = make_default_map()
        # Keep the closure above the QR outward offset so the QR approach
        # remains reachable while the north corridor is blocked.
        self.assertIsNotNone(plan_map.add_channel_closure((1200.0, 800.0)))
        result = plan_task_route(
            plan_map, (165.0, 170.0), None, (165.0, 170.0)
        )
        self.assertTrue(result.success)
        qr_to_raw = result.legs[1].path_mm
        self.assertNotEqual(qr_to_raw[:2], [
            (1200.0, 370.0),
            (1200.0, 1210.0),
        ])


if __name__ == "__main__":
    unittest.main()
