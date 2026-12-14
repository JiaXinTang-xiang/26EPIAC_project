import unittest

from path_planner.export import build_execution_route_document, build_route_document
from path_planner.map_config import make_default_map
from path_planner.mission import (
    MissionWaypoint, _build_execution_waypoints, fixed_start_point_pose,
    plan_task_route,
)
from path_planner.planner import PlanningResult
from path_planner.route_transfer import decode_route_frames, encode_route_frames


class TranslationHeadingTests(unittest.TestCase):
    def test_qr_obstacle_detour_keeps_heading_on_short_diagonal(self):
        # Removing a safe 25 x 55 mm grid jog must not command a 24.44-degree
        # steering correction. Check the actual bytes sent to the controller.
        for obstacle in ((650, 150), (650, 250)):
            with self.subTest(obstacle=obstacle):
                plan_map = make_default_map()
                self.assertIsNotNone(plan_map.add_channel_closure(obstacle))
                result = plan_task_route(plan_map, (165, 170))
                self.assertTrue(result.success, result.reason)
                self.assertEqual(result.legs[0].path_mm[-3:], [
                    (1175, 225), (1200, 170), (1200, 215),
                ])
                decoded = decode_route_frames(encode_route_frames(build_route_document(result)))
                alignment = next(w for w in decoded.waypoints
                                 if w['stage_id'] == 1 and w['x_mm'] == 1200
                                 and w['y_mm'] == 170
                                 and 'TURN_IN_PLACE' not in w['flags'])
                self.assertEqual(alignment['yaw_deg'], -90)
                scan = next(w for w in decoded.waypoints if w['action'] == 'SCAN_QR')
                self.assertEqual(scan['yaw_deg'], 0)
                self.assertEqual(len([w for w in decoded.waypoints
                                      if w['action'] != 'NONE']), 8)

    def test_short_diagonal_translation_keeps_heading_in_every_quadrant(self):
        # These are input polylines, not fixed coordinates in production.
        for yaw, axis in ((0, (1, 0)), (90, (0, 1)),
                          (180, (-1, 0)), (-90, (0, -1))):
            for dx, dy in ((25, 55), (-25, 55), (25, -55), (-25, -55),
                           (55, 25), (-55, 25), (55, -25), (-55, -25)):
                with self.subTest(yaw=yaw, diagonal=(dx, dy)):
                    start = (500, 500)
                    corner = (500 + 500 * axis[0], 500 + 500 * axis[1])
                    correction = (corner[0] + dx, corner[1] + dy)
                    goal = (correction[0] + 500 * axis[0], correction[1] + 500 * axis[1])
                    path = [start, corner, correction, goal]
                    stage = MissionWaypoint('scan', goal, yaw_deg=yaw, action='SCAN_QR')
                    execution = _build_execution_waypoints(
                        start, yaw, [stage], [PlanningResult(True, path, 1060, 'test')]
                    )
                    target = next(w for w in execution if w.point_mm == correction)
                    self.assertEqual(target.yaw_deg, yaw)
                    self.assertFalse(any('TURN_IN_PLACE' in w.flags for w in execution))

    def test_long_diagonal_uses_orthogonal_heading_without_changing_path(self):
        path = [(0, 0), (400, 800), (1000, 800)]
        stage = MissionWaypoint('scan', path[-1], yaw_deg=0, action='SCAN_QR')
        execution = _build_execution_waypoints(
            path[0], 0, [stage], [PlanningResult(True, path, 1500, 'test')]
        )
        self.assertEqual({w.yaw_deg for w in execution}, {0, 90})
        destinations = [w.point_mm for w in execution if 'TURN_IN_PLACE' not in w.flags]
        self.assertEqual(destinations, path[1:])

    def test_diagonal_tie_prefers_existing_heading(self):
        path = [(0, 0), (500, 500), (1000, 500)]
        for yaw in (0, 90, 180, -90):
            with self.subTest(yaw=yaw):
                stage = MissionWaypoint('scan', path[-1], yaw_deg=yaw, action='SCAN_QR')
                execution = _build_execution_waypoints(
                    path[0], yaw, [stage], [PlanningResult(True, path, 1200, 'test')]
                )
                self.assertEqual(execution[0].yaw_deg, yaw)
                self.assertNotIn('TURN_IN_PLACE', execution[0].flags)

    def test_detours_preserve_action_headings_and_have_no_oblique_yaw(self):
        for sid in (1, 2):
            for obstacles in ((), ((650, 150),), ((1750, 150),),
                              ((1200, 1600),), ((650, 150), (150, 2050))):
                with self.subTest(start=sid, obstacles=obstacles):
                    plan_map = make_default_map()
                    for point in obstacles:
                        self.assertIsNotNone(plan_map.add_channel_closure(point))
                    start = fixed_start_point_pose(plan_map, sid)
                    result = plan_task_route(plan_map, start.point_mm)
                    self.assertTrue(result.success, result.reason)
                    wire = decode_route_frames(encode_route_frames(build_route_document(result)))
                    self.assertTrue(all(w['yaw_deg'] in (0, 90, 180, -90) for w in wire.waypoints))
                    actions = [w for w in wire.waypoints if w['action'] != 'NONE']
                    self.assertEqual([w['yaw_deg'] for w in actions[:-1]],
                                     [start.yaw_deg, 90, -90, 180, 90, -90, 180])
                    self.assertIn('IGNORE_YAW', actions[-1]['flags'])

    def test_single_segment_export_does_not_command_shallow_diagonal_yaw(self):
        path = [(165, 170), (1165, 180), (1215, 225), (1215, 800), (1800, 800)]
        document = build_execution_route_document(PlanningResult(True, path, 1640, 'test'))
        wire = decode_route_frames(encode_route_frames(document))
        self.assertTrue(all(w['yaw_deg'] in (0, 90, 180, -90) for w in wire.waypoints))
        self.assertEqual(document['start_pose']['yaw_deg'], 0)
        self.assertEqual([w['yaw_deg'] for w in wire.waypoints[:3]], [0, 0, 0])
        self.assertEqual(wire.waypoints[3]['yaw_deg'], 90)
        self.assertEqual([(w['x_mm'], w['y_mm']) for w in wire.waypoints], path)
        self.assertIn('IGNORE_YAW', wire.waypoints[-1]['flags'])


if __name__ == '__main__':
    unittest.main()
