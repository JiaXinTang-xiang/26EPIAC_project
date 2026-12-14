import unittest
import json
import tempfile
from types import SimpleNamespace
from pathlib import Path


class _FakeCanvas:
    def __init__(self):
        self.rectangles = []
        self.arcs = []
        self.texts = []
        self.lines = []
        self.polygons = []
        self.ovals = []

    def delete(self, *args, **kwargs):
        pass

    def create_rectangle(self, *args, **kwargs):
        self.rectangles.append((args, kwargs))

    def create_text(self, *args, **kwargs):
        self.texts.append((args, kwargs))

    def create_arc(self, *args, **kwargs):
        self.arcs.append((args, kwargs))

    def create_line(self, *args, **kwargs):
        self.lines.append((args, kwargs))

    def create_oval(self, *args, **kwargs):
        self.ovals.append((args, kwargs))

    def create_polygon(self, *args, **kwargs):
        self.polygons.append((args, kwargs))


class _FakeVar:
    def __init__(self, value=""):
        self.value = value

    def get(self):
        return self.value

    def set(self, value):
        self.value = value


class _FakeDetails:
    def __init__(self):
        self.content = ""

    def configure(self, **kwargs):
        pass

    def delete(self, *args):
        self.content = ""

    def insert(self, _position, text):
        self.content += text


class GuiSmokeTests(unittest.TestCase):
    def test_qr_corner_choice_and_reason_remain_in_details_after_upload_status_changes(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map
        for center, enabled in (((1200, 1650), True), ((1200, 1500), True), ((1200, 1200), False)):
            with self.subTest(center=center):
                app = object.__new__(PathPlannerApp)
                app.plan_map = make_default_map()
                app.plan_map.add_channel_closure(center)
                app.start_mm = app.goal_mm = (165., 170.)
                app.last_task_result = app.last_result = None
                app.status_var = _FakeVar()
                app.details = _FakeDetails()
                app._draw_map = lambda: None
                app._plan_task()
                app.status_var.set("OK：路线1下发成功")
                self.assertIn(app.last_task_result.reason, app.details.content)
                self.assertIn("扫码后右弯：连续圆角" if enabled else
                              "扫码后右弯：普通航点与原地转向", app.details.content)

    def test_qr_raw_leg_draws_arc_only_when_execution_contains_corner_flag(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route, qr_raw_pivot_poses
        for center, enabled in (((1200, 1650), True), ((1200, 1500), True), ((1200, 1200), False)):
            with self.subTest(center=center):
                app = object.__new__(PathPlannerApp)
                plan_map = app.plan_map = make_default_map()
                plan_map.add_channel_closure(center)
                app.canvas = _FakeCanvas()
                app.CANVAS_SIZE = 720
                result = plan_task_route(plan_map, (165., 170.), None, (165., 170.))
                app._draw_task_route(result)
                color = app.TASK_ROUTE_COLORS[1]
                lines = [args for args, options in app.canvas.lines
                         if options.get("tags") == "task_route" and options.get("fill") == color]
                self.assertEqual(len(lines), 1)
                plotted = set(zip(lines[0][0::2], lines[0][1::2]))
                mid, _ = qr_raw_pivot_poses((1160., 1155.))[45]
                self.assertEqual(app._world_to_canvas(mid) in plotted, enabled)

    def test_unused_route_controls_are_removed_from_gui(self):
        source = (Path(__file__).resolve().parents[1] / "path_planner" / "gui.py").read_text(
            encoding="utf-8"
        )
        for label in ("规划单段路线", "生成最小测试路线", "取消任务"):
            self.assertNotIn(label, source)
        for callback in ("_plan(", "_make_minimal_test_route", "_cancel_route_on_car"):
            self.assertNotIn(callback, source)

    def test_storage_transit_route_is_drawn_and_can_be_encoded_for_download(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map
        from path_planner.export import build_route_document
        from path_planner.route_transfer import encode_route_frames

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        self.assertIsNotNone(app.plan_map.add_channel_closure((1200.0, 1650.0)))
        app.canvas = _FakeCanvas()
        app.CANVAS_SIZE = 720
        app.start_mm = app.goal_mm = (165.0, 170.0)
        app.last_result = app.last_task_result = None
        app.status_var = _FakeVar()
        app.details = _FakeDetails()
        app._plan_task()

        self.assertTrue(app.last_task_result.success, app.last_task_result.reason)
        self.assertTrue(any(options.get("tags") == "task_route"
                            for _, options in app.canvas.lines))
        source = app._route_source()
        self.assertGreater(len(source.execution_waypoints), 0)
        self.assertGreater(len(encode_route_frames(build_route_document(source))), 2)

    def test_task_planning_failure_is_explained_in_details_and_download_error(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map
        from path_planner.model import Rect

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.plan_map.forbidden_rects.append(Rect(0.0, 500.0, 2400.0, 600.0))
        app.start_mm = app.goal_mm = (165.0, 170.0)
        app.last_result = app.last_task_result = None
        app.status_var = _FakeVar()
        app.details = _FakeDetails()
        app._draw_map = lambda: None
        app._plan_task()

        self.assertFalse(app.last_task_result.success)
        self.assertIn(app.last_task_result.reason, app.details.content)
        with self.assertRaises(RuntimeError) as error:
            app._route_source()
        self.assertIn(app.last_task_result.reason, str(error.exception))

    def test_route_controls_send_loaded_json_and_control_commands(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        from path_planner.export import build_route_document

        class FakeTransport:
            connected = True

            def __init__(self):
                self.calls = []

            def send_route(self, value, *, route_id):
                self.calls.append(("route", value, route_id))

            def send_pose_base(self, x_mm, y_mm, yaw_deg):
                self.calls.append(("base", x_mm, y_mm, yaw_deg))

            def send_route_start(self, route_id):
                self.calls.append(("start", route_id))

            def request_route_status(self, route_id):
                self.calls.append(("status", route_id))

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        document = build_route_document(result)
        app = object.__new__(PathPlannerApp)
        app.transport = FakeTransport()
        app.last_result = result
        app.loaded_route_document = document
        app.route_id_var = _FakeVar("9")
        app.status_var = _FakeVar()

        app._send_route_to_car()
        app._start_route_on_car()
        app._request_route_status()

        self.assertEqual([call[0] for call in app.transport.calls],
                         ["route", "start", "status"])
        self.assertEqual(app.transport.calls[0][2], 9)

    def test_teb_uses_imported_route_json(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map

        class FakeTransport:
            connected = True

            def __init__(self):
                self.calls = []

            def send_trajectory(self, samples, *, session_id):
                self.calls.append((samples, session_id))

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.transport = FakeTransport()
        app.route_id_var = _FakeVar("7")
        app.status_var = _FakeVar()
        app.loaded_route_document = {
            "schema": "mission-route",
            "version": 2,
            "waypoints": [
                {"x_mm": 165, "y_mm": 170, "yaw_deg": 0,
                 "timeout_ms": 15000, "acceptance_mm": 40,
                 "flags": [], "action": "NONE", "action_arg": 0, "stage_id": 0},
                {"x_mm": 400, "y_mm": 170, "yaw_deg": 0,
                 "timeout_ms": 15000, "acceptance_mm": 40,
                 "flags": [], "action": "NONE", "action_arg": 0, "stage_id": 0},
                {"x_mm": 400, "y_mm": 400, "yaw_deg": 90,
                 "timeout_ms": 15000, "acceptance_mm": 40,
                 "flags": ["STOP_ACTION", "IGNORE_YAW"], "action": "FINISH",
                 "action_arg": 0, "stage_id": 0},
            ],
        }
        app.last_task_result = None
        app.last_result = None

        app._send_teb_to_car()

        self.assertEqual(len(app.transport.calls), 1)
        samples, session_id = app.transport.calls[0]
        self.assertEqual(session_id, 7)
        self.assertEqual((samples[0].x_mm, samples[0].y_mm), (165.0, 170.0))
        self.assertEqual((samples[-1].x_mm, samples[-1].y_mm), (400.0, 400.0))
        self.assertEqual(samples[-1].yaw_deg, 90.0)

    def test_teb_start_requires_successful_commit(self):
        from path_planner.gui import PathPlannerApp

        class FakeTransport:
            connected = True

            def __init__(self):
                self.started = []

            def send_trajectory_start(self, session_id):
                self.started.append(session_id)

        app = object.__new__(PathPlannerApp)
        app.transport = FakeTransport()
        app.route_id_var = _FakeVar("8")
        app.status_var = _FakeVar()
        app.teb_committed_session_id = None

        app._start_teb_on_car()

        self.assertEqual(app.transport.started, [])
        self.assertIn("0x3B", app.status_var.value)

    def test_teb_import_can_select_corner_preserving_config(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map

        class FakeTransport:
            connected = True

            def __init__(self):
                self.samples = None

            def send_trajectory(self, samples, *, session_id):
                self.samples = samples

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.transport = FakeTransport()
        app.route_id_var = _FakeVar("8")
        app.status_var = _FakeVar()
        app.last_task_result = None
        app.last_result = None
        app.loaded_route_document = {
            "schema": "mission-route", "version": 2,
            "teb": {
                "node_count": 16,
                "horizon_ms": 1500,
                "gradient_iterations": 0,
                "max_speed_mm_s": 700,
            },
            "waypoints": [
                {"x_mm": 900, "y_mm": 375, "yaw_deg": 0,
                 "timeout_ms": 15000, "acceptance_mm": 40,
                 "flags": [], "action": "NONE", "action_arg": 0, "stage_id": 0},
                {"x_mm": 1160, "y_mm": 375, "yaw_deg": 0,
                 "timeout_ms": 15000, "acceptance_mm": 40,
                 "flags": [], "action": "NONE", "action_arg": 0, "stage_id": 0},
                {"x_mm": 1160, "y_mm": 1175, "yaw_deg": 90,
                 "timeout_ms": 15000, "acceptance_mm": 40,
                 "flags": ["STOP_ACTION", "IGNORE_YAW"], "action": "FINISH",
                 "action_arg": 0, "stage_id": 0},
            ],
        }

        app._send_teb_to_car()

        self.assertIsNotNone(app.transport.samples)
        self.assertEqual(len(app.transport.samples), 16)
        self.assertEqual(app.transport.samples[-1].yaw_deg, 90.0)

    def test_start_point_updates_do_not_clear_imported_route(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.start_point_id = None
        app.start_point_var = _FakeVar()
        app.last_result = None
        app.last_task_result = None
        app.loaded_route_document = {
            "schema": "mission-route", "version": 2,
            "waypoints": [{
                "x_mm": 165, "y_mm": 170, "yaw_deg": 0,
                "timeout_ms": 15000, "acceptance_mm": 50,
                "flags": [], "action": "NONE", "action_arg": 0, "stage_id": 0,
            }],
        }
        app._draw_map = lambda: None

        app._apply_start_point(2)

        self.assertIsNotNone(app.loaded_route_document)

    def test_imported_route_waypoints_are_drawn_on_map(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.canvas = _FakeCanvas()
        app.CANVAS_SIZE = 720
        app.start_mm = None
        app.goal_mm = None
        app.last_result = None
        app.last_task_result = None
        app.loaded_route_document = {
            "schema": "mission-route", "version": 2,
            "waypoints": [
                {"x_mm": 165, "y_mm": 170, "yaw_deg": 0},
                {"x_mm": 900, "y_mm": 170, "yaw_deg": 0},
                {"x_mm": 900, "y_mm": 375, "yaw_deg": 90},
            ],
        }

        app._draw_map()

        self.assertTrue(any(
            options.get("tags") == "loaded_route"
            for _, options in app.canvas.lines
        ))
        self.assertEqual(
            sum(options.get("tags") == "loaded_waypoint"
                for _, options in app.canvas.ovals),
            3,
        )

    def test_load_route_json_validates_mission_route_document(self):
        from path_planner.gui import PathPlannerApp

        app = object.__new__(PathPlannerApp)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "route.json"
            path.write_text(json.dumps({
                "schema": "mission-route", "version": 2,
                "waypoints": [{
                    "x_mm": 100, "y_mm": 200, "yaw_deg": 0,
                    "timeout_ms": 1000, "acceptance_mm": 40,
                    "flags": [], "action": "NONE", "action_arg": 0,
                    "stage_id": 1,
                }],
            }), encoding="utf-8")
            document = app._load_route_json(path)

        self.assertEqual(document["schema"], "mission-route")
        self.assertEqual(len(document["waypoints"]), 1)

    def test_map_draw_handles_station_labels(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.canvas = _FakeCanvas()
        app.CANVAS_SIZE = 720
        app.start_mm = None
        app.goal_mm = None
        app.last_result = None
        app._draw_map()

    def test_robot_marker_is_drawn_at_real_chassis_size(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.canvas = _FakeCanvas()
        app.CANVAS_SIZE = 720
        app._draw_robot((1200.0, 1200.0), "#178546", "起点")

        args, _ = app.canvas.rectangles[-1]
        self.assertAlmostEqual(abs(args[2] - args[0]), 78.0)
        self.assertAlmostEqual(abs(args[3] - args[1]), 81.0)

    def test_oriented_robot_uses_length_along_yaw_and_draws_front_arrow(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.canvas = _FakeCanvas()
        app.CANVAS_SIZE = 720

        app._draw_oriented_robot(
            (1200.0, 1200.0), 0.0, "#178546", "起点", "#d8f0df"
        )

        coordinates, kwargs = app.canvas.polygons[-1]
        xs = coordinates[0::2]
        ys = coordinates[1::2]
        self.assertAlmostEqual(max(xs) - min(xs), 81.0)
        self.assertAlmostEqual(max(ys) - min(ys), 78.0)
        self.assertEqual(kwargs.get("tags"), "robot_body")
        heading_lines = [
            (args, options) for args, options in app.canvas.lines
            if options.get("tags") == "robot_heading"
        ]
        self.assertEqual(len(heading_lines), 1)
        self.assertGreater(heading_lines[0][0][2], heading_lines[0][0][0])

    def test_map_draws_raw_semicircle_and_processing_ring_numbers(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.canvas = _FakeCanvas()
        app.CANVAS_SIZE = 720
        app.start_mm = None
        app.goal_mm = None
        app.last_result = None
        app._draw_map()

        self.assertEqual(len(app.canvas.arcs), 1)
        labels = [kwargs.get("text") for _, kwargs in app.canvas.texts]
        self.assertGreaterEqual(labels.count("1"), 2)
        self.assertGreaterEqual(labels.count("2"), 2)
        self.assertGreaterEqual(labels.count("3"), 2)

    def test_task_route_button_builds_mission_stage_list(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.canvas = _FakeCanvas()
        app.CANVAS_SIZE = 720
        app.start_mm = (150.0, 150.0)
        app.goal_mm = (2250.0, 150.0)
        app.last_result = None
        app.last_task_result = None
        app.task_code_var = _FakeVar("156+123+516+231")
        app.status_var = _FakeVar()
        app.details = _FakeDetails()
        app._plan_task()

        self.assertTrue(app.last_task_result.success)
        self.assertIn("BATCH1_ROUGH", app.details.content)
        self.assertIn("BATCH2_STORAGE", app.details.content)

    def test_task_route_uses_stage_colors_and_direction_arrows(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.canvas = _FakeCanvas()
        app.CANVAS_SIZE = 720
        app.start_mm = (150.0, 150.0)
        app.goal_mm = (2250.0, 150.0)
        app.last_task_result = plan_task_route(
            app.plan_map, app.start_mm, "156+123+516+231", app.goal_mm
        )
        app.last_result = app.last_task_result
        app._draw_map()

        route_lines = [
            kwargs for _, kwargs in app.canvas.lines
            if kwargs.get("tags") == "task_route"
        ]
        arrow_lines = [
            kwargs for _, kwargs in app.canvas.lines
            if kwargs.get("tags") == "task_arrow"
        ]
        self.assertEqual(len(route_lines), len(app.last_task_result.legs))
        self.assertEqual(
            len({kwargs.get("fill") for kwargs in route_lines}),
            len(app.last_task_result.legs),
        )
        self.assertGreaterEqual(len(arrow_lines), len(app.last_task_result.legs))
        self.assertTrue(all(kwargs.get("arrow") is not None for kwargs in arrow_lines))
        task_headings = [
            kwargs for _, kwargs in app.canvas.lines
            if kwargs.get("tags") == "task_heading"
        ]
        self.assertEqual(len(task_headings), len(app.last_task_result.waypoints))
        self.assertTrue(all(
            kwargs.get("fill") == "#111827" for kwargs in task_headings
        ))
        entries = [p for p in app.last_task_result.execution_waypoints if p.entry_length_mm]
        entry_lines = [args for args, kwargs in app.canvas.lines
                       if kwargs.get('tags') == 'entry_rotation']
        entry_headings = [kwargs for _, kwargs in app.canvas.lines
                          if kwargs.get('tags') == 'entry_rotation_heading']
        self.assertEqual(len(entry_lines), len(entries))
        self.assertEqual(len(entry_headings), len(entries)*3)
        self.assertTrue(all(kwargs.get('fill') == '#0891b2' for kwargs in entry_headings))
        for p, line in zip(entries, entry_lines):
            i = app.last_task_result.execution_waypoints.index(p)
            start = app.last_task_result.execution_waypoints[i-1].point_mm
            self.assertEqual(tuple(line), (*app._world_to_canvas(start), *app._world_to_canvas(p.point_mm)))
        execution_markers = [
            kwargs for _, kwargs in app.canvas.ovals
            if kwargs.get("tags") == "execution_waypoint"
        ]
        self.assertEqual(
            len(execution_markers), len(app.last_task_result.execution_waypoints)
        )
        labels = [kwargs.get("text", "") for _, kwargs in app.canvas.texts]
        self.assertTrue(any("90°" in label for label in labels))

    def test_start_and_goal_are_drawn_with_zone_headings(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.canvas = _FakeCanvas()
        app.CANVAS_SIZE = 720
        app.start_mm = (2250.0, 150.0)
        app.goal_mm = (150.0, 150.0)
        app.last_result = None
        app.last_task_result = None
        app._draw_map()

        heading_lines = [
            args for args, kwargs in app.canvas.lines
            if kwargs.get("tags") == "robot_heading"
        ]
        self.assertEqual(len(heading_lines), 2)
        self.assertLess(heading_lines[0][2], heading_lines[0][0])
        self.assertGreater(heading_lines[1][2], heading_lines[1][0])

    def test_task_route_start_point_selects_default_return_zone(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.start_mm = (150.0, 150.0)
        app.goal_mm = None
        app.canvas = _FakeCanvas()
        app.start_point_id = 2
        app.last_result = None
        app.last_task_result = None
        app.task_code_var = _FakeVar("156+123+516+231")
        app.status_var = _FakeVar()
        app.details = _FakeDetails()

        app._plan_task()

        self.assertIsNotNone(app.last_task_result)
        self.assertTrue(app.last_task_result.success)
        self.assertEqual(app.last_task_result.start_pose.zone, "启停区2")
        self.assertEqual(app.last_task_result.goal_pose.zone, "启停区2")

    def test_single_route_also_has_direction_arrow(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map
        from path_planner.planner import plan_route

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.canvas = _FakeCanvas()
        app.CANVAS_SIZE = 720
        app.start_mm = (150.0, 1200.0)
        app.goal_mm = (2250.0, 1200.0)
        app.last_task_result = None
        app.last_result = plan_route(app.plan_map, app.start_mm, app.goal_mm)
        app._draw_map()

        self.assertTrue(any(
            kwargs.get("tags") == "route_arrow" and kwargs.get("arrow") is not None
            for _, kwargs in app.canvas.lines
        ))

    def test_dragging_start_keeps_chassis_inside_start_zone(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.canvas = _FakeCanvas()
        app.CANVAS_SIZE = 720
        app.start_mm = None
        app.goal_mm = None
        app.last_result = None
        app.last_task_result = None
        app.mode = _FakeVar("start")
        app.status_var = _FakeVar()
        app.coordinate_var = _FakeVar()
        app.dragging_mode = None
        app._draw_map = lambda: None

        app._on_canvas_press(SimpleNamespace(x=10, y=710))
        app._on_canvas_drag(SimpleNamespace(x=40, y=670))
        app._on_canvas_release(SimpleNamespace(x=40, y=670))

        self.assertIsNotNone(app.start_mm)
        self.assertTrue(app.plan_map.robot_fits_station(app.start_mm, "启停区2"))

    def test_dragging_obstacle_saves_legal_drop_position(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.canvas = _FakeCanvas()
        app.CANVAS_SIZE = 720
        app.start_mm = None
        app.goal_mm = None
        app.last_result = None
        app.last_task_result = None
        app.mode = _FakeVar("add")
        app.status_var = _FakeVar()
        app.coordinate_var = _FakeVar()
        app.dragging_mode = None
        app.dragging_station = None
        app.dragging_obstacle_mm = None
        app._draw_map = lambda: None

        app._on_canvas_press(SimpleNamespace(x=360, y=360))
        app._on_canvas_drag(SimpleNamespace(x=390, y=360))
        app._on_canvas_release(SimpleNamespace(x=390, y=360))

        self.assertIsNone(app.dragging_obstacle_mm)
        self.assertEqual(len(app.plan_map.closures), 1)
        self.assertEqual(app.plan_map.closures[0].channel_id, "free")
        self.assertAlmostEqual(app.plan_map.closures[0].center_mm[0], 1300.0, delta=100.0)

    def test_dragging_obstacle_keeps_last_legal_position_when_drop_is_forbidden(self):
        from path_planner.gui import PathPlannerApp
        from path_planner.map_config import make_default_map

        app = object.__new__(PathPlannerApp)
        app.plan_map = make_default_map()
        app.canvas = _FakeCanvas()
        app.CANVAS_SIZE = 720
        app.start_mm = None
        app.goal_mm = None
        app.last_result = None
        app.last_task_result = None
        app.mode = _FakeVar("add")
        app.status_var = _FakeVar()
        app.coordinate_var = _FakeVar()
        app.dragging_mode = None
        app.dragging_station = None
        app.dragging_obstacle_mm = None
        app._draw_map = lambda: None

        app._on_canvas_press(SimpleNamespace(x=360, y=360))
        legal = app.dragging_obstacle_mm
        app._on_canvas_drag(SimpleNamespace(x=120, y=360))
        app._on_canvas_release(SimpleNamespace(x=120, y=360))

        self.assertEqual(len(app.plan_map.closures), 1)
        self.assertEqual(app.plan_map.closures[0].center_mm, legal)


if __name__ == "__main__":
    unittest.main()
