import tempfile
import unittest
from pathlib import Path


class ProtocolTests(unittest.TestCase):
    def test_frame_round_trip(self):
        from path_planner.serial_protocol import decode_frames, encode_frame

        raw = encode_frame(0x20, b"preview")
        frames = decode_frames(bytearray(raw))
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].message_type, 0x20)
        self.assertEqual(frames[0].payload, b"preview")

    def test_bad_crc_is_rejected(self):
        from path_planner.serial_protocol import decode_frames, encode_frame

        raw = bytearray(encode_frame(0x20, b"preview"))
        raw[-1] ^= 0xFF
        self.assertEqual(decode_frames(raw), [])

    def test_route_export_contains_millimetre_waypoints(self):
        from path_planner.export import export_route
        from path_planner.planner import PlanningResult

        with tempfile.TemporaryDirectory() as temp_dir:
            output = Path(temp_dir) / "route.json"
            export_route(
                PlanningResult(True, [(100.0, 200.0)], 0.0, "ok"),
                output,
                {"map": "2400x2400"},
            )
            self.assertIn('"waypoints_mm"', output.read_text(encoding="utf-8"))

    def test_route_export_contains_motion_metadata(self):
        from path_planner.export import build_route_document
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        result = plan_task_route(
            make_default_map(), (150.0, 150.0), "156+123+516+231", (2250.0, 150.0)
        )
        document = build_route_document(result)
        self.assertIn("motion", document["waypoints"][0])
        self.assertIn("turn_deg", document["waypoints"][0])

    def test_task_route_export_contains_task_code_and_stages(self):
        from path_planner.export import build_route_document, export_route
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route

        with tempfile.TemporaryDirectory() as temp_dir:
            output = Path(temp_dir) / "task-route.json"
            result = plan_task_route(
                make_default_map(),
                (150.0, 150.0),
                "156+123+516+231",
                (2250.0, 150.0),
            )
            document = build_route_document(result, {"source": "test"})
            self.assertEqual(document["schema"], "mission-route")
            self.assertEqual(document["version"], 3)
            self.assertEqual(document["coordinate_system"]["origin"], "left-bottom")
            self.assertEqual(document["coordinate_system"]["yaw_zero"], "+X")
            self.assertEqual(document["start_pose"]["zone"], "启停区2")
            self.assertEqual(document["start_pose"]["yaw_deg"], 0.0)
            self.assertEqual(document["goal_pose"]["zone"], "启停区1")
            self.assertEqual(document["goal_pose"]["yaw_deg"], 180.0)
            self.assertEqual(len(document["stages"]), 8)
            self.assertEqual(
                len(document["waypoints"]), len(result.execution_waypoints)
            )
            first = document["waypoints"][0]
            self.assertEqual(
                set(first),
                {
                    "index", "stage_id", "stage", "x_mm", "y_mm", "yaw_deg",
                    "timeout_ms", "acceptance_mm", "flags", "action", "action_arg",
                    "motion", "turn_deg", "corner_radius_mm", "corner_sweep_deg", "entry_length_mm",
                },
            )
            self.assertEqual(document["waypoints"][-1]["action"], "FINISH")
            self.assertEqual(document["waypoints"][-1]["yaw_deg"], 90.0)
            self.assertIn('STOP_ACTION',document['waypoints'][-1]['flags'])
            self.assertIn('IGNORE_YAW',document['waypoints'][-1]['flags'])
            export_route(result, output, {
                "task_code": result.task.normalized,
                "stages": [waypoint.stage for waypoint in result.waypoints],
            })
            text = output.read_text(encoding="utf-8")
            self.assertIn('"schema": "mission-route"', text)
            self.assertIn('"version": 3', text)
            self.assertIn('"task_code": "156+123+516+231"', text)
            self.assertIn("BATCH1_ROUGH", text)

    def test_serial_transport_sends_route_transaction_and_control(self):
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        from path_planner.route_transfer import (
            ROUTE_BEGIN,
            ROUTE_CHUNK,
            ROUTE_COMMIT,
            ROUTE_CANCEL,
            ROUTE_START,
            ROUTE_STATUS_REQUEST,
        )
        from path_planner.serial_protocol import decode_frames
        from path_planner.serial_transport import SerialTransport

        class FakeSerial:
            is_open = True

            def __init__(self):
                self.data = bytearray()

            def write(self, payload):
                self.data.extend(payload)
                return len(payload)

            def close(self):
                self.is_open = False

        result = plan_task_route(
            make_default_map(),
            (150.0, 150.0),
            "156+123+516+231",
            (2250.0, 150.0),
        )
        transport = SerialTransport("COM1")
        transport._serial = FakeSerial()
        transport.send_route(result, route_id=9)
        transport.send_route_start(9)
        transport.send_route_cancel(9)
        transport.request_route_status(9)
        frames = decode_frames(transport._serial.data)
        self.assertEqual(frames[0].message_type, ROUTE_BEGIN)
        self.assertIn(ROUTE_CHUNK, [frame.message_type for frame in frames])
        self.assertIn(ROUTE_COMMIT, [frame.message_type for frame in frames])
        self.assertEqual(
            [frame.message_type for frame in frames[-3:]],
            [ROUTE_START, ROUTE_CANCEL, ROUTE_STATUS_REQUEST],
        )

    def test_serial_transport_surfaces_trajectory_commit_ack_failure(self):
        from path_planner.serial_protocol import decode_frames, encode_frame
        from path_planner.serial_transport import SerialTransport
        from path_planner.trajectory_transfer import (
            TRAJ_ACK,
            TRAJ_COMMIT,
            TrajectorySample,
        )

        class AckSerial:
            is_open = True

            def __init__(self):
                self.data = bytearray()
                self.incoming = bytearray()

            @property
            def in_waiting(self):
                return len(self.incoming)

            def read(self, count):
                result = bytes(self.incoming[:count])
                del self.incoming[:count]
                return result

            def write(self, payload):
                self.data.extend(payload)
                frames = decode_frames(bytearray(payload))
                for frame in frames:
                    if frame.message_type == 0x39:
                        session_id = frame.payload[1:3]
                        status = 0
                    elif frame.message_type == 0x3A:
                        session_id = frame.payload[:2]
                        status = 0
                    elif frame.message_type == TRAJ_COMMIT:
                        session_id = frame.payload[:2]
                        status = 1
                    else:
                        continue
                    self.incoming.extend(encode_frame(
                        TRAJ_ACK, bytes((frame.message_type, status)) + session_id
                    ))
                return len(payload)

            def close(self):
                self.is_open = False

        transport = SerialTransport("COM1")
        transport._serial = AckSerial()
        samples = [
            TrajectorySample(0, 0, 0, 0, 100, 0, 0),
            TrajectorySample(20, 2, 0, 0, 0, 0, 0),
        ]

        with self.assertRaisesRegex(RuntimeError, "0x3B"):
            transport.send_trajectory(samples, session_id=7)

    def test_serial_transport_surfaces_trajectory_start_ack_failure(self):
        from path_planner.serial_protocol import decode_frames, encode_frame
        from path_planner.serial_transport import SerialTransport
        from path_planner.trajectory_transfer import TRAJ_ACK, TRAJ_START

        class AckSerial:
            is_open = True

            def __init__(self):
                self.incoming = bytearray()

            @property
            def in_waiting(self):
                return len(self.incoming)

            def read(self, count):
                result = bytes(self.incoming[:count])
                del self.incoming[:count]
                return result

            def write(self, payload):
                for frame in decode_frames(bytearray(payload)):
                    if frame.message_type == TRAJ_START:
                        self.incoming.extend(encode_frame(
                            TRAJ_ACK, bytes((TRAJ_START, 1)) + frame.payload
                        ))
                return len(payload)

            def close(self):
                self.is_open = False

        transport = SerialTransport("COM1")
        transport._serial = AckSerial()

        with self.assertRaisesRegex(RuntimeError, "0x3C"):
            transport.send_trajectory_start(7)

    def test_single_route_can_be_converted_to_transfer_document(self):
        from path_planner.export import build_execution_route_document
        from path_planner.planner import plan_route
        from path_planner.map_config import make_default_map
        from path_planner.route_transfer import encode_route_frames

        result = plan_route(make_default_map(), (150.0, 150.0), (450.0, 150.0))
        document = build_execution_route_document(result)
        self.assertEqual(document["schema"], "mission-route")
        self.assertEqual(document["version"], 2)
        self.assertGreaterEqual(len(document["waypoints"]), 2)
        self.assertEqual(document["waypoints"][-1]["action"], "FINISH")
        self.assertTrue(encode_route_frames(document, route_id=2))

    def test_serial_transport_can_rebase_fixed_zone_pose(self):
        from path_planner.serial_transport import SerialTransport

        class FakeSerial:
            is_open = True
            def __init__(self): self.data = bytearray()
            def write(self, payload): self.data.extend(payload); return len(payload)
            def close(self): self.is_open = False

        transport = SerialTransport("COM1")
        transport._serial = FakeSerial()
        transport.send_pose_base(170.0, 165.0, 0.0)
        self.assertEqual(bytes(transport._serial.data), b"BASE,170,165,0\r\n")

    def test_serial_transport_sends_area_debug_commands(self):
        from path_planner.serial_transport import SerialTransport

        class FakeSerial:
            is_open = True
            def __init__(self): self.data = bytearray()
            def write(self, payload): self.data.extend(payload); return len(payload)
            def close(self): self.is_open = False

        transport = SerialTransport("COM1")
        transport._serial = FakeSerial()
        transport.send_area_go("ROUGH", 2)
        transport.send_area_ready("ROUGH", 2)
        transport.send_area_do("ROUGH", 2, 1)
        transport.request_pose()
        self.assertEqual(
            bytes(transport._serial.data),
            b"AREA,ROUGH,2,GO,285,1200,-90\r\n"
            b"AREA,ROUGH,2,READY\r\n"
            b"AREA,ROUGH,2,DO,1\r\n"
            b"POSE?\r\n",
        )

    def test_serial_transport_sends_fixed_debug_qr_task(self):
        from path_planner.serial_transport import SerialTransport

        class FakeSerial:
            is_open = True
            def __init__(self): self.data = bytearray()
            def write(self, payload): self.data.extend(payload); return len(payload)
            def close(self): self.is_open = False

        transport = SerialTransport("COM1")
        transport._serial = FakeSerial()
        transport.send_debug_qr_task("356+123+563+213")
        self.assertEqual(bytes(transport._serial.data), b"356+123+563+213\r\n")


if __name__ == "__main__":
    unittest.main()
