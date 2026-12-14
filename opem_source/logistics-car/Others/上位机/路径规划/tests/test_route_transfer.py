import unittest


class RouteTransferTests(unittest.TestCase):
    def test_pivot_route_uses_v3_and_legacy_route_still_uses_v1(self):
        from unittest.mock import patch
        from path_planner.export import build_route_document
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        from path_planner.route_transfer import encode_route_frames,decode_route_frames,RouteTransferError
        from path_planner.serial_protocol import Frame
        for enabled,version in ((True,4),(False,1)):
            with patch("path_planner.mission.MISSION_QR_RAW_PIVOT_ENABLE",enabled), \
                 patch("path_planner.mission.MISSION_TRANSIT_CORNER_ENABLE",False), \
                 patch("path_planner.mission.MISSION_ENTRY_ROTATE_ENABLE",False):
                document=build_route_document(plan_task_route(make_default_map(),(165.,170.),None,(165.,170.)))
            frames=encode_route_frames(document)
            self.assertEqual(frames[0].payload[0],version)
            decoded=decode_route_frames(frames)
            self.assertEqual(sum("PIVOT_BR_CW" in p["flags"] for p in decoded.waypoints),int(enabled))
            if enabled:
                original=frames[0]
                frames[0]=Frame(original.message_type,bytes((2,))+original.payload[1:])
                with self.assertRaises(RouteTransferError):
                    decode_route_frames(frames)
                frames[0]=Frame(frames[0].message_type,bytes((1,))+frames[0].payload[1:])
                with self.assertRaises(RouteTransferError):
                    decode_route_frames(frames)

    def test_reverse_and_turn_flags_round_trip(self):
        from path_planner.route_transfer import decode_waypoint, encode_waypoint

        waypoint = {
            "stage_id": 1, "x_mm": 100, "y_mm": 200, "yaw_deg": 90,
            "timeout_ms": 3000, "acceptance_mm": 40,
            "flags": ["TURN_IN_PLACE"], "action": "NONE", "action_arg": 0,
            "motion": "REVERSE",
        }
        decoded = decode_waypoint(encode_waypoint(waypoint), 0)
        self.assertIn("REVERSE", decoded["flags"])
        self.assertIn("TURN_IN_PLACE", decoded["flags"])
    def test_route_document_is_split_into_begin_chunks_and_commit(self):
        from path_planner.export import build_route_document
        from path_planner.map_config import make_default_map
        from path_planner.mission import plan_task_route
        from path_planner.route_transfer import (
            ROUTE_BEGIN,
            ROUTE_CHUNK,
            ROUTE_COMMIT,
            WAYPOINT_WIRE_SIZE,
            decode_route_frames,
            encode_route_frames,
        )

        result = plan_task_route(
            make_default_map(),
            (150.0, 150.0),
            "156+123+516+231",
            (2250.0, 150.0),
        )
        document = build_route_document(result)
        frames = encode_route_frames(document, route_id=7, waypoints_per_chunk=6)

        self.assertEqual(frames[0].message_type, ROUTE_BEGIN)
        self.assertEqual(frames[-1].message_type, ROUTE_COMMIT)
        chunks = [frame for frame in frames if frame.message_type == ROUTE_CHUNK]
        from path_planner.route_transfer import ENTRY_WIRE_SIZE, CORNER_WIRE_SIZE
        wire_size = {1: WAYPOINT_WIRE_SIZE, 4: CORNER_WIRE_SIZE, 5: ENTRY_WIRE_SIZE}[frames[0].payload[0]]
        per_chunk = min(6, (128 - 11) // wire_size)
        expected_chunks = (len(document["waypoints"]) + per_chunk - 1) // per_chunk
        self.assertEqual(len(chunks), expected_chunks)
        self.assertTrue(all(
            len(frame.payload) <= 4 + per_chunk * wire_size
            for frame in chunks
        ))
        decoded = decode_route_frames(frames)
        self.assertEqual(decoded.route_id, 7)
        self.assertEqual(len(decoded.waypoints), len(document["waypoints"]))
        self.assertEqual(decoded.waypoints[-1]["action"], "FINISH")
        self.assertEqual(decoded.waypoints[-1]["yaw_deg"], round(document["waypoints"][-1]["yaw_deg"], 2))
        second_storage = [p for p in decoded.waypoints if p["stage_id"] == 7]
        storage_actions = [p for p in second_storage if p["action"] == "PLACE_STORAGE"]
        self.assertEqual(len(storage_actions), 1)
        from path_planner.planner_config import MISSION_STORAGE_RING2_REBASE_POINT_MM
        self.assertEqual((storage_actions[0]["x_mm"], storage_actions[0]["y_mm"]),
                         MISSION_STORAGE_RING2_REBASE_POINT_MM)

    def test_route_transfer_rejects_missing_chunk_and_wrong_crc(self):
        from path_planner.route_transfer import (
            RouteTransferError,
            decode_route_frames,
            encode_route_frames,
        )

        document = {
            "schema": "mission-route",
            "version": 2,
            "task_code": "test",
            "waypoints": [
                {
                    "index": 0,
                    "stage_id": 1,
                    "stage": "测试",
                    "x_mm": 100,
                    "y_mm": 200,
                    "yaw_deg": 0,
                    "timeout_ms": 3000,
                    "acceptance_mm": 5,
                    "flags": ["STOP_ACTION"],
                    "action": "FINISH",
                    "action_arg": 0,
                }
            ],
        }
        frames = encode_route_frames(document, route_id=1, waypoints_per_chunk=1)
        with self.assertRaises(RouteTransferError):
            decode_route_frames(frames[:-2])

        broken = list(frames)
        payload = bytearray(broken[-1].payload)
        payload[-1] ^= 0x01
        broken[-1] = broken[-1].__class__(broken[-1].message_type, bytes(payload))
        with self.assertRaises(RouteTransferError):
            decode_route_frames(broken)

    def test_control_frames_carry_route_id(self):
        from path_planner.route_transfer import (
            ROUTE_CANCEL,
            ROUTE_START,
            ROUTE_STATUS_REQUEST,
            build_route_control_frame,
        )

        for message_type in (ROUTE_START, ROUTE_CANCEL, ROUTE_STATUS_REQUEST):
            frame = build_route_control_frame(message_type, 0x1234)
            self.assertEqual(frame.message_type, message_type)
            self.assertEqual(frame.payload, b"\x34\x12")


if __name__ == "__main__":
    unittest.main()
