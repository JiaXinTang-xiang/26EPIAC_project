"""生成与下发的一次点击流程，以及下位机确认驱动的日志结果。"""
from types import SimpleNamespace
import tkinter as tk
import unittest
from unittest.mock import Mock, patch

from path_planner.gui import PathPlannerApp
from path_planner.map_config import make_default_map
from path_planner.route_transfer import (
    ROUTE_ACK, ROUTE_BEGIN, ROUTE_CHUNK, ROUTE_COMMIT, ROUTE_NACK, ROUTE_START,
    ROUTE_STATUS,
)
from path_planner.serial_protocol import Frame, encode_frame
from path_planner.serial_transport import SerialTransport


class MemoryPort:
    def __init__(self):
        self.is_open = True
        self.incoming = bytearray()
        self.outgoing = bytearray()

    @property
    def in_waiting(self):
        return len(self.incoming)

    def write(self, data):
        self.outgoing.extend(data)
        return len(data)

    def read(self, count):
        data = bytes(self.incoming[:count])
        del self.incoming[:count]
        return data

    def close(self):
        self.is_open = False


class GenerateSendRouteTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.addCleanup(self.root.destroy)
        self.app = PathPlannerApp(self.root, make_default_map())
        self.app._apply_start_point(2)
        self.port = MemoryPort()
        self.app.transport = SerialTransport("TEST")
        self.app.transport._serial = self.port
        self.app.transport.ROUTE_INTER_FRAME_DELAY_S = 0
        self.app.transport.set_frame_callback(self.app._handle_serial_frame)
        self.app.transport.set_log_callback(self.app._handle_serial_log)

    def log(self):
        return self.app.log_text.get("1.0", "end-1c")

    def feed_ack(self, command, status=0, route_id=1, message_type=ROUTE_ACK):
        payload = bytes((command, status)) + route_id.to_bytes(2, "little")
        self.port.incoming.extend(encode_frame(message_type, payload))
        self.app.transport.poll()

    def generate_and_send(self):
        # 直接调用正式按钮入口，发送和 ACK 仍经过真实串口协议解析器。
        self.app._plan_and_send_route()

    def test_one_button_generates_sends_and_logs_ok_only_after_commit_ack(self):
        from path_planner.route_transfer import decode_route_frames
        from path_planner.serial_protocol import decode_frames

        self.generate_and_send()
        frames = decode_frames(bytearray(self.port.outgoing))
        self.assertEqual(frames[0].message_type, ROUTE_BEGIN)
        self.assertEqual(frames[-1].message_type, ROUTE_COMMIT)
        self.assertNotIn(ROUTE_START, [frame.message_type for frame in frames])
        decoded = decode_route_frames(frames)
        self.assertEqual(decoded.route_id, 1)
        # 上一轮加入的原料横移点也必须进入自动下发的数据。
        for index, point in enumerate(decoded.waypoints):
            if point["action"] == "PICK_RAW":
                self.assertEqual(decoded.waypoints[index + 1]["x_mm"], point["x_mm"] - 100)
        self.assertNotIn("OK：路线", self.log())
        self.feed_ack(ROUTE_BEGIN)
        self.feed_ack(ROUTE_CHUNK)
        self.assertNotIn("OK：路线", self.log())
        self.feed_ack(ROUTE_COMMIT)
        self.assertIn("OK：路线1下发成功", self.log())
        self.assertIsNone(self.app.pending_route_id)
        self.feed_ack(ROUTE_COMMIT)
        self.assertEqual(self.log().count("OK：路线1下发成功"), 1)

    def test_failed_ack_cannot_be_followed_by_false_success(self):
        for command in (ROUTE_BEGIN, ROUTE_CHUNK, ROUTE_COMMIT):
            with self.subTest(command=command):
                self.app._clear_serial_log()
                self.generate_and_send()
                self.feed_ack(command, status=4)
                self.feed_ack(ROUTE_COMMIT)
                self.assertIn("ERR：路线1下发失败", self.log())
                self.assertNotIn("OK：路线", self.log())
                self.assertIsNone(self.app.pending_route_id)

    def test_wrong_route_unrelated_ack_and_status_do_not_confirm_upload(self):
        self.generate_and_send()
        self.feed_ack(ROUTE_COMMIT, route_id=2)
        self.feed_ack(ROUTE_START)
        self.app._handle_serial_frame(Frame(ROUTE_ACK, b"\x32\x00"))
        self.app._handle_serial_frame(Frame(ROUTE_STATUS, b"\x00\x00\x32\x00\x01\x02"))
        self.assertNotIn("OK：路线", self.log())
        self.assertEqual(self.app.pending_route_id, 1)
        self.feed_ack(ROUTE_COMMIT)
        self.assertIn("OK：路线1下发成功", self.log())

    def test_nack_with_zero_status_is_failure(self):
        self.generate_and_send()
        self.feed_ack(ROUTE_COMMIT, message_type=ROUTE_NACK)
        self.assertIn("ERR：路线1下发失败", self.log())
        self.assertNotIn("OK：路线", self.log())

    def test_buffered_old_commit_and_base_reply_cannot_confirm_new_upload(self):
        payload = bytes((ROUTE_COMMIT, 0, 1, 0))
        self.port.incoming.extend(encode_frame(ROUTE_ACK, payload))
        self.generate_and_send()
        self.port.incoming.extend(b"OK\r\n")  # BASE 文本确认不代表路线已经提交。
        self.app.transport.poll()
        self.assertEqual(self.app.pending_route_id, 1)
        self.assertNotIn("OK：路线", self.log())
        self.feed_ack(ROUTE_COMMIT)
        self.assertIn("OK：路线1下发成功", self.log())

    def test_receive_error_ends_pending_upload_and_logs_failure(self):
        self.generate_and_send()
        with patch.object(self.app.transport, "poll", side_effect=OSError("read failed")):
            self.app._poll_serial()
        self.assertIsNone(self.app.pending_route_id)
        self.assertIn("ERR：路线1下发失败", self.log())
        self.assertIn("read failed", self.log())
        self.assertNotIn("OK：路线", self.log())

    def test_start_point_change_before_send_rejects_stale_generated_route(self):
        self.app._plan_task()
        self.port.incoming.extend(encode_frame(ROUTE_STATUS, b"\x00\x00\x00\x00\x00\x01"))
        self.app._send_route_to_car()
        self.assertEqual(self.app.start_point_id, 1)
        self.assertEqual(self.port.outgoing, b"")
        self.assertIn("ERR：路线", self.log())
        self.assertIsNone(self.app.pending_route_id)

    def test_missing_start_selection_does_not_send_previous_generated_route(self):
        self.app._plan_task()
        self.app.start_point_id = None
        self.app.start_mm = self.app.goal_mm = None
        with patch("path_planner.gui.plan_task_route") as planner:
            self.generate_and_send()
        planner.assert_not_called()
        self.assertEqual(self.port.outgoing, b"")
        self.assertIn("选择起点", self.app.status_var.get())
        self.assertIsNone(self.app.pending_route_id)

    def test_timeout_and_disconnect_never_log_success(self):
        self.generate_and_send()
        self.app._route_upload_deadline = 1.0
        with patch("path_planner.gui.time.monotonic", return_value=2.0):
            self.app._poll_serial()
        self.assertIn("超时", self.log())
        self.assertNotIn("OK：路线", self.log())
        self.assertIsNone(self.app.pending_route_id)
        self.feed_ack(ROUTE_COMMIT)
        self.assertNotIn("OK：路线", self.log())
        self.generate_and_send()
        self.app._disconnect_serial()
        self.assertIn("连接已断开", self.log())
        self.assertIsNone(self.app.pending_route_id)

    def test_planning_failure_and_disconnected_port_do_not_send(self):
        with patch("path_planner.gui.plan_task_route", return_value=SimpleNamespace(
            success=False, reason="没有可行路线", task=SimpleNamespace(normalized="camera-qr"),
            waypoints=[], execution_waypoints=[], length_mm=0,
        )):
            self.app._draw_map = Mock()
            self.generate_and_send()
        self.assertEqual(self.port.outgoing, b"")
        self.assertIn("没有可行路线", self.app.status_var.get())
        self.port.is_open = False
        self.generate_and_send()
        self.assertEqual(self.port.outgoing, b"")
        self.assertIn("连接串口", self.app.status_var.get())
        self.assertNotIn("OK：路线", self.log())

    def test_sending_exception_and_repeated_click_do_not_report_success(self):
        with patch.object(self.app.transport, "send_route", side_effect=OSError("write failed")):
            self.generate_and_send()
        self.assertIn("ERR：路线", self.log())
        self.assertIsNone(self.app.pending_route_id)
        self.generate_and_send()
        sent = bytes(self.port.outgoing)
        self.generate_and_send()
        self.assertEqual(bytes(self.port.outgoing), sent)
        self.assertNotIn("OK：路线", self.log())

    def test_imported_document_uses_same_button_without_regenerating(self):
        self.generate_and_send()
        self.feed_ack(ROUTE_COMMIT)
        from path_planner.export import build_route_document
        self.app.loaded_route_document = build_route_document(self.app.last_task_result)
        self.app.route_id_var.set("7")
        self.port.outgoing.clear()
        with patch("path_planner.gui.plan_task_route") as planner:
            self.generate_and_send()
        planner.assert_not_called()
        self.assertEqual(self.app.pending_route_id, 7)
        self.feed_ack(ROUTE_COMMIT, route_id=7)
        self.assertIn("OK：路线7下发成功", self.log())

    def test_gui_has_one_combined_button_and_no_separate_send_button(self):
        widgets = []
        def visit(widget):
            widgets.append(widget)
            for child in widget.winfo_children():
                visit(child)
        visit(self.root)
        labels = [str(widget.cget("text")) for widget in widgets
                  if widget.winfo_class() == "TButton"]
        self.assertEqual(labels.count("生成并下发路线"), 1)
        self.assertNotIn("下发路线", labels)
        self.assertNotIn("生成任务路线", labels)
