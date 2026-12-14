"""Exercise real mixed-stream decoding and Tk widgets; mock only the COM port/dialogs."""
import tempfile
import tkinter as tk
import unittest
from pathlib import Path
from unittest.mock import patch

from path_planner.gui import PathPlannerApp
from path_planner.map_config import make_default_map
from path_planner.serial_protocol import Frame, encode_frame
from path_planner.route_transfer import ROUTE_STATUS
from path_planner.serial_transport import SerialTransport


class MemoryPort:
    def __init__(self):
        self.is_open = True
        self.incoming = bytearray()
        self.outgoing = bytearray()

    @property
    def in_waiting(self):
        return len(self.incoming)

    def read(self, count):
        data = bytes(self.incoming[:count])
        del self.incoming[:count]
        return data

    def write(self, data):
        self.outgoing.extend(data)
        return len(data)

    def close(self):
        self.is_open = False


class SerialLogTests(unittest.TestCase):
    def setUp(self):
        self.transport = SerialTransport("TEST")
        self.port = MemoryPort()
        self.transport._serial = self.port
        self.logs, self.frames = [], []
        # Until the feature exists, leave the old receiver operational so RED
        # demonstrates the lost text/header behavior rather than an import error.
        if hasattr(self.transport, "set_log_callback"):
            self.transport.set_log_callback(self.logs.append)
        self.transport.set_frame_callback(self.frames.append)

    def feed(self, data):
        self.port.incoming.extend(data)
        return self.transport.poll()

    def test_logs_and_binary_status_share_one_connection(self):
        frame = encode_frame(0x43, b"\x03\x07\x1e\x00\x01\x00")
        result = self.feed(b"[EMM RX] UART8 recover=ok\r\n" + frame + b"[LIFT] arrived\r\n")
        self.assertEqual(self.logs, ["[EMM RX] UART8 recover=ok", "[LIFT] arrived"])
        self.assertEqual(result, [Frame(0x43, b"\x03\x07\x1e\x00\x01\x00")])
        self.assertEqual(self.frames, result)
        self.assertEqual(self.port.outgoing, b"")

    def test_every_possible_read_split_preserves_logs_and_frame(self):
        packet = ("[LIFT] 到位\r\n".encode() + encode_frame(0x42, b"ack")
                  + b"[EMM RX] UART9 error=0x08\r\n")
        for split in range(len(packet) + 1):
            with self.subTest(split=split):
                self.setUp()
                self.feed(packet[:split])
                self.feed(packet[split:])
                self.assertEqual(self.logs, ["[LIFT] 到位", "[EMM RX] UART9 error=0x08"])
                self.assertEqual(self.frames, [Frame(0x42, b"ack")])

    def test_binary_payload_is_never_rendered_as_text(self):
        self.feed(encode_frame(0x43, b"[EMM RX] FAKE\r\n\xAA\x55\x00\n"))
        self.feed(b"[LIFT] real\n")
        self.assertEqual(self.logs, ["[LIFT] real"])
        self.assertEqual(len(self.frames), 1)

    def test_split_header_without_logs_still_decodes_status(self):
        packet = encode_frame(0x43, b"status")
        self.feed(packet[:1])
        self.feed(packet[1:])
        self.assertEqual(self.frames, [Frame(0x43, b"status")])

    def test_corrupt_length_cannot_hold_up_following_status(self):
        self.feed(b"\xAA\x55\x43\xFF\xFF" + encode_frame(0x43, b"good"))
        self.assertEqual(self.frames, [Frame(0x43, b"good")])

    def test_crc_rejected_binary_does_not_pollute_next_log_line(self):
        for payload in (b"\x00\x01\x02", b"\n[EMM RX] FAKE\r\n"):
            with self.subTest(payload=payload):
                self.setUp()
                broken = bytearray(encode_frame(ROUTE_STATUS, payload))
                broken[-1] ^= 1
                self.feed(broken + b"[EMM RX] real error\r\n" + encode_frame(ROUTE_STATUS, b"valid"))
                self.assertEqual(self.logs, ["[EMM RX] real error"])
                self.assertEqual(self.frames, [Frame(ROUTE_STATUS, b"valid")])

    def test_bad_length_header_does_not_pollute_next_log_line(self):
        self.feed(b"\xAA\x55\x38\xFF\xFF[EMM RX] real error\n")
        self.assertEqual(self.logs, ["[EMM RX] real error"])

    def test_close_discards_unfinished_text_and_partial_frame(self):
        self.feed(b"[LIFT] old")
        self.feed(encode_frame(0x43, b"old")[:4])
        self.transport.close()
        self.transport._serial = MemoryPort()
        self.port = self.transport._serial
        self.feed(b"[EMM RX] new\r\n" + encode_frame(0x43, b"new"))
        self.assertEqual(self.logs, ["[EMM RX] new"])
        self.assertEqual(self.frames, [Frame(0x43, b"new")])

    def test_unterminated_noise_is_bounded_and_next_line_recovers(self):
        self.feed(b"x" * 20000)
        self.feed(b"\n[LIFT] recovered\n")
        self.assertEqual(self.logs, ["[LIFT] recovered"])
        self.assertLess(len(self.transport._rx_buffer), 200)


class SerialLogGuiTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.addCleanup(self.root.destroy)
        self.app = PathPlannerApp(self.root, make_default_map())

    def test_connection_routes_text_to_log_widget_without_overwriting_status(self):
        transport = SerialTransport("TEST")
        port = MemoryPort()
        transport._serial = port
        with patch("path_planner.gui.SerialTransport", return_value=transport), patch.object(transport, "open"):
            self.app._connect_serial()
        port.incoming.extend(b"[EMM RX] UART8 error=0x08\r\n" + encode_frame(ROUTE_STATUS, b"\x00\x00\x00\x00\x00\x00"))
        transport.poll()
        self.assertIn("[EMM RX] UART8 error=0x08", self.app.log_text.get("1.0", "end-1c"))
        self.assertIn("控制板状态", self.app.status_var.get())
        self.assertNotIn("[EMM RX]", self.app.status_var.get())

    def test_log_retention_clear_and_save(self):
        self.app.MAX_LOG_LINES = 3
        for i in range(5):
            self.app._handle_serial_log(f"[LIFT] row{i}")
        content = self.app.log_text.get("1.0", "end-1c")
        self.assertNotIn("row0", content)
        self.assertNotIn("row1", content)
        self.assertIn("row2", content)
        self.assertIn("row4", content)
        self.assertRegex(content, r"\[\d\d:\d\d:\d\d\]")
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "日志.txt"
            with patch("path_planner.gui.filedialog.asksaveasfilename", return_value=str(target)):
                self.app._save_serial_log()
                saved = target.read_text(encoding="utf-8")
                self.assertEqual(len(saved.splitlines()), 5)
                self.assertEqual(saved.splitlines()[-3:], content.splitlines())
                for index, line in enumerate(saved.splitlines()):
                    self.assertTrue(line.endswith(f"[LIFT] row{index}"))

                self.app._clear_serial_log()
                self.assertEqual(self.app.log_text.get("1.0", "end-1c"), "")
                self.app._save_serial_log()
                self.assertEqual(target.read_text(encoding="utf-8"), saved)

                self.app._handle_serial_log("[LIFT] 清屏后继续接收")
                self.app._save_serial_log()
                updated = target.read_text(encoding="utf-8")
                self.assertTrue(updated.startswith(saved + "\n"))
                self.assertTrue(updated.endswith("[LIFT] 清屏后继续接收"))
                self.assertEqual(len(updated.splitlines()), 6)

    def test_save_preserves_more_than_1000_lines_with_default_display_limit(self):
        messages = [f"[NAV TIME] 测试行{index:04d}" for index in range(1105)]
        for message in messages:
            self.app._handle_serial_log(message)
        visible = self.app.log_text.get("1.0", "end-1c").splitlines()
        self.assertEqual(len(visible), 1000)
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "完整日志.txt"
            with patch("path_planner.gui.filedialog.asksaveasfilename", return_value=str(target)):
                self.app._save_serial_log()
            saved = target.read_text(encoding="utf-8").splitlines()
        self.assertEqual([line.split("] ", 1)[1] for line in saved], messages)
        self.assertEqual(saved[-1000:], visible)

    def test_reconnect_preserves_received_history_and_discards_partial_line(self):
        for index in range(2):
            transport = SerialTransport("TEST")
            port = MemoryPort()
            transport._serial = port
            with patch("path_planner.gui.SerialTransport", return_value=transport), \
                 patch.object(transport, "open"):
                self.app._connect_serial()
            port.incoming.extend(f"[LIFT] connection{index}\r\n[LIFT] unfinished".encode())
            transport.poll()
            self.app._disconnect_serial()
        self.app._clear_serial_log()
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "重连日志.txt"
            with patch("path_planner.gui.filedialog.asksaveasfilename", return_value=str(target)):
                self.app._save_serial_log()
            saved = target.read_text(encoding="utf-8").splitlines()
        self.assertEqual([line.split("] ", 1)[1] for line in saved],
                         ["[LIFT] connection0", "[LIFT] connection1"])

    def test_saving_failure_keeps_log_and_reports_error(self):
        self.app._handle_serial_log("[LIFT] keep me")
        with patch("path_planner.gui.filedialog.asksaveasfilename", return_value="test.txt"), \
             patch("pathlib.Path.write_text", side_effect=OSError("denied")), \
             patch("path_planner.gui.messagebox.showerror") as showerror:
            self.app._save_serial_log()
        showerror.assert_called_once()
        self.assertIn("keep me", self.app.log_text.get("1.0", "end-1c"))


if __name__ == "__main__":
    unittest.main()
