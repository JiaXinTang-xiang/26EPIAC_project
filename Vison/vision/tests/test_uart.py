"""协议与后台串口测试；Linux PTY 模拟主控，不打开真实硬件串口。"""

import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import sys
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from Vison.vision.serial_link import SerialLink, VisionSession
from Vison.vision.serial_debug import HexTrace
from Vison.vision.uart_protocol import (
    ARM_STATUS, TRACK_SAMPLE, SOF_HOST, SOF_MCU, CMD_MODE, CMD_QUERY, CMD_ACK, CMD_ECHO,
    CMD_ARM_STATUS, CMD_DEBUG, CMD_MATERIAL, CMD_RING, CMD_QR, CMD_TRACK, DEBUG_PICK, DEBUG_START,
    CMD_RING_MEASURE, CMD_RING_MEASURE_ACK, RING_MEASUREMENT, RING_MEASUREMENT_ACK, RING_PARKING,
    DEBUG_STOP, DEBUG_TRY_Z, FrameParser, AMBIGUOUS, OK, NOT_FOUND, STALE, WAITING, INVALID, OVERFLOW,
    crc16, encode_result, pack_frame, track_sample,
)


def request(task=2, request_id=1, target=0):
    return struct.pack("<BBH", task, target, request_id)


def found(mode="material", timestamp=10):
    return {
        "mode": mode, "status": "detected_coarse", "valid": True,
        "read_time_monotonic_s": timestamp,
        "detections": [{"competition_id": 1, "center": (320.2, 240.7)},
                       {"competition_id": None, "center": (100, 200)}],
    }


def unpack(frame):
    return FrameParser(SOF_HOST).feed(frame)[0]


def transmit(session, now):
    output = []

    def writer(data):
        output.append(data)
        return len(data)

    session.transmit(writer, now)
    return unpack(output[0]) if output else None


class ProtocolTests(unittest.TestCase):
    def test_protocol_import_without_vision_or_site_packages(self):
        # -S不加载任何第三方包；纯协议和会话必须仍可工作。
        source = (
            "import sys; sys.path.insert(0, sys.argv[1]); "
            "import uart_protocol, serial_link, serial_debug; "
            "assert uart_protocol.crc16(b'123456789') == 0x4B37; "
            "assert not {'cv2', 'numpy', 'torch', 'ultralytics', 'serial'} & set(sys.modules)"
        )
        subprocess.run([sys.executable, "-S", "-c", source,
                        str(Path(__file__).resolve().parents[1])], check=True)

    def test_debug_bad_frame_bytes_and_recovery(self):
        errors = []
        parser = FrameParser(on_error=lambda reason, data: errors.append((reason, data)))
        good = pack_frame(CMD_MODE, request(), SOF_MCU)
        damaged = bytearray(good)
        damaged[-3] ^= 1
        self.assertEqual(parser.feed(damaged + good, 1), [(CMD_MODE, request())])
        self.assertEqual(errors, [("CRC校验失败", bytes(damaged))])

    def test_hex_trace_chunks_and_error_throttle(self):
        lines = []
        trace = HexTrace(lines.append)
        trace("发送", b"\xa5\x00\x5a")
        self.assertIn("A5 00 5A", lines[0])
        trace("CRC校验失败", b"\x01")
        trace("CRC校验失败", b"\x02")
        self.assertEqual(len(lines), 2)
        trace("接收", b"\x00" * 65)
        self.assertEqual(len(lines), 4)

    def test_documented_hex_frames(self):
        cases = [
            ("A6 04 01 09 00 01 00 3E 53 5A", CMD_MODE, request(9, 1)),
            ("A6 04 01 02 00 02 00 3C 87 5A", CMD_MODE, request(2, 2)),
            ("A6 04 01 03 00 03 00 3C EB 5A", CMD_MODE, request(3, 3)),
            ("A6 04 01 00 00 04 00 3E 9F 5A", CMD_MODE, request(0, 4)),
            ("A6 02 03 02 00 F0 FC 5A", CMD_QUERY, struct.pack("<H", 2)),
            ("A6 03 7F 11 22 33 71 64 5A", CMD_ECHO, b"\x11\x22\x33"),
        ]
        for text, command, payload in cases:
            self.assertEqual(FrameParser().feed(bytes.fromhex(text)), [(command, payload)])

    def test_standard_modbus_vector_and_old_frame(self):
        self.assertEqual(crc16(b"123456789"), 0x4B37)
        # UART_YC 旧物料盘打包向量，由原 C++ packFrame 独立复核。
        self.assertEqual(pack_frame(0x11, struct.pack("<hh", 320, 240)).hex(),
                         "a504114001f000fd9c5a")

    def test_split_coalesced_noise_and_payload_markers(self):
        first = pack_frame(CMD_MODE, request(), SOF_MCU)
        second = pack_frame(CMD_ECHO, bytes([0xA6, 0x5A, 0xA5, 0]), SOF_MCU)
        parser = FrameParser()
        self.assertEqual(parser.feed(b"noise" + first[:4], 1), [])
        self.assertEqual(parser.feed(first[4:] + second, 1.01),
                         [(CMD_MODE, request()), (CMD_ECHO, bytes([0xA6, 0x5A, 0xA5, 0]))])

    def test_crc_tail_and_bad_length_resync(self):
        good = pack_frame(CMD_MODE, request(), SOF_MCU)
        for position in (1, 3, -3, -1):
            damaged = bytearray(good)
            damaged[position] ^= 0x40
            with self.subTest(position=position):
                frames = FrameParser().feed(damaged + good, 1)
                self.assertEqual(frames, [(CMD_MODE, request())])

    def test_timeout_drops_half_frame_and_recovers_buffered_good_frame(self):
        good = pack_frame(CMD_MODE, request(), SOF_MCU)
        parser = FrameParser()
        self.assertEqual(parser.feed(b"\xa6\xff\x7f" + good, 1), [])
        self.assertEqual(parser.feed(b"", 1.21), [(CMD_MODE, request())])
        parser.feed(good[:3], 2)
        parser.reset()
        self.assertEqual(parser.feed(good[3:], 2.01), [])

    def test_wrong_direction_and_oversize(self):
        self.assertEqual(FrameParser().feed(pack_frame(CMD_MODE, request())), [])
        with self.assertRaises(ValueError):
            pack_frame(CMD_ECHO, bytes(256))

    def test_material_batch_and_purple_test_id(self):
        command, payload = unpack(encode_result("material", 7, found(), 10.1, .5))
        self.assertEqual(command, CMD_MATERIAL)
        self.assertEqual(struct.unpack("<HBB", payload[:4]), (7, OK, 2))
        self.assertEqual(struct.unpack("<Bhh", payload[4:9]), (1, 320, 241))
        self.assertEqual(struct.unpack("<Bhh", payload[9:14]), (0, 100, 200))

    def test_stale_invalid_overflow_and_empty_have_no_coordinates(self):
        data = found()
        for changed, now, expected in [({}, 11, STALE),
                                       ({"detections": []}, 10.1, NOT_FOUND),
                                       ({"detections": data["detections"] * 26}, 10.1, OVERFLOW),
                                       ({"detections": [{"competition_id": 1, "center": (float("nan"), 0)}]}, 10.1, INVALID)]:
            with self.subTest(expected=expected):
                _, payload = unpack(encode_result("material", 1, {**data, **changed}, now, .5))
                self.assertEqual(payload, struct.pack("<HBB", 1, expected, 0))

    def test_qr_is_twelve_numeric_bytes_not_ascii(self):
        data = {"mode": "qr", "status": "confirmed", "valid": True,
                "confirmed": True, "text": "156+123+516+231", "read_time_monotonic_s": 10}
        command, payload = unpack(encode_result("qr", 256, data, 10.1, .5))
        self.assertEqual(command, CMD_QR)
        self.assertEqual(payload, b"\x00\x01\x00" + bytes([1, 5, 6, 1, 2, 3, 5, 1, 6, 2, 3, 1]))
        _, payload = unpack(encode_result("qr", 256, data, 11, .5))
        self.assertEqual(payload[2:], bytes([STALE]) + bytes(12))

    def test_track_only_accepts_one_fresh_red_in_corrected_frame(self):
        data = found("track")
        data.update(frame_id=42, coordinate_space="undistorted_image_px")
        self.assertEqual(track_sample(data, (330, 230), 10, .2), (OK, 42, 0, -10, 11))
        self.assertEqual(track_sample(data, (330, 230), 10.3, .2)[0], STALE)
        self.assertEqual(track_sample(data, None, 10, .2)[0], INVALID)
        data["detections"].append(data["detections"][0])
        self.assertEqual(track_sample(data, (330, 230), 10, .2), (AMBIGUOUS, 0, 0, 0, 0))
        data["coordinate_space"] = "raw_image_px"
        self.assertEqual(track_sample(data, (330, 230), 10, .2)[0], INVALID)


class SessionTests(unittest.TestCase):
    def test_bench_z_depth_and_stop_priority(self):
        session = VisionSession()
        session.bench_command(DEBUG_TRY_Z, 7)
        session.bench_command(DEBUG_PICK, 7, down_cmm=7045)
        self.assertEqual(transmit(session, 10), (CMD_DEBUG, b"\x07\x00\x05\x00\xff\xff"))
        self.assertEqual(transmit(session, 10), (CMD_DEBUG, struct.pack("<HBBH", 7, 6, 0, 7045)))
        session.bench_command(DEBUG_PICK, 7, down_cmm=7100)
        session.bench_command(DEBUG_STOP, 7)
        self.assertEqual(transmit(session, 10), (CMD_DEBUG, b"\x07\x00\x03\x00"))
        self.assertIsNone(transmit(session, 10))

    def test_track_mode_retry_preserves_frame_and_stop_invalidates_reference(self):
        session = VisionSession()
        session.set_reference((330, 230))
        session.handle(CMD_MODE, request(11, 9), 10)
        generation = session.take_request().generation
        data = found("track")
        data.update(frame_id=7, coordinate_space="undistorted_image_px")
        session.publish(generation, data)
        session.handle(CMD_MODE, request(11, 9), 10)
        self.assertIsNone(session.take_request())
        self.assertEqual(transmit(session, 10)[0], CMD_ACK)
        self.assertEqual(transmit(session, 10)[0], CMD_ACK)
        command, payload = transmit(session, 10)
        self.assertEqual(command, CMD_TRACK)
        self.assertEqual(TRACK_SAMPLE.unpack(payload), (9, OK, 7, 0, -10, 11))
        session.bench_command(DEBUG_START, 3, 1)
        session.bench_command(DEBUG_STOP, 3)
        self.assertEqual(transmit(session, 10.01), (CMD_DEBUG, struct.pack("<HBB", 3, DEBUG_STOP, 0)))
        self.assertEqual(TRACK_SAMPLE.unpack(transmit(session, 10.11)[1]), (9, INVALID, 0, 0, 0, 0))

    def test_formal_status_heartbeat_is_separate_from_mode_and_disconnect(self):
        session = VisionSession(poll_arm=True, formal=True)
        self.assertEqual(transmit(session, 10), (CMD_DEBUG, b"\x00\x00\x00\x01"))
        self.assertIsNone(transmit(session, 10.01))
        data = ARM_STATUS.pack(4, 3, 0, 17, 100, 2, 3, 20, 0, 2, -9000, 3200, 2000, -12, 8, 7, 0)
        session.handle(CMD_ARM_STATUS, data, 10.1)
        now, status = session.status_snapshot()[0]
        self.assertEqual((now, status.request_id, status.down_cmm, status.du), (10.1, 17, 2000, -12))
        session.disconnected()
        self.assertIsNone(session.status_snapshot()[0])

    def test_tracking_sends_latest_frame_at_30_hz_and_reports_expiry(self):
        session = VisionSession()
        session.set_reference((330, 230))
        session.handle(CMD_MODE, request(11, 9), 10)
        generation = session.take_request().generation
        self.assertEqual(transmit(session, 10)[0], CMD_ACK)

        for frame_id in (7, 8, 9):
            session.publish(generation, dict(found("track"), frame_id=frame_id,
                                             coordinate_space="undistorted_image_px"))
            if frame_id == 7:
                self.assertEqual(TRACK_SAMPLE.unpack(transmit(session, 10)[1])[2], 7)
        self.assertIsNone(transmit(session, 10.030))
        self.assertEqual(TRACK_SAMPLE.unpack(transmit(session, 10.034)[1])[2], 9)
        self.assertIsNone(transmit(session, 10.080))
        self.assertEqual(TRACK_SAMPLE.unpack(transmit(session, 10.51)[1])[1], STALE)

    def test_ring_measurement_sends_once_with_frame_age_and_correlates_ack(self):
        session = VisionSession()
        request_id = session.send_ring_measurement(10, 42, RING_PARKING, 2, 11.5, -3, -2.25)
        cmd, payload = transmit(session, 10.125)
        self.assertEqual(cmd, CMD_RING_MEASURE)
        self.assertEqual(RING_MEASUREMENT.unpack(payload),
                         (request_id, 42, RING_PARKING, 2, 1, 125, 115, -30, -225))
        self.assertIsNone(transmit(session, 10.126))
        session.handle(CMD_RING_MEASURE_ACK, RING_MEASUREMENT_ACK.pack(request_id + 1, 0), 10.2)
        self.assertIsNone(session.ring_measurement_ack())
        session.handle(CMD_RING_MEASURE_ACK, RING_MEASUREMENT_ACK.pack(request_id, 0), 10.2)
        self.assertEqual(session.ring_measurement_ack(), (request_id, 0))
        session.send_ring_measurement(10, 42, RING_PARKING, 2, 11, -3, None)
        self.assertIsNone(transmit(session, 10.501))
        session.send_ring_measurement(11, 43, RING_PARKING, 2, 10, -3, None)
        session.disconnected()
        self.assertIsNone(transmit(session, 11.01))

    def test_serial_shutdown_flushes_stop_without_other_writes(self):
        session = VisionSession(poll_arm=True)
        sent = []

        def writer(frame):
            sent.append(unpack(frame))
            return len(frame)

        session.bench_command(DEBUG_STOP, 3)
        session.bench_command(DEBUG_START, 3, 1)
        self.assertTrue(session.transmit(writer, 10, stop_only=True))
        self.assertFalse(session.transmit(writer, 10, stop_only=True))
        self.assertEqual(sent, [(CMD_DEBUG, struct.pack("<HBB", 3, DEBUG_STOP, 0))])

    def test_ack_wait_result_rate_and_request_generation(self):
        session = VisionSession()
        session.handle(CMD_MODE, request(), 10)
        selected = session.take_request()
        self.assertEqual(selected.mode, "material")
        self.assertEqual(transmit(session, 10), (CMD_ACK, struct.pack("<HBB", 1, 2, 0)))
        self.assertEqual(transmit(session, 10.01)[1], struct.pack("<HBB", 1, WAITING, 0))
        session.publish(selected.generation, found())
        self.assertIsNone(transmit(session, 10.02))
        self.assertEqual(transmit(session, 10.12)[1][2], OK)
        session.handle(CMD_MODE, request(3, 2), 10.13)
        session.publish(selected.generation, found())
        transmit(session, 10.13)  # 新请求ACK
        command, payload = transmit(session, 10.14)
        self.assertEqual(command, CMD_RING)
        self.assertEqual(payload, struct.pack("<HBB", 2, WAITING, 0))

    def test_rejected_command_does_not_change_mode(self):
        session = VisionSession()
        for data, code in [(request(7), 1), (request(2, target=1), 2), (request(2, 0), 3)]:
            session.handle(CMD_MODE, data, 10)
            self.assertIsNone(session.take_request())
            self.assertEqual(transmit(session, 10)[1][-1], code)

    def test_poll_after_qr_single_send_and_wrong_request_ignored(self):
        session = VisionSession()
        session.handle(CMD_MODE, request(9, 12), 10)
        selected = session.take_request()
        transmit(session, 10)
        session.publish(selected.generation, {
            "mode": "qr", "status": "confirmed", "valid": True, "confirmed": True,
            "text": "156+123+516+231", "read_time_monotonic_s": 10,
        })
        self.assertEqual(transmit(session, 10.01)[0], CMD_QR)
        self.assertIsNone(transmit(session, 10.2))
        session.handle(CMD_QUERY, struct.pack("<H", 11), 10.2)
        self.assertIsNone(transmit(session, 10.21))
        session.handle(CMD_QUERY, struct.pack("<H", 12), 10.2)
        self.assertEqual(transmit(session, 10.22)[0], CMD_QR)
        session.handle(CMD_QUERY, struct.pack("<H", 12), 11)
        self.assertEqual(transmit(session, 11)[1][2], STALE)

    def test_keyboard_stop_disconnect_and_reconnect_do_not_replay(self):
        session = VisionSession()
        selected = session.keyboard_mode("material")
        self.assertEqual(transmit(session, 10)[1], struct.pack("<HBB", 0, 2, 4))
        session.publish(selected.generation, found())
        session.disconnected()
        session.publish(selected.generation, found())
        self.assertIsNone(transmit(session, 11))
        generation = session.take_request().generation
        session.disconnected()
        self.assertIsNone(session.take_request())
        session.handle(CMD_MODE, request(0, 5), 12)
        self.assertGreater(session.take_request().generation, generation)
        transmit(session, 12)
        self.assertIsNone(transmit(session, 12.1))

    def test_short_write_is_failure(self):
        session = VisionSession()
        session.handle(CMD_ECHO, b"123", 10)
        with self.assertRaises(OSError):
            session.transmit(lambda data: len(data) - 1, 10)


class PtyTests(unittest.TestCase):
    def test_real_pyserial_receive_poll_echo_and_result(self):
        master, slave = pty.openpty()
        session = VisionSession()
        trace_events = []
        link = SerialLink(os.ttyname(slave), session,
                          trace=lambda event, data: trace_events.append((event, bytes(data))))
        parser = FrameParser(SOF_HOST)
        received = []

        def collect_until(predicate, timeout=2):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                readable, _, _ = select.select([master], [], [], .03)
                if readable:
                    received.extend(parser.feed(os.read(master, 4096)))
                if predicate():
                    return
            self.fail(f"虚拟串口等待超时: {received}")

        try:
            link.start()
            # 重复回环直到后台端口打开，测试不依赖固定sleep启动时序。
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline:
                os.write(master, pack_frame(CMD_ECHO, b"hello", SOF_MCU))
                readable, _, _ = select.select([master], [], [], .03)
                if readable:
                    received.extend(parser.feed(os.read(master, 4096)))
                if (CMD_ECHO, b"hello") in received and any(event == "发送" for event, _ in trace_events):
                    break
            self.assertIn((CMD_ECHO, b"hello"), received)
            self.assertTrue(any(event == "接收" for event, _ in trace_events))
            self.assertTrue(any(event == "发送" for event, _ in trace_events))
            received.clear()
            frame = pack_frame(CMD_MODE, request(2, 33), SOF_MCU)
            os.write(master, b"noise" + frame[:3])
            os.write(master, frame[3:])
            collect_until(lambda: any(cmd == CMD_ACK for cmd, _ in received))
            selected = session.take_request()
            self.assertEqual(selected.request_id, 33)
            session.publish(selected.generation, found(timestamp=time.monotonic()))
            collect_until(lambda: any(cmd == CMD_MATERIAL and data[2] == OK for cmd, data in received))
            received.clear()
            os.write(master, pack_frame(CMD_QUERY, struct.pack("<H", 33), SOF_MCU))
            collect_until(lambda: any(cmd == CMD_MATERIAL for cmd, _ in received))
        finally:
            link.close()
            os.close(master)
            os.close(slave)
        self.assertFalse(link.thread.is_alive())


if __name__ == "__main__":
    unittest.main()
