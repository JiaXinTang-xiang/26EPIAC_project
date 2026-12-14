import unittest
from types import SimpleNamespace

from path_planner.gui import PathPlannerApp
from path_planner.route_transfer import ROUTE_STATUS


class Value:
    def set(self, value):
        self.value = value


class RouteDiagnosticsTests(unittest.TestCase):
    def test_pivot_fault_is_named_in_live_and_preserved_diagnostics(self):
        payload = self.diagnostic_frame()
        payload[18] = payload[25] = 5
        message = self.show(payload)
        self.assertIn("导航故障=连续转弯保护触发", message)
        self.assertIn("原始导航故障=连续转弯保护触发", message)

    def show(self, payload):
        app = object.__new__(PathPlannerApp)
        app.start_point_id = None
        app.status_var = Value()
        app._handle_serial_frame(SimpleNamespace(
            message_type=ROUTE_STATUS, payload=bytes(payload)))
        return app.status_var.value

    def diagnostic_frame(self):
        # Historical stop: wheel 3 missing, wheel 4 stale. Feedback has now
        # recovered; the fault snapshot must still explain the first stop.
        payload = bytearray(71)
        payload[:6] = bytes((3, 5, 30, 0, 1, 0))
        payload[16] = 1
        payload[20:31] = bytes((1, 1, 2, 5, 3, 2, 1, 0, 1, 11, 12))
        for offset, age in zip((31, 35, 39, 43), (10, 20, 0xFFFFFFFF, 501)):
            payload[offset:offset + 4] = age.to_bytes(4, "little")
        payload[47:51] = (12345).to_bytes(4, "little")
        payload[51:55] = bytes((1, 1, 15, 0))
        for offset, age in zip((55, 59, 63, 67), (10, 20, 30, 40)):
            payload[offset:offset + 4] = age.to_bytes(4, "little")
        return payload

    def area_frame(self):
        import struct
        payload = self.diagnostic_frame() + bytearray(66)
        payload[71:73] = bytes((1, 1))
        snapshot = struct.pack("<8BH6B4I", 1, 2, 1, 3, 4, 2, 3, 1,
                               0x1234, 5, 1, 6, 3, 7, 1,
                               0x12345678, 222, 333, 0x89ABCDEF)
        payload[73:105] = snapshot
        payload[105:137] = snapshot
        return payload

    def test_area_live_and_first_fault_are_displayed(self):
        message = self.show(self.area_frame())
        for text in ("当前区域", "首次区域故障", "等待扫码模式确认", "相机ACK",
                     "目标下标=2", "颜色=蓝", "圆环=1", "会话=4660",
                     "动作耗时=305419896ms", "阶段耗时=222ms", "等待耗时=333ms",
                     "机械结果=5", "相机错误=6", "重试=7", "二维码缓存=有效",
                     "并行机械收尾=是", "记录tick=2309737967ms"):
            self.assertIn(text, message)

    def test_legacy_truncated_and_unknown_area_keep_localization(self):
        frame = self.area_frame()
        for size in (71, 72, 73, 104, 105, 136):
            message = self.show(frame[:size])
            self.assertIn("当前定位=有效", message)
            self.assertNotIn("当前区域", message)
        frame[71] = 2
        self.assertNotIn("当前区域", self.show(frame))
        self.assertIn("当前定位=有效", self.show(frame))

    def test_area_invalid_first_fault_and_unknown_enum(self):
        frame = self.area_frame()
        frame[72] = 0
        frame[73:81] = bytes((250,) * 8)
        message = self.show(frame)
        self.assertIn("未知(250)", message)
        self.assertNotIn("首次区域故障", message)

    def test_first_navigation_fault_survives_current_idle_and_recovered_pose(self):
        message = self.show(self.diagnostic_frame())
        self.assertIn("首次错误：导航运行失败", message)
        self.assertIn("原始导航故障=定位无效", message)
        self.assertIn("故障点索引=5", message)
        self.assertIn("故障时定位=无效", message)
        self.assertIn("M3=无反馈", message)
        self.assertIn("M4=501ms(超时)", message)
        self.assertIn("当前定位=有效", message)

    def test_imu_failure_is_distinct_from_fresh_wheel_feedback(self):
        payload = self.diagnostic_frame()
        payload[28:31] = bytes((0, 15, 0))
        for offset in (31, 35, 39, 43):
            payload[offset:offset + 4] = (10).to_bytes(4, "little")
        message = self.show(payload)
        self.assertIn("故障时IMU=无效", message)
        self.assertNotIn("无反馈", message)
        self.assertNotIn("(超时)", message)

    def test_action_fault_is_not_misreported_as_navigation_fault(self):
        payload = self.diagnostic_frame()
        payload[22] = 5
        payload[24:27] = bytes((2, 0, 3))
        message = self.show(payload)
        self.assertIn("首次错误：区域动作失败", message)
        self.assertIn("原始导航故障=无故障", message)

    def test_old_status_payloads_still_display_without_diagnostic_extension(self):
        for size in (6, 17, 20):
            with self.subTest(size=size):
                payload = self.diagnostic_frame()[:size]
                message = self.show(payload)
                self.assertIn("控制板状态：错误", message)
                self.assertNotIn("首次错误", message)

    def test_truncated_or_unknown_extension_is_not_decoded(self):
        for payload in (self.diagnostic_frame()[:70], self.diagnostic_frame()):
            if len(payload) == 71:
                payload[20] = 2
            with self.subTest(size=len(payload)):
                self.assertNotIn("首次错误", self.show(payload))


if __name__ == "__main__":
    unittest.main()
