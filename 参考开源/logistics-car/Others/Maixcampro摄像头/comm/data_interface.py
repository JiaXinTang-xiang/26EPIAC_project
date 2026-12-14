"""MaixCAM 侧数据接口：通过摄像头串口（UART）与 H723 收发协议帧。

仅包含 MaixCAM 视觉端相关部分；H723 的底盘/机械臂/状态机控制由另一方实现，
本模块只负责"按约定帧格式把数据从串口发出去 / 收进来"。

    from maixcam.data_interface import MaixUart, VisionDataInterface
    from maixcam.protocol.message_types import VisionMode

    link = VisionDataInterface(MaixUart("/dev/ttyS0", 230400))
    link.open()
    while True:
        link.service()                      # 收命令 + 发心跳 + QR 重试推进
        if link.mode == VisionMode.TRACK and link.target_color:
            # ... 视觉检测得到像素误差和底盘坐标位置误差 ...
            link.send_track_result(True, link.target_color, ex_px, ey_px, vx_px_s, vy_px_s, conf, flags)
            link.send_chassis_position(True, -y_error_px, -x_error_px, conf, flags)
"""
import time

from .protocol.message_types import MessageType, VisionMode
from .protocol.uart_protocol import (BatchContext, StreamParser, encode_frame, pack_ack,
                                     pack_chassis_position, pack_chassis_speed, pack_distance_result,
                                     pack_digit_result, pack_grab_ready,
                                     pack_ring_result, pack_track_result)

DEFAULT_PROTOCOL_CONFIG = {
    "heartbeat_ms": 500,
    "qr_ack_timeout_ms": 120,
    "qr_max_retries": 3,
}


class MaixUart:
    """MaixPy v4 串口实现（实现 UartAdapter 接口：read_available / write）。

    MaixPy v4 API：
        from maix import uart
        devices = uart.list_devices()       # 例 ['/dev/ttyS0', ...]
        serial = uart.UART(device, 230400)
        serial.write(data) / write_str(s)
        serial.read(len=-1, timeout=-1)     # timeout 单位 ms，超时返回空
    """

    def __init__(self, device=None, baudrate=230400):
        self.device = device          # None 时自动取 list_devices()[0]
        self.baudrate = int(baudrate)
        self.serial = None

    def open(self):
        from maix import uart
        device = self.device
        if device is None:
            devices = uart.list_devices()
            if not devices:
                raise RuntimeError("MaixUart: no UART devices found")
            device = devices[0]
        self.serial = uart.UART(device, self.baudrate)
        self.device = device

    def read_available(self):
        if self.serial is None:
            raise RuntimeError("MaixUart is not open")
        # MaixPy推荐的非阻塞读取：只返回驱动中已经存在的数据。
        data = self.serial.read(-1, 0)
        return bytes(data) if data else b""

    def write(self, data):
        if self.serial is None:
            raise RuntimeError("MaixUart is not open")
        payload = bytes(data)
        self.serial.write(payload)
        return len(payload)

    def close(self):
        self.serial = None


class VisionDataInterface:
    """封装 MaixCAM → H723 的全部串口通信。

    - 发送：心跳、二维码、物料、距离、速度、抓取、圆环、数字、状态和错误
    - 接收：SET_MODE / TARGET_COLOR / TARGET_RING / RESET / ACK
    - 可靠性：QR_RESULT 等待 ACK，超时重发（默认 120ms、最多 3 次），耗尽后发 ERROR(1)

    TRACK单位约定：像素误差px、相对速度px/s，按有符号int16直接发送。
    RING坐标和DIGIT框坐标均采用图像像素；ToF距离采用毫米。
    """

    def __init__(self, uart, protocol_config=None, clock=None):
        self.uart = uart
        self.config = dict(DEFAULT_PROTOCOL_CONFIG if protocol_config is None else protocol_config)
        self.parser = StreamParser()
        self.seq = 0
        self.mode = VisionMode.IDLE
        self.target_color = 0
        # TARGET_COLOR is an event, not only a level: two consecutive equal
        # colors still represent two separate pickup/placement commands.
        self.target_color_events = []
        self.target_color_generation = 0
        self.target_ring = 1
        self.distance_requested = False
        self.batch_context = BatchContext()

        # 命令回调（SET_MODE/TARGET_COLOR/TARGET_RING/RESET），可选
        self.on_set_mode = None
        self.on_target_color = None
        self.on_target_ring = None
        self.on_reset = None
        self.on_calibrate = None
        self.on_measure_distance = None

        self._clock = clock if clock is not None else time.monotonic
        self._pending_qr = None      # (seq, payload)
        self._qr_sent_at = 0.0
        self._qr_retries = 0
        self._last_heartbeat = 0.0

    # ---- 生命周期 ----
    def open(self):
        if hasattr(self.uart, "open"):
            self.uart.open()

    def close(self):
        if hasattr(self.uart, "close"):
            self.uart.close()

    # ---- 内部工具 ----
    def _now(self):
        return self._clock()

    @staticmethod
    def _i16_01(value):
        return max(-32768, min(32767, int(round(float(value) * 10.0))))

    @staticmethod
    def _u16_01(value):
        return max(0, min(65535, int(round(float(value) * 10.0))))

    def _send(self, msg_type, payload=b""):
        seq, self.seq = self.seq, (self.seq + 1) & 0xFF
        self.uart.write(encode_frame(msg_type, seq, payload))
        return seq

    # ---- 发送（MaixCAM → H723）----
    def send_heartbeat(self):
        return self._send(MessageType.HEARTBEAT)

    def send_ack(self, acked_type, acked_seq, status=0):
        return self._send(MessageType.ACK, pack_ack(int(acked_type), int(acked_seq), int(status)))

    def send_qr_result(self, values):
        """发送 12 字节二维码结果（两批颜色+位置），并进入 ACK/重试流程。"""
        payload = bytes(values)
        if len(payload) != 12:
            raise ValueError("QR_RESULT payload must be exactly 12 bytes")
        seq = self._send(MessageType.QR_RESULT, payload)
        self._pending_qr = (seq, payload)
        self._qr_sent_at = self._now()
        self._qr_retries = 0
        return seq

    @staticmethod
    def _i16(value):
        return max(-32768, min(32767, int(round(float(value)))))

    def send_track_result(self, valid, color, ex_px, ey_px, vx_px_s, vy_px_s, confidence, flags):
        payload = pack_track_result(bool(valid), int(color),
                                    self._i16(ex_px), self._i16(ey_px),
                                    self._i16(vx_px_s), self._i16(vy_px_s),
                                    int(confidence), int(flags))
        return self._send(MessageType.TRACK_RESULT, payload)

    def send_distance_result(self, valid, distance_mm=0, confidence=0, flags=0):
        """发送ToF到目标面的绝对距离；不计算距地高度或夹爪下降量。"""
        payload = pack_distance_result(valid, distance_mm, confidence, flags)
        return self._send(MessageType.DISTANCE_RESULT, payload)

    def send_chassis_speed(self, valid, vx_mm_s=0, vy_mm_s=0, vw_mrad_s=0, confidence=0, flags=0):
        """发送视觉闭环计算出的底盘速度；无效时始终发送零速度。"""
        if not valid:
            vx_mm_s, vy_mm_s, vw_mrad_s = 0, 0, 0
        payload=pack_chassis_speed(valid,vx_mm_s,vy_mm_s,vw_mrad_s,confidence,flags)
        return self._send(MessageType.CHASSIS_SPEED,payload)

    def send_chassis_position(self, valid, x_error_px=0, y_error_px=0,
                              confidence=0, flags=0):
        """发送目标相对底盘的位置误差；速度闭环由H723完成。"""
        payload=pack_chassis_position(valid,x_error_px,y_error_px,confidence,flags)
        if self.batch_context.owns_track:
            payload = self.batch_context.position(payload)
            return self._send(MessageType.BATCH_POSITION, payload) if payload is not None else None
        return self._send(MessageType.CHASSIS_POSITION,payload)

    def send_grab_ready(self, valid, color, distance_mm, ex_px, ey_px, confidence, flags=0):
        """停盘、对中和距离均稳定后，只发送一次的原子抓取就绪帧。"""
        payload=pack_grab_ready(valid,color,distance_mm,ex_px,ey_px,confidence,flags)
        if self.batch_context.owns_track:
            payload = self.batch_context.ready(payload)
            return self._send(MessageType.BATCH_GRAB_READY, payload) if payload is not None else None
        return self._send(MessageType.GRAB_READY,payload)

    def send_ring_result(self, valid, centers_px, confidence, stability_px):
        centers_px = [(self._i16(x), self._i16(y)) for x, y in centers_px]
        payload = pack_ring_result(bool(valid), centers_px, int(confidence), self._u16_01(stability_px))
        return self._send(MessageType.RING_RESULT, payload)

    def send_digit_result(self, valid, digit, cx_px, cy_px, width_px, height_px,
                          confidence, flags=0):
        payload=pack_digit_result(valid,digit,cx_px,cy_px,width_px,height_px,confidence,flags)
        return self._send(MessageType.DIGIT_RESULT,payload)

    def send_status(self, payload=b""):
        return self._send(MessageType.STATUS, bytes(payload))

    def send_error(self, code=1):
        return self._send(MessageType.ERROR, bytes((int(code),)))

    # ---- 接收与状态推进（每个主循环调用一次）----
    def service(self, now=None):
        """读串口、解析并分发命令、推进心跳与 QR 重试；返回本周期解析到的帧。"""
        now = self._now() if now is None else now
        frames = self.parser.feed(self.uart.read_available())
        for frame in frames:
            self._handle_frame(frame)
        self._service_heartbeat(now)
        self._service_qr_retry(now)
        return frames

    def _handle_frame(self, frame):
        if frame.msg_type == MessageType.ACK and len(frame.payload) == 3:
            acked_type, acked_seq, status = frame.payload[0], frame.payload[1], frame.payload[2]
            if (self._pending_qr and acked_type == MessageType.QR_RESULT
                    and acked_seq == self._pending_qr[0] and status == 0):
                self._pending_qr = None
            return

        status = 0
        if frame.msg_type in (MessageType.PICK_BATCH_START, MessageType.PICK_ITEM_RESULT):
            ctx = self.batch_context
            old_token = (ctx.session, ctx.index)
            status = ctx.start(frame.payload) if frame.msg_type == MessageType.PICK_BATCH_START else ctx.result(frame.payload)
            if status == 0 and ctx.state == "TRACKING" and old_token != (ctx.session, ctx.index):
                self.mode = VisionMode.TRACK; self.target_color = ctx.colors[ctx.index]
            self.send_ack(frame.msg_type, frame.seq, status)
            return
        if frame.msg_type == MessageType.SET_MODE and len(frame.payload) == 1 and frame.payload[0] in tuple(VisionMode):
            if frame.payload[0] != VisionMode.TRACK:
                self.batch_context.cancel()
            self.mode = VisionMode(frame.payload[0])
            if self.on_set_mode:
                self.on_set_mode(self.mode)
        elif frame.msg_type == MessageType.TARGET_COLOR and len(frame.payload) == 1 and 1 <= frame.payload[0] <= 6:
            self.target_color = frame.payload[0]
            self.target_color_events.append(int(frame.payload[0]))
            self.target_color_events = self.target_color_events[-16:]
            self.target_color_generation += 1
            if self.on_target_color:
                self.on_target_color(self.target_color)
        elif frame.msg_type == MessageType.TARGET_RING and len(frame.payload) == 1 and 1 <= frame.payload[0] <= 3:
            self.target_ring = frame.payload[0]
            if self.on_target_ring:
                self.on_target_ring(frame.payload[0])
        elif frame.msg_type == MessageType.RESET and len(frame.payload) == 0:
            self.batch_context.cancel()
            self.mode, self.target_color, self.target_ring = VisionMode.IDLE, 0, 1
            self.target_color_events.clear()
            self.distance_requested = False
            if self.on_reset:
                self.on_reset()
        elif frame.msg_type == MessageType.CALIBRATE:
            if self.on_calibrate:
                self.on_calibrate(bytes(frame.payload))
        elif frame.msg_type == MessageType.MEASURE_DISTANCE and len(frame.payload) == 0:
            self.distance_requested = True
            if self.on_measure_distance:
                self.on_measure_distance()
        else:
            status = 1
        if frame.msg_type in (MessageType.SET_MODE, MessageType.TARGET_COLOR,
                              MessageType.TARGET_RING, MessageType.RESET,
                              MessageType.CALIBRATE, MessageType.MEASURE_DISTANCE):
            self.send_ack(frame.msg_type, frame.seq, status)

    def pop_target_color_event(self):
        """Pop the oldest TARGET_COLOR command, preserving command order."""
        if not self.target_color_events:
            return None
        return self.target_color_events.pop(0)

    def _service_heartbeat(self, now):
        if (now - self._last_heartbeat) * 1000 >= self.config["heartbeat_ms"]:
            self.send_heartbeat()
            self._last_heartbeat = now

    def _service_qr_retry(self, now):
        if not self._pending_qr:
            return
        timeout = self.config["qr_ack_timeout_ms"] / 1000.0
        if now - self._qr_sent_at >= timeout:
            if self._qr_retries >= self.config["qr_max_retries"]:
                self._pending_qr = None
                self.send_error(1)
            else:
                seq, payload = self._pending_qr
                self.uart.write(encode_frame(MessageType.QR_RESULT, seq, payload))
                self._qr_sent_at = now
                self._qr_retries += 1
