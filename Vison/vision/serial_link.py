"""115200串口后台轮询和请求会话；唯一串口线程收发，主线程只提交结果。"""

from collections import deque
import struct
import threading
import time

from Vison.vision.uart_protocol import (
    ARM_STATUS, BASE_COMBINED_DRIVE_FLAG, BASE_DRIVE, BASE_DRIVE_MAX_AGE_S, BENCH_BASE_DRIVE_FLAG,
    CMD_BASE_CAPABILITY, CMD_BASE_DRIVE,
    BENCH_DEFAULT_DEPTH, CMD_ACK, CMD_ARM_STATUS, CMD_DEBUG, CMD_ECHO, CMD_MODE,
    CMD_QUERY, CMD_RING_MEASURE, CMD_RING_MEASURE_ACK, CMD_TRACK, DEBUG_PICK, DEBUG_STATUS, DEBUG_STOP,
    DEBUG_TRY_Z, MODE_TASKS, OK, RING_MEASUREMENT, RING_MEASUREMENT_ACK, TASK_MODES,
    TRACK_MAX_AGE_S, TRACK_SAMPLE, ArmStatus, FrameParser, ModeRequest, encode_result, pack_frame, track_sample,
    CMD_SETUP, CMD_SETUP_STATUS, SETUP_COMMAND, SETUP_FIXED_GRAB, SETUP_FIXED_STORE, SETUP_FIXED_TRACK_GRAB,
    SETUP_FIXED_STORE_VIEW, SETUP_GRAB_HEIGHT,
    SETUP_STATUS, SETUP_STOP, SETUP_STORE_POSE, SETUP_TRAY_PICK, SETUP_TRAY_SELECT, SETUP_TRAY_SLOT, SETUP_TRAY_STORE,
    CMD_LIGHT, CMD_LIGHT_ACK, LIGHT_COMMAND, LIGHT_BRIGHTNESS_COMMAND, LIGHT_ACK,
    CMD_WORK, CMD_WORK_STATUS, WORK_PACKET,
)


class VisionSession:
    """独立于硬件的通信会话，锁保护模式/结果，不缓存待发送视频帧。"""

    def __init__(self, send_hz=10, max_age_s=0.5, poll_arm=False, formal=False, *, track_send_hz=30,
                 course=False):
        self.interval = 1 / send_hz
        self.track_interval = 1 / track_send_hz
        self.max_age_s = max_age_s
        self.lock = threading.RLock()
        self.request = ModeRequest(0, None, 0, "startup")
        self.pending = None
        self.latest = None
        self.controls = deque(maxlen=64)
        self.stop_frame = None
        self.next_send = 0.0
        self.last_track_frame_id = None
        self.qr_sent = False
        self.query_pending = False
        self.poll_next = 0.0
        self.poll_arm = poll_arm
        self.formal = formal
        self.course = course
        self.work_status = None
        self.arm_status = None
        self.arm_poll_next = 0.0
        self.reference = None
        self.track_color = 1
        self.track_space = "undistorted_image_px"
        self.ring_request_id = 0
        self.ring_pending = None
        self.ring_ack = None
        self.setup_status = None
        self.setup_id = 0
        self.setup_stop = None
        self.base_drive = None
        self.base_drive_next = 0.0
        self.base_drive_sent = None
        self.base_capability = None
        self.light_request_id = 0
        self.light_pending = self.light_ack = None

    def set_reference(self, point, *, color_id=1, coordinate_space="undistorted_image_px"):
        with self.lock:
            self.reference = point
            self.track_color = color_id
            self.track_space = coordinate_space

    def status_snapshot(self):
        with self.lock:
            return self.arm_status, self.request

    def send_ring_measurement(self, timestamp, frame_id, kind, target, du, dv, angle):
        """提交一次测量；串口线程发送前按原采集时间复核新鲜度。"""
        with self.lock:
            self.ring_request_id = self.ring_request_id % 65535 + 1
            self.ring_ack = None
            self.ring_pending = (self.ring_request_id, timestamp, frame_id, kind, target, du, dv, angle)
            return self.ring_request_id

    def ring_measurement_ack(self):
        with self.lock:
            return self.ring_ack

    def cancel_ring_measurement(self):
        with self.lock:
            self.ring_pending = self.ring_ack = None

    def setup_command(self, action, yaw=0, out=0, down=0, *, lift_height=None, store_pose=None, slot=None):
        """点位台架下发单次动作，停止帧优先并撤销还未发送的动作。"""
        tray_action = action in (SETUP_TRAY_SELECT, SETUP_TRAY_PICK, SETUP_TRAY_STORE)
        if tray_action and (type(slot) is not int or slot not in (1, 2, 3)):
            raise ValueError("车载仓号应为 1、2 或 3")
        with self.lock:
            if action == SETUP_STOP:
                self.controls.clear()
                self.reference = None
                self.base_drive = None
                self.setup_stop = pack_frame(CMD_SETUP, SETUP_COMMAND.pack(self.setup_id, action, 0, 0, 0))
            else:
                self.setup_id = self.setup_id % 65535 + 1
                payload = SETUP_COMMAND.pack(self.setup_id, action, yaw, out, down)
                if action in (SETUP_FIXED_GRAB, SETUP_FIXED_TRACK_GRAB) and lift_height is not None:
                    payload += SETUP_GRAB_HEIGHT.pack(lift_height)
                elif action in (SETUP_FIXED_STORE, SETUP_FIXED_STORE_VIEW) and store_pose is not None:
                    payload += SETUP_STORE_POSE.pack(*store_pose)
                elif tray_action:
                    payload += SETUP_TRAY_SLOT.pack(slot)
                self.controls.append(pack_frame(CMD_SETUP, payload))
            return self.setup_id

    def begin_base_drive(self):
        with self.lock:
            self.setup_id = self.setup_id % 65535 + 1
            self.base_drive_sent = None
            return self.setup_id

    def drive_base(self, request, stamp, velocity, *, finish=False):
        with self.lock:
            if request == self.setup_id:
                self.base_drive = request, stamp, velocity, finish

    def finish_base_drive(self, request, stamp):
        with self.lock:
            if self.base_drive_sent == request:
                self.base_drive = request, stamp, (0, 0, 0), True
                self.base_drive_next = 0.0
                return True
            self.base_drive = None
            return False

    def clear_base_drive(self):
        with self.lock:
            self.base_drive = None

    def supports_base_drive(self, now, *, combined=False):
        with self.lock:
            return bool(self.base_capability is not None and now - self.base_capability[0] < 0.8
                        and self.base_capability[1] & (BASE_COMBINED_DRIVE_FLAG if combined else BENCH_BASE_DRIVE_FLAG))

    def setup_snapshot(self):
        with self.lock:
            return self.setup_status

    def work_snapshot(self):
        with self.lock:
            return self.work_status

    def work_command(self, job, station, operation):
        with self.lock:
            self.controls.append(pack_frame(CMD_WORK, WORK_PACKET.pack(job, station, operation)))

    def set_light(self, enabled, *, brightness=None):
        with self.lock:
            self.light_request_id = self.light_request_id % 65535 + 1
            if brightness is None:
                payload = LIGHT_COMMAND.pack(self.light_request_id, int(enabled))
            else:
                payload = LIGHT_BRIGHTNESS_COMMAND.pack(self.light_request_id, int(enabled), brightness)
            self.light_pending = pack_frame(CMD_LIGHT, payload)
            self.light_ack = None
            return self.light_request_id

    def light_snapshot(self):
        with self.lock:
            return self.light_ack

    def bench_command(self, command, token, option=0, *, down_cmm=None):
        with self.lock:
            payload = struct.pack("<HBB", token, command, option)
            if command in (DEBUG_TRY_Z, DEBUG_PICK):
                payload += struct.pack("<H", BENCH_DEFAULT_DEPTH if down_cmm is None else down_cmm)
            frame = pack_frame(CMD_DEBUG, payload)
            if command == DEBUG_STOP:
                self.reference = None
                self.controls.clear()
                self.stop_frame = frame
            else:
                self.controls.append(frame)

    def _switch(self, mode, request_id, source):
        """锁内开始新一代请求，立即撤销旧帧、旧查询和旧二维码发送锁存。"""
        self.request = ModeRequest(self.request.generation + 1, mode, request_id, source)
        self.pending = self.request
        self.latest = None
        self.base_drive = None
        self.next_send = 0.0
        self.last_track_frame_id = None
        self.qr_sent = False
        self.query_pending = False
        return self.request

    def keyboard_mode(self, mode):
        """键盘调试使用请求号0，最后生效的键盘/串口事件接管当前模式。"""
        with self.lock:
            request = self._switch(mode, 0, "keyboard")
            self.controls.clear()
            # 通知串口工具当前是键盘接管，不把本地结果误认成上一条主控请求。
            self.controls.append(pack_frame(CMD_ACK, struct.pack("<HBB", 0, MODE_TASKS[mode], 4)))
            return request

    def handle(self, command, payload, now):
        """后台收到完整好帧后分发；未知命令/错长度静默丢弃，不影响识别。"""
        with self.lock:
            if command == CMD_MODE and len(payload) == 4:
                task, target, request_id = struct.unpack("<BBH", payload)
                code = 1 if task not in TASK_MODES else 2 if target != 0 else 3 if request_id == 0 else 0
                if code == 0 and (self.request.mode, self.request.request_id, self.request.source) != (
                    TASK_MODES[task], request_id, "serial",
                ):
                    self._switch(TASK_MODES[task], request_id, "serial")
                self.controls.append(pack_frame(CMD_ACK, struct.pack("<HBB", request_id, task, code)))
            elif command == CMD_QUERY and len(payload) == 2:
                request_id = struct.unpack("<H", payload)[0]
                if self.request.mode is not None and request_id == self.request.request_id:
                    self.query_pending = True
            elif command == CMD_ECHO:
                self.controls.append(pack_frame(CMD_ECHO, payload))
            elif command == CMD_ARM_STATUS and len(payload) == ARM_STATUS.size:
                self.arm_status = now, ArmStatus(*ARM_STATUS.unpack(payload))
            elif command == CMD_RING_MEASURE_ACK and len(payload) == RING_MEASUREMENT_ACK.size:
                request_id, result = RING_MEASUREMENT_ACK.unpack(payload)
                if request_id == self.ring_request_id:
                    self.ring_ack = request_id, result
            elif command == CMD_SETUP_STATUS and len(payload) == SETUP_STATUS.size:
                reported = SETUP_STATUS.unpack(payload)
                if self.setup_status is None and self.setup_id == 0:
                    self.setup_id = reported[0]
                self.setup_status = now, reported
            elif command == CMD_BASE_CAPABILITY and len(payload) == 1:
                self.base_capability = now, payload[0]
            elif command == CMD_WORK_STATUS and len(payload) == WORK_PACKET.size:
                self.work_status = now, WORK_PACKET.unpack(payload)
            elif command == CMD_LIGHT_ACK and len(payload) == LIGHT_ACK.size:
                result = LIGHT_ACK.unpack(payload)
                if result[0] == self.light_request_id:
                    self.light_ack = result

    def take_request(self):
        """主循环取得最新模式请求；快速连发时只观察最终模式，ACK仍逐条回传。"""
        with self.lock:
            request, self.pending = self.pending, None
            return request

    def publish(self, generation, result):
        """主循环提交测量；模型推理期间已换请求时丢弃本帧。"""
        with self.lock:
            if generation == self.request.generation and result.get("mode") == self.request.mode:
                self.latest = result

    def disconnected(self):
        """断开时停止通信会话，主循环退回待机；重连不自动重放之前的动作请求。"""
        with self.lock:
            self.controls.clear()
            self.stop_frame = None
            self.setup_stop = self.setup_status = None
            self.work_status = None
            self.base_drive = None
            self.base_drive_next = 0.0
            self.base_drive_sent = None
            self.base_capability = None
            self.light_pending = self.light_ack = None
            self.arm_status = None
            self.arm_poll_next = 0.0
            self.reference = None
            self.cancel_ring_measurement()
            if self.request.source != "disconnect" or self.request.mode is not None:
                self._switch(None, 0, "disconnect")

    def _next_packet(self, now):
        """控制应答优先，视觉跟随与普通识别分别限频。"""
        if self.controls:
            return self.controls.popleft()
        if self.light_pending is not None:
            packet, self.light_pending = self.light_pending, None
            return packet
        if self.ring_pending is not None:
            request, stamp, frame, kind, target, du, dv, angle = self.ring_pending
            self.ring_pending = None
            age_ms = round((now - stamp) * 1000)
            if 0 <= age_ms <= min(500, self.max_age_s * 1000):
                payload = RING_MEASUREMENT.pack(
                    request, frame & 0xFFFFFFFF, kind, target, int(angle is not None),
                    age_ms, round(du * 10), round(dv * 10), round((angle or 0) * 100),
                )
                return pack_frame(CMD_RING_MEASURE, payload)
        if self.poll_arm and now >= self.arm_poll_next:
            self.arm_poll_next = now + 0.2
            return pack_frame(CMD_DEBUG, struct.pack("<HBB", 0, DEBUG_STATUS, 2 if self.course else int(self.formal)))
        if self.base_drive is not None and now >= self.base_drive_next:
            self.base_drive_next = now + 0.04
            request, stamp, velocity, finish = self.base_drive
            if finish or 0 <= now - stamp <= min(self.max_age_s, BASE_DRIVE_MAX_AGE_S):
                if not finish:
                    self.base_drive_sent = request
                return pack_frame(CMD_BASE_DRIVE, BASE_DRIVE.pack(request, *velocity, int(finish)))
            self.base_drive = None
        request = self.request
        if request.mode is None:
            return None
        poll = self.query_pending and now >= self.poll_next
        if now < self.next_send or (not poll and request.mode == "qr" and self.qr_sent):
            return None
        result = self.latest or {"mode": request.mode, "status": "waiting", "valid": False}
        interval = self.interval
        if request.mode == "track":
            interval = self.track_interval
            sample = track_sample(result, self.reference, now, min(self.max_age_s, TRACK_MAX_AGE_S),
                                  color_id=self.track_color, coordinate_space=self.track_space)
            status, frame_id = sample[:2]
            if status == OK:
                if frame_id == self.last_track_frame_id and not poll:
                    return None
                self.last_track_frame_id = frame_id
            packet = pack_frame(CMD_TRACK, TRACK_SAMPLE.pack(request.request_id, *sample))
        else:
            packet = encode_result(request.mode, request.request_id, result, now, self.max_age_s)
        if poll:
            self.query_pending = False
            self.poll_next = now + self.interval
        self.next_send = now + interval
        if request.mode == "qr" and packet[5] == 0:
            self.qr_sent = True
        return packet

    def transmit(self, writer, now, *, stop_only=False):
        """串口线程唯一发送入口；持锁进行有界短写，确保换请求后不会发旧坐标。

        writer 必须有写超时，成功返回完整长度。写失败由链路关闭连接并清空会话，
        不在新连接上接着发送旧半包。
        """
        with self.lock:
            packet = self.setup_stop
            if packet is not None:
                self.setup_stop = None
            else:
                packet, self.stop_frame = self.stop_frame, None
            if packet is None and not stop_only:
                packet = self._next_packet(now)
            if packet is None:
                return False
            if writer(packet) != len(packet):
                raise OSError("串口未写完一帧")
            return True


class SerialLink:
    """独立线程每约2毫秒检查串口，串口异常后重连原端口。"""

    def __init__(self, port, session, trace=None):
        """port 由用户显式指定；115200、8N1、无流控，禁止自动探测其他端口。"""
        self.port, self.session = port, session
        self.trace = trace
        self.stop_event = threading.Event()
        self.thread = None

    def start(self):
        """仅串口启用时导入 pyserial；未启用串口时不要求此依赖。"""
        import serial

        self.serial_module = serial
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        """接收不阻塞主界面；故障同类只提示一次，连接恢复时中文提示。"""
        last_error = None
        while not self.stop_event.is_set():
            parser = FrameParser(on_error=self.trace)
            uart = None
            try:
                uart = self.serial_module.Serial(
                    self.port, 115200, bytesize=8, parity="N", stopbits=1,
                    timeout=0, write_timeout=0.1, xonxoff=False, rtscts=False,
                    dsrdtr=False, exclusive=True,
                )
                print(f"串口已连接：{self.port}，115200。", flush=True)
                last_error = None

                def write_packet(packet):
                    """写后记录实际已提交给驱动的字节；短写交由会话处理。"""
                    written = uart.write(packet)
                    if self.trace is not None and written:
                        self.trace("发送", packet[:written])
                    return written

                while not self.stop_event.is_set():
                    data = uart.read(min(max(uart.in_waiting, 1), 4096))
                    if self.trace is not None and data:
                        self.trace("接收", data)
                    now = time.monotonic()
                    for command, payload in parser.feed(data, now):
                        self.session.handle(command, payload, now)
                    self.session.transmit(write_packet, now)
                    self.stop_event.wait(0.002)
                while self.session.transmit(write_packet, time.monotonic(), stop_only=True):
                    pass
            except (self.serial_module.SerialException, OSError) as exc:
                detail = str(exc)
                if detail != last_error:
                    print(f"串口未连接或已断开：{detail}；正在重试。", flush=True)
                    last_error = detail
                self.session.disconnected()
            finally:
                if uart is not None:
                    uart.close()
            self.stop_event.wait(1.0)

    def close(self):
        """退出时停止轮询并等待线程释放端口。"""
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=2.0)
