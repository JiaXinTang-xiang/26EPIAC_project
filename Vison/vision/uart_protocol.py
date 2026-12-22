"""沿用 UART_YC 帧格式的 v0.2 协议；纯字节逻辑，不操作串口和相机。"""

from dataclasses import dataclass
import math
import struct
import time

from Vison.vision.task_code import parse_task_code


SOF_HOST, SOF_MCU, TAIL = 0xA5, 0xA6, 0x5A
CMD_MODE, CMD_ACK, CMD_QUERY = 0x01, 0x02, 0x03
CMD_DEBUG, CMD_TRACK, CMD_ARM_STATUS, CMD_ECHO_REPORT, CMD_MCU_ECHO = 0x04, 0x14, 0x22, 0x23, 0x7E
CMD_QR, CMD_MATERIAL, CMD_RING, CMD_ECHO = 0x10, 0x12, 0x13, 0x7F
CMD_RING_MEASURE, CMD_RING_MEASURE_ACK = 0x15, 0x24
CMD_SETUP, CMD_SETUP_STATUS = 0x05, 0x25
CMD_LIGHT, CMD_LIGHT_ACK = 0x06, 0x26
CMD_BASE_DRIVE, CMD_BASE_CAPABILITY = 0x07, 0x27
CMD_WORK, CMD_WORK_STATUS = 0x08, 0x28
WORK_PACKET = struct.Struct("<IBB")
WORK_BEGIN, WORK_FINISH, WORK_ABORT = 1, 2, 3
WORK_TRANSIT, WORK_PARKED, WORK_ACTIVE, WORK_RELEASED, WORK_STOPPED = range(5)
BASE_DRIVE = struct.Struct("<HbbbB")
BASE_DRIVE_MAX_AGE_S = 0.5
BASE_DRIVE_SCALE = 100
LIGHT_COMMAND = struct.Struct("<HB")
LIGHT_BRIGHTNESS_COMMAND = struct.Struct("<HBB")
LIGHT_ACK = struct.Struct("<HBB")
SETUP_COMMAND = struct.Struct("<HBhHH")
SETUP_GRAB_HEIGHT = struct.Struct("<H")
SETUP_STORE_POSE = struct.Struct("<hHH")
SETUP_TRAY_SLOT = struct.Struct("<B")
SETUP_STATUS = struct.Struct("<HBB")
SETUP_STOP, SETUP_VIEW, SETUP_ABOVE, SETUP_JOG, SETUP_TRY, SETUP_PLACE, SETUP_PICK, SETUP_CLAW, SETUP_NUDGE = range(9)
SETUP_FIXED_VIEW, SETUP_FIXED_POINT, SETUP_FIXED_GRAB, SETUP_FIXED_STORE = range(9, 13)
SETUP_FIXED_VIEW_CUSTOM = 13
SETUP_CLAW_OPEN, SETUP_CLAW_CLOSE = 14, 15
SETUP_PARK_VIEW = 16
SETUP_TRAY_SELECT, SETUP_TRAY_PICK, SETUP_TRAY_STORE = range(17, 20)
SETUP_FIXED_STORE_PREVIEW = 20
SETUP_FIXED_TRACK_GRAB = 21
SETUP_FIXED_STORE_VIEW = 22
SETUP_BUSY, SETUP_DONE, SETUP_REJECTED, SETUP_FAULT, SETUP_STOPPED = range(5)
SETUP_ARM_READY, SETUP_BASE_READY = 1, 2
SETUP_FIXED, SETUP_FIXED_LOAD = 1 << 2, 1 << 3
TASK_MODES = {0x00: None, 0x09: "qr", 0x02: "material", 0x03: "ring", 0x0B: "track"}
MODE_TASKS = {value: key for key, value in TASK_MODES.items()}
RESULT_COMMANDS = {"qr": CMD_QR, "material": CMD_MATERIAL, "ring": CMD_RING}
TRACK_SAMPLE = struct.Struct("<HBIHhh")
TRACK_MAX_AGE_S = 0.5
ARM_STATUS = struct.Struct("<HBBHIBBIBBhHHhhBB")
RING_MEASUREMENT = struct.Struct("<HIBBBHhhh")
RING_MEASUREMENT_ACK = struct.Struct("<HB")
RING_PARKING, RING_PLACEMENT = 1, 2
ARM_HAS_RING_MEASURE = 1 << 7
DEBUG_STATUS, DEBUG_PREPARE, DEBUG_START, DEBUG_STOP, DEBUG_ECHO = range(5)
DEBUG_TRY_Z, DEBUG_PICK, DEBUG_RELEASE, DEBUG_RESET_Z = 5, 6, 7, 8
BENCH_OFF, BENCH_ARMED, BENCH_PREPARING, BENCH_READY, BENCH_FOLLOW, BENCH_ALIGNED, BENCH_STOPPED, BENCH_FAULT = range(8)
BENCH_DESCENDING, BENCH_AT_DEPTH, BENCH_RAISING, BENCH_PICK_DONE, BENCH_RELEASING = range(8, 13)
BENCH_Z_HELD, BENCH_Z_RESET_WAIT = 13, 14
BENCH_MANUAL_Z_FLAG, BENCH_Z_HELD_FLAG = 0x40, 0x80  # 状态帧 aligned_frames 字节
BENCH_FIXED_TRACK_FLAG = 0x20
BENCH_FIXED_STORE_VIEW_FLAG = 0x10
BENCH_BASE_DRIVE_FLAG = 0x01  # 0x27 底盘能力帧
BASE_COMBINED_DRIVE_FLAG = 0x02
BENCH_ALIGNED_COUNT_MASK = 0x0F
BENCH_HAS_Z, BENCH_PICK_PENDING, BENCH_CLAW_OPEN = 1 << 3, 1 << 4, 1 << 5
BENCH_QT_DIRECT = 1 << 6
BENCH_DEFAULT_DEPTH = 0xFFFF


@dataclass(frozen=True)
class ArmStatus:
    token: int
    state: int
    reason: int
    request_id: int
    job: int
    station: int
    observed_task: int
    frame_id: int
    track_status: int
    aligned_frames: int
    yaw_cdeg: int
    out_cmm: int
    down_cmm: int
    du: int
    dv: int
    flags: int
    command_error: int

# 业务状态；OK 仅代表新鲜检测/已确认二维码，不表示停稳或允许抓取。
OK, NOT_FOUND, WAITING, CAMERA_ERROR, STALE, INVALID, AMBIGUOUS, OVERFLOW = range(8)
STATUS_CODES = {
    "detected_coarse": OK, "confirmed": OK, "not_found": NOT_FOUND,
    "waiting": WAITING, "confirming": WAITING, "camera_error": CAMERA_ERROR,
    "stale": STALE, "invalid": INVALID, "ambiguous": AMBIGUOUS,
}


def crc16(data):
    """CRC16/Modbus，初值 FFFF，多项式 A001，与 UART_YC 的 C/C++ 一致。"""
    value = 0xFFFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0xA001 if value & 1 else 0)
    return value


def pack_frame(command, payload=b"", direction=SOF_HOST):
    """打包 LEN/CMD/PAYLOAD 的 CRC，帧长 LEN+6；多字节字段由调用方小端编码。"""
    payload = bytes(payload)
    if direction not in (SOF_HOST, SOF_MCU) or not 0 <= command <= 255:
        raise ValueError("帧方向或命令字非法")
    if len(payload) > 255:
        raise ValueError("数据区超过255字节")
    body = bytes((len(payload), command)) + payload
    return bytes((direction,)) + body + struct.pack("<H", crc16(body)) + bytes((TAIL,))


class FrameParser:
    """有界缓冲流式解析，支持分包/粘包/噪声；坏帧逐字节找下一合法帧。

    timeout_s 是一帧从首次进入缓冲起的期限；单帧最多261字节。
    接收轮询即使没有新字节也应调用 feed(b'')，以清除半帧。
    """

    def __init__(self, direction=SOF_MCU, timeout_s=0.2, on_error=None):
        """on_error可选接收(中文原因, 原始候选字节)，默认坏帧静默丢弃。"""
        self.direction = direction
        self.timeout_s = timeout_s
        self.on_error = on_error
        self.reset()

    def reset(self):
        """断线时清空半帧，禁止跨重连拼包。"""
        self.buffer = bytearray()
        self.started = None

    def feed(self, data, now=None):
        """输入任意字节块，返回 [(command, payload), ...]；不打印错误帧。"""
        now = time.monotonic() if now is None else now
        if self.started is not None and now - self.started > self.timeout_s:
            if self.on_error is not None:
                self.on_error("半帧超时", bytes(self.buffer))
            # 扔掉阻塞的候选帧头，仍尝试保留后续完整帧。
            del self.buffer[:1]
            self.started = None
        self.buffer.extend(data)
        frames = []
        while self.buffer:
            index = self.buffer.find(bytes((self.direction,)))
            if index < 0:
                self.buffer.clear()
                break
            if index:
                del self.buffer[:index]
                self.started = None
            if self.started is None:
                self.started = now
            if len(self.buffer) < 3:
                break
            size = self.buffer[1] + 6
            command = self.buffer[2]
            # 主控到视觉的已知控制命令严格检查长度，坏长度不能阻塞后续好帧。
            expected = {CMD_MODE: 4, CMD_QUERY: 2, CMD_ARM_STATUS: ARM_STATUS.size,
                        CMD_ECHO_REPORT: 3, CMD_RING_MEASURE_ACK: RING_MEASUREMENT_ACK.size,
                        CMD_SETUP_STATUS: SETUP_STATUS.size, CMD_LIGHT_ACK: LIGHT_ACK.size,
                        CMD_BASE_CAPABILITY: 1, CMD_WORK_STATUS: WORK_PACKET.size}
            if self.direction == SOF_MCU and command in expected and self.buffer[1] != expected[command]:
                if self.on_error is not None:
                    self.on_error("载荷长度错误", bytes(self.buffer[:3]))
                del self.buffer[0]
                self.started = None
                continue
            if len(self.buffer) < size:
                break
            candidate = self.buffer[:size]
            checksum = struct.unpack("<H", candidate[-3:-1])[0]
            if candidate[-1] == TAIL and crc16(candidate[1:-3]) == checksum:
                frames.append((command, bytes(candidate[3:-3])))
                del self.buffer[:size]
            else:
                if self.on_error is not None:
                    reason = "帧尾错误" if candidate[-1] != TAIL else "CRC校验失败"
                    self.on_error(reason, bytes(candidate))
                del self.buffer[0]
            self.started = None
        return frames


@dataclass(frozen=True)
class ModeRequest:
    """本地主循环的模式请求；generation 防止切模式时正在推理的旧帧泄漏。"""

    generation: int
    mode: str | None
    request_id: int
    source: str


def choose_track_target(targets, score=None):
    """返回唯一候选，或评分至少领先 0.15 的候选。"""
    if len(targets) == 1:
        return targets[0]
    if targets and score is not None:
        best, second = sorted(targets, key=score, reverse=True)[:2]
        if score(best) - score(second) >= 0.15:
            return best
    return None


def track_sample(result, reference, now, max_age_s, *, color_id=1, coordinate_space="undistorted_image_px"):
    """返回指定图像坐标系中的目标偏差，失效时坐标为零。"""
    if result.get("status") != "detected_coarse":
        return STATUS_CODES.get(result.get("status"), WAITING), 0, 0, 0, 0
    if (not result.get("valid") or reference is None
            or result.get("coordinate_space") != coordinate_space):
        return INVALID, 0, 0, 0, 0
    timestamp = result.get("read_time_monotonic_s")
    frame_id = result.get("frame_id")
    if timestamp is None or not 0 <= now - timestamp <= max_age_s or frame_id is None:
        return STALE, 0, 0, 0, 0
    targets = [item for item in result.get("detections", []) if item["competition_id"] == color_id]
    score = (lambda item: item["shape_score"]) if result.get("point_method") == "hsv_ellipse_center" else None
    target = choose_track_target(targets, score)
    if target is None:
        return (AMBIGUOUS if targets else NOT_FOUND), 0, 0, 0, 0
    u, v = target["center"]
    if not all(math.isfinite(value) for value in (u, v, *reference)):
        return INVALID, 0, 0, 0, 0
    du, dv = round(u - reference[0]), round(v - reference[1])
    if not -32768 <= du <= 32767 or not -32768 <= dv <= 32767:
        return INVALID, 0, 0, 0, 0
    age_ms = min(65535, math.ceil((now - timestamp) * 1000))
    return OK, frame_id & 0xFFFFFFFF, age_ms, du, dv


def encode_result(mode, request_id, result, now, max_age_s):
    """生成一帧结果。发包前再次检查新鲜度，不把旧坐标排队发送。

    定位：u16请求号/u8状态/u8数量/重复(u8身份,i16 u,i16 v)。
    二维码：u16请求号/u8状态/12个数字字节，无效时12字节全零。
    """
    status = STATUS_CODES.get(result.get("status"), WAITING)
    timestamp = result.get("read_time_monotonic_s")
    if status == OK:
        if result.get("mode") != mode or not result.get("valid"):
            status = WAITING
        elif timestamp is None or not math.isfinite(timestamp) or not 0 <= now - timestamp <= max_age_s:
            status = STALE
    if mode == "qr":
        digits = bytes(12)
        if status == OK:
            try:
                text = result["text"]
                parse_task_code(text)
                if not result.get("confirmed"):
                    raise ValueError("未确认二维码")
                digits = bytes(int(char) for char in text if char != "+")
            except (KeyError, TypeError, ValueError):
                status = INVALID
        payload = struct.pack("<HB", request_id, status) + digits
    else:
        records = []
        if status == OK:
            items = result.get("detections", [])
            if len(items) > 50:
                status = OVERFLOW
            else:
                for item in items:
                    identity = item["competition_id"]
                    identity = 0 if identity is None else identity
                    u, v = item["center"]
                    limit = 6 if mode == "material" else 3
                    if (not isinstance(identity, int) or not 0 <= identity <= limit
                            or not math.isfinite(u) or not math.isfinite(v)
                            or not 0 <= u <= 32767 or not 0 <= v <= 32767):
                        status = INVALID
                        break
                    records.append(struct.pack("<Bhh", identity, int(u + 0.5), int(v + 0.5)))
                if not records and status == OK:
                    status = NOT_FOUND
        if status != OK:
            records = []
        payload = struct.pack("<HBB", request_id, status, len(records)) + b"".join(records)
    return pack_frame(RESULT_COMMANDS[mode], payload)
