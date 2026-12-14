"""UART framing and streaming parser.

CRC covers VERSION through the final PAYLOAD byte (not the A5 5A sync bytes).
The two CRC bytes are little-endian. All payload multi-byte integers are also
little-endian. LENGTH is payload length only and is limited to 255 by the wire
format; this implementation applies a smaller configurable safety limit.
"""
from dataclasses import dataclass
import struct
from typing import Iterable, List

from .crc16 import crc16_ccitt

SYNC = b"\xA5\x5A"
VERSION = 0x01
HEADER_SIZE = 6
TRAILER_SIZE = 2


class BatchContext:
    """Authoritative pickup queue; canceled sessions remain rejected until reboot."""
    def __init__(self):
        self.session = 0; self.batch = 0; self.colors = (); self.index = 0
        self.state = "NONE"; self.snapshot = None; self.rejected = set()
        self.owns_track = False

    def start(self, payload):
        p = payload
        if (len(p) != 8 or p[0] != 1 or not (p[1] or p[2]) or
                p[3] not in (1, 2) or p[4] != 3 or
                any(c < 1 or c > 6 for c in p[5:])):
            return 1
        session = p[1] | p[2] << 8
        if session in self.rejected:
            return 1
        if session == self.session:
            return 0 if self.batch == p[3] and self.colors == tuple(p[5:]) else 1
        if self.state in ("TRACKING", "WAIT_ARM"):
            return 1
        self.session, self.batch, self.colors = session, p[3], tuple(p[5:])
        self.index = 0; self.state = "TRACKING"; self.snapshot = None; self.owns_track = True
        return 0

    def result(self, payload):
        p = payload
        if (len(p) != 5 or p[0] != 1 or p[3] > 2 or p[4] > 1 or
                (p[1] | p[2] << 8) != self.session or
                self.session in self.rejected):
            return 1
        if p[3] < self.index and p[4] == 0:
            return 0
        if p[3] != self.index or self.state != "WAIT_ARM":
            return 1
        if p[4]:
            self.fail()
        else:
            self.index += 1; self.snapshot = None
            self.state = "FINISHED" if self.index == 3 else "TRACKING"
        return 0

    def cancel(self):
        self.fail()
        self.owns_track = False

    def fail(self):
        if self.session:
            self.rejected.add(self.session)
            self.state = "FAILED"; self.snapshot = None

    def tag(self):
        return struct.pack("<BHB", 1, self.session, self.index)

    def position(self, payload):
        if self.state not in ("TRACKING", "WAIT_ARM"):
            return None
        if self.state == "WAIT_ARM" and payload[0]:
            payload = struct.pack("<BhhBB", 1, 0, 0, self.snapshot[8], 1)
        return self.tag() + payload

    def ready(self, payload):
        if self.state == "TRACKING":
            if not payload[0] or payload[1] != self.colors[self.index] or not payload[9] & 1:
                return None
            self.snapshot = bytes(payload); self.state = "WAIT_ARM"
        if self.state != "WAIT_ARM":
            return None
        return self.tag() + self.snapshot


@dataclass(frozen=True)
class Frame:
    msg_type: int
    seq: int
    payload: bytes = b""
    version: int = VERSION


class ProtocolError(ValueError):
    pass


def encode_frame(msg_type: int, seq: int, payload: bytes = b"") -> bytes:
    payload = bytes(payload)
    if len(payload) > 255:
        raise ProtocolError("payload exceeds one-byte LENGTH")
    body = bytes((VERSION, msg_type & 0xFF, len(payload), seq & 0xFF)) + payload
    return SYNC + body + struct.pack("<H", crc16_ccitt(body))


def decode_frame(raw: bytes, max_payload: int = 128) -> Frame:
    if len(raw) < HEADER_SIZE + TRAILER_SIZE or raw[:2] != SYNC:
        raise ProtocolError("bad frame sync or size")
    version, msg_type, length, seq = raw[2:6]
    expected = HEADER_SIZE + length + TRAILER_SIZE
    if version != VERSION or length > max_payload or len(raw) != expected:
        raise ProtocolError("bad version, length, or frame size")
    received_crc = struct.unpack_from("<H", raw, expected - 2)[0]
    if received_crc != crc16_ccitt(raw[2:expected - 2]):
        raise ProtocolError("CRC mismatch")
    return Frame(msg_type, seq, bytes(raw[6:6 + length]), version)


class StreamParser:
    """Noise-tolerant parser which preserves incomplete frames between feeds."""

    def __init__(self, max_payload: int = 128):
        self.max_payload = max_payload
        self.buffer = bytearray()
        self.crc_errors = 0
        self.format_errors = 0

    def feed(self, data: Iterable[int]) -> List[Frame]:
        self.buffer.extend(data)
        frames: List[Frame] = []
        while True:
            sync_at = self.buffer.find(SYNC)
            if sync_at < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer[-1:] == SYNC[:1] else b""
                break
            if sync_at:
                del self.buffer[:sync_at]
            if len(self.buffer) < HEADER_SIZE:
                break
            version, length = self.buffer[2], self.buffer[4]
            if version != VERSION or length > self.max_payload:
                self.format_errors += 1
                del self.buffer[0]
                continue
            total = HEADER_SIZE + length + TRAILER_SIZE
            if len(self.buffer) < total:
                break
            candidate = bytes(self.buffer[:total])
            try:
                frames.append(decode_frame(candidate, self.max_payload))
                del self.buffer[:total]
            except ProtocolError:
                self.crc_errors += 1
                del self.buffer[0]
        return frames


def pack_ack(acked_type: int, acked_seq: int, status: int = 0) -> bytes:
    return struct.pack("<BBB", acked_type, acked_seq, status)


def pack_qr_result(values: Iterable[int]) -> bytes:
    values = tuple(values)
    if len(values) != 12 or any(not 0 <= value <= 255 for value in values):
        raise ProtocolError("QR result must contain exactly 12 bytes")
    return bytes(values)


def pack_track_result(valid: bool, color: int, x_01mm: int, y_01mm: int,
                      vx_01mm_s: int, vy_01mm_s: int, confidence: int, flags: int) -> bytes:
    return struct.pack("<BBhhhhBB", int(valid), color, x_01mm, y_01mm,
                       vx_01mm_s, vy_01mm_s, confidence, flags)


def pack_distance_result(valid: bool, distance_mm: int, confidence: int, flags: int = 0) -> bytes:
    """Pack absolute ToF-to-target distance. Payload: valid,u16 mm,confidence,flags."""
    distance_mm = max(0, min(65535, int(round(float(distance_mm)))))
    return struct.pack("<BHBB", int(bool(valid)), distance_mm,
                       max(0, min(100, int(confidence))), int(flags) & 0xFF)


def pack_chassis_speed(valid: bool, vx_mm_s: int, vy_mm_s: int, vw_mrad_s: int,
                       confidence: int, flags: int = 0) -> bytes:
    """Pack camera-generated chassis velocity command."""
    clamp_i16=lambda value:max(-32768,min(32767,int(round(float(value)))))
    return struct.pack("<BhhhBB",int(bool(valid)),clamp_i16(vx_mm_s),
                       clamp_i16(vy_mm_s),clamp_i16(vw_mrad_s),
                       max(0,min(100,int(confidence))),
                       int(flags)&0xFF)


def pack_chassis_position(valid: bool, x_error_px: int, y_error_px: int,
                          confidence: int, flags: int = 0) -> bytes:
    """Pack chassis-frame relative position error for the H723 position loop.

    Chassis X (forward/back) is negative image Y; chassis Y (lateral) is
    negative image X. H723 owns position-to-speed conversion and motor control.
    """
    clamp_i16=lambda value:max(-32768,min(32767,int(round(float(value)))))
    if not valid: x_error_px=y_error_px=0
    return struct.pack("<BhhBB",int(bool(valid)),clamp_i16(x_error_px),
                       clamp_i16(y_error_px),max(0,min(100,int(confidence))),
                       int(flags)&0xFF)


def pack_grab_ready(valid: bool, color: int, distance_mm: int,
                    ex_px: int, ey_px: int, confidence: int, flags: int) -> bytes:
    """Pack one atomic grab trigger: valid,color,distance,alignment error,quality,flags."""
    clamp_i16=lambda value:max(-32768,min(32767,int(round(float(value)))))
    distance=max(0,min(65535,int(round(float(distance_mm))))) if valid else 0
    return struct.pack("<BBHhhBB",int(bool(valid)),int(color)&0xFF,distance,
                       clamp_i16(ex_px),clamp_i16(ey_px),
                       max(0,min(100,int(confidence))),int(flags)&0xFF)


def pack_ring_result(valid: bool, centers_px, confidence: int, stability_01px: int) -> bytes:
    flat = tuple(value for center in centers_px for value in center)
    if len(flat) != 6:
        raise ProtocolError("ring result requires three XY centers")
    return struct.pack("<BhhhhhhBH", int(valid), *flat, confidence, stability_01px)


def pack_digit_result(valid: bool, digit: int, cx_px: int, cy_px: int,
                      width_px: int, height_px: int, confidence: int, flags: int = 0) -> bytes:
    """Pack OCR result: valid,digit,box centre/size in pixels,confidence,flags."""
    clamp_i16=lambda value:max(-32768,min(32767,int(round(float(value)))))
    return struct.pack("<BBhhhhBB",int(bool(valid)),int(digit)&0xFF,
                       clamp_i16(cx_px),clamp_i16(cy_px),clamp_i16(width_px),
                       clamp_i16(height_px),max(0,min(100,int(confidence))),int(flags)&0xFF)
