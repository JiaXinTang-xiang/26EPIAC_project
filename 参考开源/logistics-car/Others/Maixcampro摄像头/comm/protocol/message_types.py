from enum import IntEnum


class MessageType(IntEnum):
    HEARTBEAT = 0x01
    ACK = 0x02
    QR_RESULT = 0x10
    TRACK_RESULT = 0x20
    DISTANCE_RESULT = 0x21
    CHASSIS_SPEED = 0x22
    GRAB_READY = 0x23
    CHASSIS_POSITION = 0x24
    RING_RESULT = 0x30
    DIGIT_RESULT = 0x31
    STATUS = 0x40
    ERROR = 0x41
    SET_MODE = 0x80
    TARGET_COLOR = 0x81
    TARGET_RING = 0x82
    RESET = 0x83
    CALIBRATE = 0x84
    MEASURE_DISTANCE = 0x85
    PICK_BATCH_START = 0x86
    PICK_ITEM_RESULT = 0x87
    BATCH_GRAB_READY = 0x25
    BATCH_POSITION = 0x26


class VisionMode(IntEnum):
    IDLE = 0
    QR = 1
    TRACK = 2
    RING = 3
    DIGIT = 4
    STACK = 5


class ColorId(IntEnum):
    RED = 1
    YELLOW = 2
    BLUE = 3
    GREEN = 4
    BLACK = 5
    LIGHT_BLUE = 6
