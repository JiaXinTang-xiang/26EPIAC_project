#!/usr/bin/env python3
"""打印串口工具需要的HEX指令，不打开串口、不修改识别模式。"""

import argparse
import struct

from Vison.vision.uart_protocol import CMD_MODE, CMD_QUERY, CMD_ECHO, MODE_TASKS, SOF_MCU, pack_frame


def main():
    """示例：python protocol_tool.py mode material --request-id 1。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("mode", "query", "echo"))
    parser.add_argument("mode", nargs="?", choices=("qr", "material", "ring", "stop"))
    parser.add_argument("--request-id", type=int, default=1)
    args = parser.parse_args()
    if not 1 <= args.request_id <= 65535:
        parser.error("请求号范围1～65535")
    if args.command == "mode":
        if args.mode is None:
            parser.error("mode 后须指定 qr/material/ring/stop")
        task = 0 if args.mode == "stop" else MODE_TASKS[args.mode]
        frame = pack_frame(CMD_MODE, struct.pack("<BBH", task, 0, args.request_id), SOF_MCU)
    elif args.command == "query":
        frame = pack_frame(CMD_QUERY, struct.pack("<H", args.request_id), SOF_MCU)
    else:
        frame = pack_frame(CMD_ECHO, b"\x11\x22\x33", SOF_MCU)
    print(frame.hex(" ").upper())


if __name__ == "__main__":
    main()
