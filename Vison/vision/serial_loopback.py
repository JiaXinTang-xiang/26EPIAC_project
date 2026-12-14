#!/usr/bin/env python3
"""USB串口硬件回环：短接适配器自己的TXD/RXD，115200测试，不启动识别。"""

import argparse
import time

import serial

from Vison.vision.uart_protocol import CMD_ECHO, SOF_HOST, FrameParser, pack_frame
from Vison.vision.serial_debug import HexTrace


def main():
    """发送有限组协议帧并逐字节比较回读，成功退出0，失败退出1。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="串口路径，例如 /dev/ttyUSB0 或 /dev/serial/by-id/...")
    parser.add_argument("--hex", action="store_true", help="显示每组发送/接收的十六进制字节，默认只显示结果")
    args = parser.parse_args()
    trace = HexTrace() if args.hex else None
    try:
        with serial.Serial(args.port, 115200, timeout=0.05, write_timeout=0.5,
                           xonxoff=False, rtscts=False, dsrdtr=False, exclusive=True) as uart:
            print("串口已打开，115200、8N1；测试适配器自身TXD/RXD短接回环。", flush=True)
            # 打开端口后的短暂枚举/启动数据不计入测试。
            time.sleep(0.2)
            uart.reset_input_buffer()
            payloads = [b"UART test", bytes(range(256))[:255], bytes([0xA5, 0xA6, 0x5A, 0, 255])]
            for index, payload in enumerate(payloads, 1):
                frame = pack_frame(CMD_ECHO, payload)
                if uart.write(frame) != len(frame):
                    raise OSError("发送未完成")
                if trace is not None:
                    trace("发送", frame)
                received = bytearray()
                deadline = time.monotonic() + 1.0
                while len(received) < len(frame) and time.monotonic() < deadline:
                    received.extend(uart.read(len(frame) - len(received)))
                if trace is not None:
                    trace("接收", received)
                if received != frame:
                    print(f"第{index}组未通过：发送{len(frame)}字节，收到{len(received)}字节。")
                    if trace is None:
                        print(f"发送：{frame.hex(' ').upper()}")
                        print(f"接收：{received.hex(' ').upper() or '（空）'}")
                    print("请确认TXD与RXD已短接，且串口未被其他程序占用。")
                    return 1
                decoded = FrameParser(SOF_HOST).feed(received)
                if decoded != [(CMD_ECHO, payload)]:
                    raise ValueError("回读内容的协议或CRC校验失败")
            print("回环测试通过：3组数据收发一致，协议帧和CRC校验通过。")
            return 0
    except (serial.SerialException, OSError, ValueError) as exc:
        print(f"回环测试失败：{exc}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
