#!/usr/bin/env python3
"""115200 串口回环，支持适配器短接、STM32 回包和 STM32 主动发包。"""

import argparse
import struct
import time

import serial

from Vison.vision.uart_protocol import (
    CMD_DEBUG, CMD_ECHO, CMD_ECHO_REPORT, CMD_MCU_ECHO, DEBUG_ECHO,
    SOF_HOST, SOF_MCU, FrameParser, pack_frame,
)
from Vison.vision.serial_debug import HexTrace


def write_frame(uart, frame, trace):
    if uart.write(frame) != len(frame):
        raise OSError("发送未完成")
    if trace is not None:
        trace("发送", frame)


def read_frames(uart, parser, trace, seconds=1.0):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        data = uart.read(max(1, uart.in_waiting))
        if trace is not None and data:
            trace("接收", data)
        yield from parser.feed(data)


def run_stm32_loopback(uart, trace, initiated_by_mcu):
    parser = FrameParser(SOF_MCU, on_error=trace)
    payloads = [b"", bytes(range(255)), bytes([0xA5, 0xA6, 0x5A, 0, 255, 0x0D, 0x0A])]
    if initiated_by_mcu:
        token = 0x1234
        request = struct.pack("<HBB", token, DEBUG_ECHO, 0)
        expected = struct.pack("<H", token) + b"\xA5\xA6\x5A\x00"
        write_frame(uart, pack_frame(CMD_DEBUG, request), trace)
        echoed = False
        for command, payload in read_frames(uart, parser, trace, 2.0):
            if command == CMD_ECHO and payload == expected:
                write_frame(uart, pack_frame(CMD_ECHO, payload), trace)
                echoed = True
            elif command == CMD_ECHO_REPORT and len(payload) == 3 and payload[:2] == expected[:2]:
                if not echoed or payload[2] != 0:
                    raise ValueError(f"STM32 主动回环未通过，状态 {payload[2]}")
                print("STM32 主动回环通过：A6 请求、A5 应答，STM32 报告校验成功。")
                return
        raise ValueError("未收到 STM32 回环报告，请确认固件和串口")

    for index, payload in enumerate(payloads, 1):
        write_frame(uart, pack_frame(CMD_MCU_ECHO, payload), trace)
        for command, received in read_frames(uart, parser, trace):
            if command == CMD_MCU_ECHO:
                if received != payload:
                    raise ValueError(f"第 {index} 组 STM32 回环载荷不一致")
                break
        else:
            raise ValueError(f"第 {index} 组未收到 STM32 回包，请确认固件、串口和待机状态")
    print("STM32 回环通过：3 组载荷一致，帧方向和 CRC 校验通过。")


def main():
    """发送有限组协议帧并逐字节比较回读，成功退出0，失败退出1。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="串口路径，例如 /dev/ttyUSB0 或 /dev/serial/by-id/...")
    parser.add_argument("--hex", action="store_true", help="显示每组发送/接收的十六进制字节，默认只显示结果")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--stm32", action="store_true", help="Jetson 发 A5，STM32 解包后回 A6")
    mode.add_argument("--from-stm32", action="store_true", help="触发 STM32 发 A6 并检查 A5 回包")
    args = parser.parse_args()
    trace = HexTrace() if args.hex else None
    try:
        with serial.Serial(args.port, 115200, timeout=0.05, write_timeout=0.5,
                           xonxoff=False, rtscts=False, dsrdtr=False, exclusive=True) as uart:
            # 打开端口后的短暂枚举/启动数据不计入测试。
            time.sleep(0.2)
            uart.reset_input_buffer()
            if args.stm32 or args.from_stm32:
                print("串口已打开，115200、8N1；测试机械臂 STM32。", flush=True)
                run_stm32_loopback(uart, trace, args.from_stm32)
                return 0
            print("串口已打开，115200、8N1；测试适配器自身TXD/RXD短接回环。", flush=True)
            payloads = [b"UART test", bytes(range(256))[:255], bytes([0xA5, 0xA6, 0x5A, 0, 255])]
            for index, payload in enumerate(payloads, 1):
                frame = pack_frame(CMD_ECHO, payload)
                write_frame(uart, frame, trace)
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
