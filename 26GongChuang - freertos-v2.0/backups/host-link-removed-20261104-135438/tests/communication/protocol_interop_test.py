"""电脑字节级互验：上位机原版protocol.py生成请求，真实C通信代码生成响应；无物理串口。"""
import argparse
import importlib.util
from pathlib import Path
import random
import struct
import subprocess
import sys

sys.dont_write_bytecode = True  # 只读使用工程外的上位机副本，不在那里产生pycache


def main():
    args = argparse.ArgumentParser()
    args.add_argument("--protocol", default="D:/桌面/smp/protocol.py")
    args.add_argument("--bridge", default=str(Path(__file__).with_name("communication_host_test.exe")))
    cfg = args.parse_args()
    spec = importlib.util.spec_from_file_location("upstream_protocol", cfg.protocol)
    protocol = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = protocol
    spec.loader.exec_module(protocol)
    count = 0

    def check(ok, message):
        nonlocal count
        count += 1
        if not ok:
            raise AssertionError(message)

    def exchange(raw):
        result = subprocess.run([cfg.bridge, "--wire"], input=raw, capture_output=True, check=True)
        decoder = protocol.StreamDecoder()
        frames = []
        # 连C端回包也拆成单字节，验证Python端对真实返回格式的解析。
        for byte in result.stdout:
            frames.extend(decoder.feed(bytes([byte])))
        check(not decoder.buffer, "C输出不能含文本或残缺帧")
        check(not result.stderr, "C桥接不能有DMA/缓存错误")
        return frames

    ping = protocol.Frame(protocol.Command.PING, 1, payload=bytes.fromhex("78 56 34 12"))
    check(ping.encode().hex().upper() == "A55A0101010000000000000400785634126608", "协议文档PING黄金帧")
    requests = [ping, protocol.Frame(protocol.Command.GET_STATUS, 2), protocol.Frame(protocol.Command.STOP, 3)]
    frames = exchange(b"".join(frame.encode() for frame in requests))
    check([frame.cmd for frame in frames] == [0x81, 0x82, 0x83, 0x84], "PING/STATUS/ACK/DONE顺序")
    check(frames[0].payload == ping.payload + b"\0", "真实C路径PONG source=0，不复制模拟标记")
    status = protocol.ChassisStatus.decode(frames[1].payload)
    check(not status.flags & protocol.SIMULATED, "STATUS模拟位为0")
    check(status.route_id == 0 and status.step_count == 0, "未选路线不冒充起点2")
    check(frames[2].payload == frames[3].payload == b"\x03\0", "STOP接受和完成结果")
    check(frames[2].seq == frames[3].seq == 3, "STOP应答序号匹配")

    rng = random.Random(20261026)
    requests = [protocol.Frame(protocol.Command.PING, seq, 0x89ABCDEF, 7,
                              struct.pack("<I", rng.randrange(2**32))) for seq in range(1, 65)]
    requests.append(protocol.Frame(protocol.Command.PING, 65535, 0xFFFFFFFF, 255, b"\xa5\x5a\xa5\x5a"))
    frames = exchange(b"".join(frame.encode() for frame in requests))
    check(len(frames) == len(requests), "多帧粘包不丢应答")
    for request, response in zip(requests, frames):
        check((response.cmd, response.seq, response.run_id, response.station, response.payload) ==
              (0x81, request.seq, request.run_id, request.station, request.payload + b"\0"),
              "随机nonce/上下文、65535序号和payload内帧头保持原样")

    good = protocol.Frame(protocol.Command.PING, 77, payload=b"test").encode()
    bad_crc = bytearray(good)
    bad_crc[-1] ^= 0x80
    bad_version = bytearray(good)
    bad_version[2] = 2
    bad_length = bytearray(good)
    bad_length[11:13] = struct.pack("<H", 129)
    zero_seq = bytearray(good)
    zero_seq[4:6] = b"\0\0"
    zero_seq[-2:] = struct.pack("<H", protocol.crc16(zero_seq[2:-2]))
    frames = exchange(b"garbage\xa5" + bad_crc + bad_version + bad_length + zero_seq + good)
    check(len(frames) == 1 and frames[0].seq == 77, "错误CRC/版本/长度/序号被丢弃，随后好帧恢复")
    requests = [protocol.Frame(protocol.Command.PING, 9, 12, 3, bytes(range(128))),
                protocol.Frame(0x77, 10, 34, 4, bytes(range(128)))]
    frames = exchange(b"".join(frame.encode() for frame in requests))
    check([frame.payload for frame in frames] == [b"\x01\x01", b"\x77\x02"], "最大143字节帧的非法载荷/未知命令NACK")
    check([(f.seq, f.run_id, f.station) for f in frames] == [(9, 12, 3), (10, 34, 4)], "NACK原上下文回显")
    local_requests = [
        protocol.Frame(protocol.Command.STATION_MOVE, 21, 27, 3, struct.pack('<hhH', 100, -25, 3000)),
        protocol.Frame(protocol.Command.STATION_RETURN, 22, 27, 3, struct.pack('<H', 3000)),
        protocol.Frame(protocol.Command.STATION_MOVE, 23, 27, 3, b'bad'),
        protocol.Frame(protocol.Command.STATION_SEARCH, 24, 27, 3, struct.pack('<HH', 200, 300)),
        protocol.Frame(protocol.Command.STATION_HOLD, 25, 27, 3),
        protocol.Frame(protocol.Command.STATION_SEARCH, 26, 27, 3, b'bad'),
    ]
    frames = exchange(b''.join(frame.encode() for frame in local_requests))
    check([frame.payload for frame in frames] == [b'\x05\x04', b'\x06\x04', b'\x05\x01',
                                               b'\x07\x04', b'\x08\x04', b'\x07\x01'],
          '新命令经Python组帧和C解析：未到站拒绝移动，错误长度拒绝执行')
    print(f"{count} Python/C byte interoperability checks passed; no physical UART or flashing")


if __name__ == "__main__":
    main()
