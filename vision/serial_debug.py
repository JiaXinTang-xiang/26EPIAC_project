"""手动启用的HEX抓包；无实例就无输出，不参与帧判定或业务处理。"""

import time


class HexTrace:
    """记录收发字节和坏帧原因，错误明细限为每秒一次，避免噪声刷屏。"""

    def __init__(self, output=print):
        """output接收一行字符串，可替换为测试收集器；默认打印终端。"""
        self.output = output
        self.started = time.monotonic()
        self.last_error = float("-inf")

    def __call__(self, event, data):
        """event为发送/接收或错误原因；data为原始字节，接收块不保证完整帧。"""
        now = time.monotonic()
        if event not in ("发送", "接收"):
            if now - self.last_error < 1.0:
                return
            self.last_error = now
        raw = bytes(data)
        # 接收块可很大，分行输出但保留每个字节，便于复制对照。
        chunks = [raw[index:index + 64] for index in range(0, len(raw), 64)] or [b""]
        for chunk in chunks:
            self.output(f"串口{event} +{now - self.started:.3f}秒：{chunk.hex(' ').upper() or '（空）'}")
