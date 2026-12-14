"""串口区域标定脚本：使用固定二维码任务观察底盘和机械动作精度。"""

from __future__ import annotations

import argparse
import time

from path_planner.serial_transport import SerialTransport


# 标定脚本固定使用的两批任务：颜色/圆环位置各三位。
FIXED_DEBUG_QR_TASK = "356+123+563+213"


def run_calibration(port: str, area: str, ring: int, batch: int) -> None:
    transport = SerialTransport(port)
    transport.set_log_callback(print)
    transport.open()
    try:
        # 先把固定任务放入下位机的二维码待取缓存，再执行区域调试动作。
        transport.send_debug_qr_task(FIXED_DEBUG_QR_TASK)
        transport.send_area_go(area, ring)
        input("车辆到达逼近点后按回车读取位姿... ")
        transport.request_pose()
        time.sleep(0.2)
        transport.poll()
        input("确认底盘位置后按回车进入机械预备姿态... ")
        transport.send_area_ready(area, ring, batch)
        input("确认 READY 姿态后按回车执行一次区域动作... ")
        transport.send_area_do(area, ring, batch)
        print("已发送 DO；请观察机械动作和串口日志，结束后按回车退出。")
        input()
    finally:
        transport.close()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM1")
    parser.add_argument("--area", choices=("ROUGH", "STORAGE"), default="ROUGH")
    parser.add_argument("--ring", type=int, choices=(1, 2, 3), default=2)
    parser.add_argument("--batch", type=int, choices=(1, 2), default=1)
    args = parser.parse_args()
    run_calibration(args.port, args.area, args.ring, args.batch)


if __name__ == "__main__":
    main()
