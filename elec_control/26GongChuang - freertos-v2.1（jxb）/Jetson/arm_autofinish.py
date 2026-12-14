"""从串口屏发车，到扫码点读任务码，六个作业工位各模拟一秒。"""

import argparse
from time import monotonic, sleep

import cv2

from qr_scan import decode_task, open_camera


STATION_NAMES = ("RAW1", "PROC1", "BUF1", "RAW2", "PROC2", "BUF2")
WORK_SECONDS = 1.0
POLL_SECONDS = 0.1


def exchange(port, command):
    """一次只发一条命令，收到完整行才交给业务逻辑。"""
    port.reset_input_buffer()
    port.write((command + "\r\n").encode("ascii"))
    reply = port.read_until(b"\n", size=96)
    if not reply.endswith(b"\r\n"):
        return ""
    try:
        return reply[:-2].decode("ascii")
    except UnicodeDecodeError:
        return ""


def run_one_route(port, camera_device):
    """扫码相机只在 QR 点打开，退出路线时释放设备。"""
    detector = cv2.QRCodeDetector()
    camera = None
    task = None
    qr_accepted = False
    last_camera_error = ""
    armed = False
    active_job = 0
    working_station = 0
    work_started = 0.0
    acknowledged_station = 0
    going_home = False
    previous_status = ""

    try:
        while True:
            sleep(POLL_SECONDS)
            reply = exchange(port, "STATUS")
            if not reply.startswith("STATUS "):
                working_station = 0
                continue
            if reply != previous_status:
                print(reply, flush=True)
                previous_status = reply

            fields = {}
            for field in reply.split()[1:]:
                key, separator, value = field.partition("=")
                if separator:
                    fields[key] = value
            phase = fields.get("PHASE", "")
            link = fields.get("LINK", "")
            home = fields.get("HOME", "")
            if "JOB" not in fields:
                print("STATUS 缺少 JOB，请先烧录机械臂扫码验证固件。", flush=True)
                return 1
            try:
                route = int(fields["ROUTE"])
                station = int(fields["STATION"])
                job = int(fields["JOB"])
            except (ValueError, KeyError):
                working_station = 0
                continue

            # 必须观察一次待机就绪，避免接手一台已经在运行的车。
            if not armed:
                if phase == "READY" and job == 0 and link == "UP" and home == "OK":
                    armed = True
                    print("扫码和自动放行已就绪，请在串口屏选择路线。", flush=True)
                continue
            if active_job == 0:
                if job == 0 or route not in (1, 2):
                    continue
                active_job = job
                print(f"开始监测路线 {route}，任务 {active_job}。", flush=True)

            if phase in ("STOPPING", "STOPPED", "FAULT") or home == "ERR":
                print("当前任务已停止或故障，退出自动放行。", flush=True)
                return 1
            if phase == "READY" and job == 0:
                if going_home:
                    print("返程完成，底盘和机械臂已回到 READY。", flush=True)
                    return 0
                print("任务已回到待机，未确认本轮返程完成。", flush=True)
                return 1
            if job != 0 and job != active_job:
                print("任务号已改变，请在待机时重新启动自动放行。", flush=True)
                return 1
            if job == active_job and phase == "GOING_HOME":
                going_home = True

            # 机械臂再校验任务号、停车状态和运输姿态，屏幕指令发出后才允许出发。
            if phase == "QR_WAIT" and job == active_job and link == "UP" and home == "OK":
                working_station = 0
                if qr_accepted:
                    continue
                if task is None:
                    if camera is None:
                        try:
                            camera, device = open_camera(camera_device)
                            print(f"到达扫码点，已打开 {device}。", flush=True)
                            last_camera_error = ""
                        except RuntimeError as error:
                            if str(error) != last_camera_error:
                                last_camera_error = str(error)
                                print(last_camera_error, flush=True)
                            sleep(0.5)
                            continue
                    ok, frame = camera.read()
                    if not ok:
                        camera.release()
                        camera = None
                        sleep(0.5)
                        continue
                    task = decode_task(detector, frame)
                    if task is None:
                        continue
                    camera.release()
                    camera = None
                    print(f"识别到任务码 {task['code']}。", flush=True)
                command = f"QR {active_job} {task['code']}"
                reply = exchange(port, command)
                if reply == f"ACK {command}":
                    qr_accepted = True
                    print("机械臂已发送串口屏显示指令，等待底盘离开扫码点。", flush=True)
                else:
                    print(f"任务码待确认：{reply or '未收到完整回复'}。", flush=True)
                continue

            if camera is not None:
                camera.release()
                camera = None

            # 串口屏提前放行或链路掉线时，取消本站计时。
            if (job != active_job or link != "UP" or home != "OK" or phase != "PREGRASP"
                    or not 1 <= station <= len(STATION_NAMES) or station <= acknowledged_station):
                working_station = 0
                continue
            if task is None:
                print("底盘已到作业工位，但本轮没有扫码结果，请确认两个主板均已更新。", flush=True)
                return 1

            now = monotonic()
            if working_station != station:
                working_station = station
                work_started = now
                print(f"{STATION_NAMES[station - 1]} 到站，模拟作业 {WORK_SECONDS:g} 秒。", flush=True)
                continue
            if now - work_started < WORK_SECONDS:
                continue

            command = f"FINISH {active_job} {station}"
            reply = exchange(port, command)
            if reply == f"ACK {command}":
                acknowledged_station = station
                print(f"{STATION_NAMES[station - 1]} 放行已接受，等底盘离站。", flush=True)
            else:
                # 先回到 STATUS 确认仍在本站，才用同一个任务号和工位再次请求。
                work_started = now
                print(f"{STATION_NAMES[station - 1]} 放行待确认：{reply or '未收到完整回复'}。", flush=True)
    finally:
        if camera is not None:
            camera.release()


def main():
    parser = argparse.ArgumentParser(description="到站扫码、工位模拟作业及自动放行")
    parser.add_argument("port", nargs="?", default="/dev/ttyCH341USB0", help="机械臂 USB 串口设备")
    parser.add_argument("--camera", help="扫码相机固定路径，默认优先使用 Generic RGB Camera。")
    args = parser.parse_args()
    try:
        import serial
    except ImportError:
        parser.exit(1, "缺少 pyserial，请先安装。\n")

    try:
        with serial.Serial(args.port, 115200, timeout=0.6, write_timeout=1.0, exclusive=True) as port:
            print(f"已打开 {args.port}，等待机械臂 READY。", flush=True)
            return run_one_route(port, args.camera)
    except (OSError, serial.SerialException) as error:
        parser.exit(1, f"串口通信中断：{error}\n")
    except KeyboardInterrupt:
        print("已退出 Jetson 自动放行。", flush=True)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
