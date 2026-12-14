"""K230 网络视觉服务端（立创·庐山派）—— WiFi + TCP 服务，USB 摄像头 LAB 检测。

功能：
  1. 连接 WiFi（WIFI_SSID/WIFI_PASS），启动 TCP 服务器（默认端口 8888）
  2. 主机通过网络连接后，持续收到检测结果的 JSON 行：
       {"color":"BLACK","n":1,"w":120,"h":180,"a":0.667,"cx":320,"cy":240,
        "fps":24.5,"servo":90}
     字段：color 颜色名 / n 色块数 / w,h 外接矩形宽高(像素) / a 宽高比 /
           cx,cy 矩形几何中心(像素) / fps / servo 当前舵机角
  3. 接收主机命令（每条命令一行文本）：
       servo N      舵机缓动到 N 度（0~180）
       fmt          列出 USB 图像格式
       fmt N        切换 USB 图像格式（N=列表索引）
       status       立即回一条检测结果
       stop         暂停结果回传（再发 status 恢复单条）
       PUT <远程文件名> <字节数>\\n + <字节内容>   上传文件到 /sdcard/
       run <文件名>   执行 /sdcard/ 下的文件（新程序接管，退出后回到服务）
  4. 板子端可选显示双画面（SHOW_DISPLAY）。

部署：本文件先通过 IDE/TF 卡在板子上运行一次（改好 WiFi 账号密码），
      之后即可全部通过网络操作，不需要再插 USB 数据线。

主机端配套脚本：tools/k230_client.py
"""
import os
import time

try:
    import _thread as thread
except ImportError:
    import thread

import gc
import network
import socket

try:
    import ujson as json
except ImportError:
    import json

from machine import PWM, FPIOA

from media.display import *
from media.media import *
from media.uvc import UVC
from nonai2d import CSC

import image

# =============================================================================
# 配置
# =============================================================================
WIFI_SSID = "你的WiFi名"     # <<< 必改
WIFI_PASS = "你的WiFi密码"   # <<< 必改
TCP_PORT = 8888              # 主机连接端口
SHOW_DISPLAY = True          # 板子端是否显示双画面（False=省资源，纯网络模式）
DISPLAY_INTERVAL_FRAMES = 2  # 每 N 帧才显示一次，降低 VIRT 上传压力
SEND_INTERVAL_MS = 200       # 检测结果回传间隔（毫秒）

UVC_WIDTH = 640
UVC_HEIGHT = 480
UVC_FPS = 30
SNAPSHOT_MAX_RETRIES = 40  # 连续丢帧最大重试次数：画面剧变时跳过本帧，
                           # 避免忙等占满 CPU 加剧卡顿/花屏

UVC_FORMAT_LIST = [
    ("MJPEG", ("FORMAT_MJPEG", "FOURCC_MJPEG")),
    ("YUY2",  ("FORMAT_YUY2",  "FOURCC_YUY2")),
    ("UYVY",  ("FORMAT_UYVY",  "FOURCC_UYVY")),
    ("NV12",  ("FORMAT_NV12",  "FOURCC_NV12")),
    ("I420",  ("FORMAT_I420",  "FOURCC_I420")),
]
UVC_FORMAT_INDEX = 0

TARGET_COLOR = 5
MIN_AREA = 1500
ASPECT_MIN = 0.0
ASPECT_MAX = 0.0

SERVO_ENABLE = True
SERVO_PIN = 47
SERVO_PWM_CH = 3
SERVO_ANGLE_MIN = 0
SERVO_ANGLE_MAX = 180
SERVO_PULSE_MIN_NS = 500000
SERVO_PULSE_MAX_NS = 2500000
SERVO_INIT_ANGLE = 90
SERVO_STEP_DEG = 2
SERVO_STEP_MS = 20

# LAB 阈值（K230 find_blobs 坐标：L 0~100，a/b -128~127）
LAB_PROFILES = {
    5: ("BLACK", (0, 15, -10, 10, -10, 10)),
}
PROFILES = LAB_PROFILES
# =============================================================================

_servo_current = SERVO_INIT_ANGLE
_servo_target = SERVO_INIT_ANGLE
_fmt_request = None
_send_enabled = True


# -----------------------------------------------------------------------------
# WiFi
# -----------------------------------------------------------------------------
def connect_wifi():
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    if not wlan.isconnected():
        print("连接 WiFi: %s ..." % WIFI_SSID)
        wlan.connect(WIFI_SSID, WIFI_PASS)
        for _ in range(150):          # 最多等 15 秒
            if wlan.isconnected():
                break
            time.sleep_ms(100)
    if not wlan.isconnected():
        raise RuntimeError("WiFi 连接失败，请检查 SSID/密码")
    print("WiFi 已连接: %s" % wlan.ifconfig()[0])
    return wlan.ifconfig()[0]


# -----------------------------------------------------------------------------
# UVC（同 usb_lab_detect.py）
# -----------------------------------------------------------------------------
def _format_fourcc(entry):
    name, aliases = entry
    for alias in aliases:
        value = getattr(UVC, alias, None)
        if value is not None:
            return value
    return None


def _fourcc_candidates():
    cands = []
    for entry in UVC_FORMAT_LIST:
        value = _format_fourcc(entry)
        if value is not None and value not in cands:
            cands.append(value)
    return cands


def _mode_fields(mode):
    return (getattr(mode, "width", None), getattr(mode, "height", None),
            getattr(mode, "fourcc", None), getattr(mode, "fps", None))


def _print_format_list():
    for i, entry in enumerate(UVC_FORMAT_LIST):
        print(" %s[%d] %s" % ("*" if i == UVC_FORMAT_INDEX else " ",
                              i, entry[0]))


def open_uvc():
    plugin, devname = UVC.probe()
    wait_ms = 0
    while not plugin and wait_ms < 5000:
        time.sleep_ms(100)
        wait_ms += 100
        plugin, devname = UVC.probe()
    if not plugin:
        raise RuntimeError("未检测到 USB 摄像头")
    print("USB 摄像头: %s" % devname)
    modes = UVC.list_video_mode()
    print("摄像头支持的模式:")
    for i, m in enumerate(modes):
        print("  %d: %s" % (i, m))
    selected = None
    preferred = _format_fourcc(UVC_FORMAT_LIST[UVC_FORMAT_INDEX])
    if preferred is not None:
        try:
            succ, actual = UVC.select_video_mode(
                UVC.video_mode(UVC_WIDTH, UVC_HEIGHT, preferred, UVC_FPS))
            if succ:
                selected = actual
        except BaseException as exc:
            print("首选格式失败: %s" % exc)
    for fourcc in _fourcc_candidates():
        if selected is not None:
            break
        try:
            succ, actual = UVC.select_video_mode(
                UVC.video_mode(UVC_WIDTH, UVC_HEIGHT, fourcc, UVC_FPS))
            if succ:
                selected = actual
                break
        except BaseException as exc:
            print("模式 fourcc=%s 失败: %s" % (fourcc, exc))
    if selected is None and modes:
        try:
            succ, actual = UVC.select_video_mode(modes[0])
            if succ:
                selected = actual
        except BaseException as exc:
            print("默认模式失败: %s" % exc)
    if selected is None:
        raise RuntimeError("无法协商可用模式")
    w, h, fourcc, fps = _mode_fields(selected)
    w = w or UVC_WIDTH
    h = h or UVC_HEIGHT
    print("协商模式: %dx%d fourcc=%s fps=%s" % (w, h, fourcc, fps))
    if not UVC.start(cvt=True):
        raise RuntimeError("UVC.start 失败")
    return int(w), int(h)


def do_format_switch(index, pic_w, pic_h):
    global UVC_FORMAT_INDEX
    if not 0 <= index < len(UVC_FORMAT_LIST):
        return None
    new_fourcc = _format_fourcc(UVC_FORMAT_LIST[index])
    if new_fourcc is None:
        return None
    old_fourcc = _format_fourcc(UVC_FORMAT_LIST[UVC_FORMAT_INDEX])
    old_index = UVC_FORMAT_INDEX

    def rollback():
        try:
            UVC.select_video_mode(
                UVC.video_mode(pic_w, pic_h, old_fourcc, UVC_FPS))
            UVC.start(cvt=True)
            UVC_FORMAT_INDEX = old_index
        except BaseException:
            pass

    try:
        UVC.stop()
        succ, actual = UVC.select_video_mode(
            UVC.video_mode(pic_w, pic_h, new_fourcc, UVC_FPS))
        if not succ:
            rollback()
            return None
        w, h, _, _ = _mode_fields(actual)
        w = w or pic_w
        h = h or pic_h
        if (w, h) != (pic_w, pic_h):
            UVC.stop()
            rollback()
            return None
        UVC.start(cvt=True)
        UVC_FORMAT_INDEX = index
        return (w, h)
    except BaseException:
        rollback()
        return None


def _snapshot_uvc(csc):
    """取一帧并做 CSC 转换；连续丢帧超过上限返回 None（跳过本帧）。

    画面剧变时 MJPEG 解码跟不上会持续丢帧，忙等死循环会占满 CPU
    加剧卡顿；限次重试 + 短 sleep，让解码/传输自行恢复。
    """
    retries = 0
    while retries < SNAPSHOT_MAX_RETRIES:
        try:
            frame = UVC.snapshot()
        except Exception:
            frame = None
        if frame is not None:
            try:
                img = csc.convert(frame)
            except Exception:
                img = None
            if img is not None:
                return img
        retries += 1
        time.sleep_ms(2)
    return None


# -----------------------------------------------------------------------------
# 舵机（网络命令设置目标角，插值线程缓动）
# -----------------------------------------------------------------------------
def init_servo():
    if not SERVO_ENABLE:
        return None
    try:
        fpioa = FPIOA()
        fpioa.set_function(SERVO_PIN, getattr(FPIOA, "PWM%d" % SERVO_PWM_CH))
        pwm = PWM(SERVO_PWM_CH)
        pwm.freq(50)
        set_servo_pulse(pwm, SERVO_INIT_ANGLE)
        print("舵机就绪: GPIO%d -> PWM%d" % (SERVO_PIN, SERVO_PWM_CH))
        return pwm
    except BaseException as exc:
        print("舵机初始化失败: %s" % exc)
        return None


def set_servo_pulse(pwm, angle):
    global _servo_current
    try:
        angle = int(angle)
    except (TypeError, ValueError):
        return _servo_current
    angle = max(SERVO_ANGLE_MIN, min(SERVO_ANGLE_MAX, angle))
    span = SERVO_PULSE_MAX_NS - SERVO_PULSE_MIN_NS
    ns = (SERVO_PULSE_MIN_NS +
          (angle - SERVO_ANGLE_MIN) * span // (SERVO_ANGLE_MAX - SERVO_ANGLE_MIN))
    pwm.duty_ns(ns)
    _servo_current = angle
    return angle


def servo_smooth_loop(pwm):
    while True:
        diff = _servo_target - _servo_current
        if diff != 0:
            step = (SERVO_STEP_DEG if abs(diff) > SERVO_STEP_DEG
                    else abs(diff))
            set_servo_pulse(pwm, _servo_current + (step if diff > 0 else -step))
        time.sleep_ms(SERVO_STEP_MS)


# -----------------------------------------------------------------------------
# 网络：命令处理
# -----------------------------------------------------------------------------
def handle_command(client, cmd):
    """处理一行命令，返回给客户端的回复文本（None=不回）。"""
    global _servo_target, _fmt_request, _send_enabled
    cmd = cmd.strip()
    if not cmd:
        return None
    text = cmd.lower()
    if text == "stop":
        _send_enabled = False
        return "OK send paused"
    if text == "status" or text == "get":
        _send_enabled = True
        return None          # 主循环会立即回一条最新结果
    if text.startswith("fmt"):
        parts = cmd.split()
        if len(parts) == 1:
            return "formats: " + ", ".join(
                "%d=%s%s" % (i, e[0], "*" if i == UVC_FORMAT_INDEX else "")
                for i, e in enumerate(UVC_FORMAT_LIST))
        try:
            index = int(parts[1])
        except ValueError:
            return "ERROR usage: fmt N"
        _fmt_request = index
        return "OK switch request -> %d" % index
    if text.startswith("servo ") or text.startswith("s "):
        parts = cmd.split()
        try:
            angle = int(parts[1])
        except (IndexError, ValueError):
            return "ERROR usage: servo N"
        _servo_target = max(SERVO_ANGLE_MIN, min(SERVO_ANGLE_MAX, angle))
        return "OK servo target %d (current %d)" % (_servo_target,
                                                    _servo_current)
    if cmd.startswith("PUT "):
        return _handle_put(client, cmd)
    if text.startswith("run "):
        name = cmd.split(maxsplit=1)[1].strip()
        path = "/sdcard/" + name
        try:
            with open(path, "r") as stream:
                code = stream.read()
        except OSError as exc:
            return "ERROR %s" % exc
        client.send(("RUNNING %s\n" % name).encode())
        try:
            exec(code, {})      # 新程序接管；退出后回到服务循环
        except BaseException as exc:
            return "ERROR exec: %s" % exc
        return "done %s" % name
    if text in ("help", "?"):
        return ("commands: servo N | fmt [N] | status | stop | "
                "PUT name size | run name")
    return "ERROR unknown command: %s" % cmd


def _handle_put(client, cmd):
    """PUT <name> <size>：随后接收 size 字节内容，保存到 /sdcard/<name>。"""
    parts = cmd.split()
    if len(parts) != 3:
        return "ERROR usage: PUT <name> <size>"
    name = parts[1]
    try:
        size = int(parts[2])
    except ValueError:
        return "ERROR bad size"
    if size > 512 * 1024:
        return "ERROR file too large (max 512KB)"
    data = b""
    deadline = time.ticks_ms() + 30000
    while len(data) < size:
        if time.ticks_diff(deadline, time.ticks_ms()) < 0:
            return "ERROR put timeout"
        try:
            chunk = client.recv(size - len(data))
        except OSError:
            time.sleep_ms(10)
            continue
        if not chunk:
            return "ERROR connection closed during put"
        data += chunk
    path = "/sdcard/" + name
    try:
        with open(path, "wb") as stream:
            stream.write(data)
    except OSError as exc:
        return "ERROR %s" % exc
    return "OK saved %s (%d bytes)" % (name, len(data))


# -----------------------------------------------------------------------------
# 主流程
# -----------------------------------------------------------------------------
def main():
    global _fmt_request
    servo_pwm = None
    csc = None
    client = None
    client_buf = b""
    try:
        ip = connect_wifi()

        if SHOW_DISPLAY:
            # 显示缓冲按配置尺寸建（Display.init 必须在 MediaManager.init 前）
            Display.init(Display.VIRT, width=UVC_WIDTH * 2, height=UVC_HEIGHT,
                         to_ide=True, fps=60)
        MediaManager.init()
        pic_w, pic_h = open_uvc()
        if (pic_w, pic_h) != (UVC_WIDTH, UVC_HEIGHT):
            print("警告: 实际帧 %dx%d 与配置不同，检测仍按实际尺寸进行"
                  % (pic_w, pic_h))
        # CSC 按实际帧尺寸创建：max 小于实际帧会转换错位 -> 彩屏
        csc = CSC(CSC.PIXEL_FORMAT_RGB_565, max_width=pic_w,
                  max_height=pic_h, buf_num=3)

        servo_pwm = init_servo()
        if servo_pwm is not None:
            thread.start_new_thread(servo_smooth_loop, (servo_pwm,))

        if SHOW_DISPLAY:
            canvas = image.Image(pic_w * 2, pic_h, image.RGB565)

        # TCP 服务器
        server = socket.socket()
        try:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        except Exception:
            pass
        server.bind(("0.0.0.0", TCP_PORT))
        server.listen(1)
        server.setblocking(False)

        print("== K230 网络视觉服务 ==")
        print("地址: %s:%d" % (ip, TCP_PORT))
        print("主机运行 tools/k230_client.py %s %d 即可连接" % (ip, TCP_PORT))

        fps = time.clock()
        last_send = 0
        last_result = {}
        frame_count = 0

        while True:
            # ---- 网络：accept / recv（非阻塞）----
            if client is None:
                try:
                    conn, addr = server.accept()
                    conn.setblocking(False)
                    client = conn
                    client_buf = b""
                    print("主机已连接: %s" % (addr[0],))
                    conn.send(b"HELLO K230 vision server\n")
                    _send_enabled = True
                except OSError:
                    pass
            else:
                try:
                    data = client.recv(1024)
                    if data:
                        client_buf += data
                        while b"\n" in client_buf:
                            line, client_buf = client_buf.split(b"\n", 1)
                            reply = handle_command(client,
                                                   line.decode("utf-8", "ignore"))
                            if reply is not None:
                                try:
                                    client.send((reply + "\n").encode())
                                except OSError:
                                    pass
                    elif data == b"":
                        print("主机已断开")
                        client = None
                        client_buf = b""
                except OSError:
                    pass

            # ---- 格式切换请求 ----
            if _fmt_request is not None:
                request = _fmt_request
                _fmt_request = None
                result = do_format_switch(request, pic_w, pic_h)
                if result is not None:
                    pic_w, pic_h = result
                    if SHOW_DISPLAY:
                        canvas = image.Image(pic_w * 2, pic_h, image.RGB565)
                    print("当前格式: %s" % UVC_FORMAT_LIST[UVC_FORMAT_INDEX][0])
                    if client is not None:
                        try:
                            client.send(("OK format %s\n"
                                         % UVC_FORMAT_LIST[
                                             UVC_FORMAT_INDEX][0]).encode())
                        except OSError:
                            pass

            # ---- 检测 ----
            os.exitpoint()
            fps.tick()
            frame_count += 1
            img = _snapshot_uvc(csc)
            if img is None:
                # 连续丢帧：跳过本帧（不检测、不显示坏帧、不回传旧结果）
                continue

            report = {}
            found = []
            for color_id, entry in PROFILES.items():
                if TARGET_COLOR and color_id != TARGET_COLOR:
                    continue
                name, ranges = entry
                blobs = img.find_blobs([list(ranges)], area_threshold=MIN_AREA,
                                       pixels_threshold=MIN_AREA, merge=True)
                sizes = []
                for blob in blobs:
                    aspect = float(blob[2]) / max(1, blob[3])
                    if ASPECT_MIN and aspect < ASPECT_MIN:
                        continue
                    if ASPECT_MAX and aspect > ASPECT_MAX:
                        continue
                    sizes.append((blob[2], blob[3], aspect,
                                  blob[0] + blob[2] // 2,
                                  blob[1] + blob[3] // 2))
                    if SHOW_DISPLAY:
                        img.draw_rectangle(blob[0], blob[1], blob[2], blob[3],
                                           color=(0, 255, 0), thickness=3)
                        img.draw_cross(blob[0] + blob[2] // 2,
                                       blob[1] + blob[3] // 2,
                                       color=(0, 255, 0), size=8, thickness=2)
                sizes.sort(key=lambda s: s[0] * s[1], reverse=True)
                if sizes:
                    found.append((name, len(sizes), sizes[0]))
            if found:
                name, count, size = found[0]
                report = {"color": name, "n": count, "w": size[0],
                          "h": size[1], "a": round(size[2], 3),
                          "cx": size[3], "cy": size[4]}
            else:
                report = {"color": "NONE", "n": 0}
            report["fps"] = round(fps.fps(), 1)
            report["servo"] = _servo_current
            last_result = report

            # ---- 显示（可选，节流：每 DISPLAY_INTERVAL_FRAMES 帧一次）----
            if (SHOW_DISPLAY and
                    frame_count % max(1, DISPLAY_INTERVAL_FRAMES) == 0):
                try:
                    canvas.clear()
                    mask_img = None
                    try:
                        for color_id, entry in PROFILES.items():
                            if TARGET_COLOR and color_id != TARGET_COLOR:
                                continue
                            m = img.binary([list(entry[1])], copy=True)
                            if mask_img is None:
                                mask_img = m
                            else:
                                mask_img.b_or(m)
                    except Exception:
                        mask_img = None
                    if mask_img is not None:
                        canvas.draw_image(mask_img, 0, 0, alpha=256)
                    canvas.draw_image(img, pic_w, 0, alpha=256)
                    info = "%s:%d W=%d H=%d A=%.2f" % (
                        report.get("color", "NONE"), report.get("n", 0),
                        report.get("w", 0), report.get("h", 0),
                        report.get("a", 0.0)) if report.get("n") else \
                        "NO COLOR"
                    canvas.draw_string_advanced(8, 8, 24, info,
                                                color=(0, 255, 255))
                    canvas.draw_string_advanced(8, 40, 20,
                                                "FPS %.1f" % fps.fps(),
                                                color=(255, 255, 0))
                    Display.show_image(canvas, 0, 0)
                except Exception:
                    pass

            # ---- 结果回传（节流）----
            now = time.ticks_ms()
            if (client is not None and _send_enabled and
                    time.ticks_diff(now, last_send) >= SEND_INTERVAL_MS):
                last_send = now
                try:
                    client.send((json.dumps(report) + "\n").encode())
                except OSError:
                    client = None
                    client_buf = b""

            del img
            if frame_count % 60 == 0:
                gc.collect()
    except KeyboardInterrupt:
        print("用户停止")
    except BaseException as exc:
        print("异常: %s" % exc)
    finally:
        if servo_pwm is not None:
            try:
                servo_pwm.deinit()
            except Exception:
                pass
        try:
            UVC.stop()
        except Exception:
            pass
        try:
            Display.deinit()
        except Exception:
            pass
        if csc is not None:
            try:
                csc.destroy()
            except Exception:
                pass
        try:
            server.close()
        except Exception:
            pass
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        try:
            MediaManager.deinit()
        except Exception:
            pass


if __name__ == "__main__":
    main()
