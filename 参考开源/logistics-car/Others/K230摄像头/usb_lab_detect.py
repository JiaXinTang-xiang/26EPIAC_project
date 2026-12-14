"""K230 USB 摄像头 LAB 检测（立创·庐山派）—— 掩膜 + 矩形框双画面 + 尺寸 + 舵机。

与 color_detect_lab_hsv.py 的检测逻辑完全相同（find_blobs 画框、binary 掩膜、
宽/高/宽高比测量、舵机插值、双画面），唯一区别：视频源从 MIPI Sensor
换成 USB UVC 摄像头（media.uvc.UVC）。

USB 摄像头接线：插板子的 USB 口（USB HOST，需配合转接的 OTG/HUB 接口）。
程序启动会先探测 UVC 设备并打印支持的模式，自动协商：
  优先按 UVC_WIDTH x UVC_HEIGHT @ UVC_FPS 尝试 MJPEG、再 YUY2，
  都失败则用设备列出的第一个模式。

注意：USB 摄像头的白平衡/色彩与 gc2093 不同，LAB 阈值（尤其黑色）建议
      重新标定后再用；当前沿用 gc2093 标定值作起手。

舵机：排针12(GPIO47)->PWM3，终端输入 0~180 缓动控制，同 color_detect。
"""
import os
import time

try:
    import _thread as thread
except ImportError:
    import thread

import gc

from machine import PWM, FPIOA

from media.display import *
from media.media import *
from media.uvc import UVC
from nonai2d import CSC   # 硬件颜色空间转换：UVC 帧(frame_info) -> RGB565 Image

import image

# =============================================================================
# 测试配置
# =============================================================================
UVC_WIDTH = 640            # USB 摄像头目标分辨率（协商失败会自动换）
UVC_HEIGHT = 480
UVC_FPS = 30
SNAPSHOT_MAX_RETRIES = 40  # 连续丢帧的最大重试次数：剧变场景 MJPEG 解码
                           # 跟不上会持续丢帧，超过此次数就跳过本帧检测，
                           # 避免忙等把 CPU 占满、加剧卡顿和花屏

# ---- USB 图像格式列表（运行时终端输入 "fmt N" 切换，N=列表索引）----
# 闪烁/花屏时换一种格式试：MJPEG 省 USB 带宽但有解码环节；
# YUY2/UYVY 免解码但占用带宽大（USB 口带宽不足时会丢帧闪烁）。
# 每种格式带多个别名，兼容不同固件的常量命名（FORMAT_* / FOURCC_*）。
UVC_FORMAT_LIST = [
    ("MJPEG", ("FORMAT_MJPEG", "FOURCC_MJPEG")),
    ("YUY2",  ("FORMAT_YUY2",  "FOURCC_YUY2")),
    ("UYVY",  ("FORMAT_UYVY",  "FOURCC_UYVY")),
    ("NV12",  ("FORMAT_NV12",  "FOURCC_NV12")),
    ("I420",  ("FORMAT_I420",  "FOURCC_I420")),
]
UVC_FORMAT_INDEX = 2        # 启动时使用列表里的第 0 个格式（MJPEG）

TARGET_COLOR = 5           # 5=黑色；0=检测表中全部颜色
MIN_AREA = 1500            # 色块最小面积(像素)，小于此不画框
ASPECT_MIN = 0.0           # 色块宽/高比下限（0=不过滤）
ASPECT_MAX = 0.0           # 色块宽/高比上限（0=不过滤）

DISPLAY_MODE = "VIRT"      # "VIRT"/"LCD"/"HDMI"
SHOW_DISPLAY = True        # 是否显示双画面。排查彩屏/卡顿时先设 False：
                           # 若关了就不卡不花，说明问题在显示链路(VIRT 传输)，
                           # 不在摄像头采集/检测
DISPLAY_INTERVAL_FRAMES = 2  # 每 N 帧才显示一次：画面剧变时降低 VIRT 上传压力
PRINT_EVERY_N = 10

# ---- 舵机（手动输入 + 插值缓动）----
SERVO_ENABLE = True
SERVO_PIN = 47             # 排针丝印 12 号脚 = 芯片 GPIO47
SERVO_PWM_CH = 3
SERVO_ANGLE_MIN = 0
SERVO_ANGLE_MAX = 180
SERVO_PULSE_MIN_NS = 500000    # 0.5ms
SERVO_PULSE_MAX_NS = 2500000   # 2.5ms
SERVO_INIT_ANGLE = 90
SERVO_STEP_DEG = 2         # 插值：每步角度
SERVO_STEP_MS = 20         # 插值：步进间隔 ms
# =============================================================================

# LAB 阈值（K230 find_blobs 坐标：L 0~100，a/b -128~127）
# 黑色沿用 gc2093 标定值 (0,15,-10,10,-10,10)；USB 摄像头建议重标。
LAB_PROFILES = {
    5: ("BLACK", (0, 15, -10, 10, -10, 10)),
}

PROFILES = LAB_PROFILES

_servo_current = SERVO_INIT_ANGLE
_servo_target = SERVO_INIT_ANGLE


# -----------------------------------------------------------------------------
# 显示初始化
# -----------------------------------------------------------------------------
def _init_display(w, h):
    if DISPLAY_MODE == "VIRT":
        Display.init(Display.VIRT, width=w, height=h, to_ide=True, fps=60)
        return w, h
    if DISPLAY_MODE == "LCD":
        Display.init(Display.ST7701, width=800, height=480, to_ide=True)
        return 800, 480
    if DISPLAY_MODE == "HDMI":
        Display.init(Display.LT9611, width=1920, height=1080, to_ide=True)
        return 1920, 1080
    raise ValueError("DISPLAY_MODE 必须是 VIRT / LCD / HDMI")


# -----------------------------------------------------------------------------
# UVC 打开（probe -> 列模式 -> 协商 -> start）
# -----------------------------------------------------------------------------
def _format_fourcc(entry):
    """格式条目 -> 该固件可用的 fourcc 常量值；都不存在返回 None。"""
    name, aliases = entry
    for alias in aliases:
        value = getattr(UVC, alias, None)
        if value is not None:
            return value
    return None


def _fourcc_candidates():
    """按 UVC_FORMAT_LIST 顺序收集该固件支持的全部 fourcc 常量。"""
    cands = []
    for entry in UVC_FORMAT_LIST:
        value = _format_fourcc(entry)
        if value is not None and value not in cands:
            cands.append(value)
    return cands


def _mode_fields(mode):
    """uvc_video_mode 对象 -> (w, h, fourcc, fps)，字段名兼容不同版本。"""
    w = getattr(mode, "width", None)
    h = getattr(mode, "height", None)
    fourcc = getattr(mode, "fourcc", None)
    fps = getattr(mode, "fps", None)
    return w, h, fourcc, fps


def _print_format_list():
    for i, entry in enumerate(UVC_FORMAT_LIST):
        mark = "*" if i == UVC_FORMAT_INDEX else " "
        print(" %s[%d] %s" % (mark, i, entry[0]))


def open_uvc():
    """探测并打开 USB 摄像头，返回协商后的 (width, height)。

    UVC.snapshot() 返回的是 py_video_frame_info，检测前必须用 CSC
    硬件通道转成 RGB565 Image（官方 CSC 示例的标准做法）。
    """
    # USB 摄像头枚举可能需要时间：循环探测最多 5 秒
    plugin, devname = UVC.probe()
    wait_ms = 0
    while not plugin and wait_ms < 5000:
        time.sleep_ms(100)
        wait_ms += 100
        plugin, devname = UVC.probe()
    if not plugin:
        raise RuntimeError("未检测到 USB 摄像头（UVC），请检查 USB 连接")
    print("USB 摄像头: %s" % devname)

    modes = UVC.list_video_mode()
    print("摄像头支持的模式:")
    for i, m in enumerate(modes):
        print("  %d: %s" % (i, m))

    # 先按 UVC_FORMAT_INDEX 指定的格式协商；失败再按列表顺序逐个尝试。
    # 每个格式都优先在"配置分辨率"下协商，尽量保证与实际帧尺寸一致。
    selected = None
    preferred = _format_fourcc(UVC_FORMAT_LIST[UVC_FORMAT_INDEX])
    if preferred is not None:
        try:
            target = UVC.video_mode(UVC_WIDTH, UVC_HEIGHT, preferred, UVC_FPS)
            succ, actual = UVC.select_video_mode(target)
            if succ:
                selected = actual
        except BaseException as exc:
            print("首选格式 %s 失败: %s"
                  % (UVC_FORMAT_LIST[UVC_FORMAT_INDEX][0], exc))
    for fourcc in _fourcc_candidates():
        if selected is not None:
            break
        try:
            target = UVC.video_mode(UVC_WIDTH, UVC_HEIGHT, fourcc, UVC_FPS)
            succ, actual = UVC.select_video_mode(target)
            if succ:
                selected = actual
                break
        except BaseException as exc:
            print("模式 %dx%d@%d fourcc=%s 失败: %s"
                  % (UVC_WIDTH, UVC_HEIGHT, UVC_FPS, fourcc, exc))
    if selected is None and modes:
        try:
            succ, actual = UVC.select_video_mode(modes[0])
            if succ:
                selected = actual
        except BaseException as exc:
            print("默认模式选择失败: %s" % exc)
    if selected is None:
        raise RuntimeError("无法与 USB 摄像头协商出可用模式")

    w, h, fourcc, fps = _mode_fields(selected)
    w = w or UVC_WIDTH
    h = h or UVC_HEIGHT
    print("协商模式: %dx%d fourcc=%s fps=%s" % (w, h, fourcc, fps))

    if not UVC.start(cvt=True):
        raise RuntimeError("UVC.start 失败")
    return int(w), int(h)


_fmt_request = None   # 主循环读取的格式切换请求（终端 "fmt N" 写入）


def do_format_switch(index, pic_w, pic_h):
    """切换 USB 图像格式（保持分辨率不变）。返回 (新w, 新h) 或 None。

    在主循环里执行（避免与取帧线程竞争）。失败自动回滚旧格式。
    """
    global UVC_FORMAT_INDEX
    if not 0 <= index < len(UVC_FORMAT_LIST):
        print("格式索引超出范围 0~%d" % (len(UVC_FORMAT_LIST) - 1))
        return None
    new_fourcc = _format_fourcc(UVC_FORMAT_LIST[index])
    if new_fourcc is None:
        print("该固件不支持 %s 的格式常量" % UVC_FORMAT_LIST[index][0])
        return None
    old_fourcc = _format_fourcc(UVC_FORMAT_LIST[UVC_FORMAT_INDEX])
    old_index = UVC_FORMAT_INDEX

    def _rollback():
        try:
            UVC.select_video_mode(
                UVC.video_mode(pic_w, pic_h, old_fourcc, UVC_FPS))
            UVC.start(cvt=True)
            UVC_FORMAT_INDEX = old_index
        except BaseException as exc:
            print("回滚失败: %s" % exc)

    try:
        UVC.stop()
        target = UVC.video_mode(pic_w, pic_h, new_fourcc, UVC_FPS)
        succ, actual = UVC.select_video_mode(target)
        if not succ:
            print("切换到 %s 失败（摄像头可能不支持该格式），回滚"
                  % UVC_FORMAT_LIST[index][0])
            _rollback()
            return None
        w, h, _, _ = _mode_fields(actual)
        w = w or pic_w
        h = h or pic_h
        if (w, h) != (pic_w, pic_h):
            print("该格式只能协商出 %dx%d（当前 %dx%d），为保持画面布局回滚"
                  % (w, h, pic_w, pic_h))
            UVC.stop()
            _rollback()
            return None
        UVC.start(cvt=True)
        UVC_FORMAT_INDEX = index
        print("已切换格式: %s" % UVC_FORMAT_LIST[index][0])
        return (w, h)
    except BaseException as exc:
        print("切换异常: %s，回滚" % exc)
        _rollback()
        return None


# -----------------------------------------------------------------------------
# 舵机（同 color_detect：终端输入 + 插值缓动）
# -----------------------------------------------------------------------------
def init_servo():
    if not SERVO_ENABLE:
        print("舵机已禁用（SERVO_ENABLE=False）")
        return None
    try:
        fpioa = FPIOA()
        fpioa.set_function(SERVO_PIN, getattr(FPIOA, "PWM%d" % SERVO_PWM_CH))
        pwm = PWM(SERVO_PWM_CH)
        pwm.freq(50)
        set_servo_pulse(pwm, SERVO_INIT_ANGLE)
        print("舵机就绪: 排针12(GPIO%d) -> PWM%d  初始角 %d 度"
              % (SERVO_PIN, SERVO_PWM_CH, SERVO_INIT_ANGLE))
        return pwm
    except BaseException as exc:
        print("舵机初始化失败（检测功能不受影响）: %s" % exc)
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


def servo_input_loop():
    global _servo_target, _fmt_request
    print("终端命令：")
    print("  0~180 的整数     -> 舵机缓动到该角度")
    print("  fmt              -> 显示 USB 图像格式列表")
    print("  fmt N            -> 切换到列表第 N 个格式（彩屏闪烁时换着试）")
    while True:
        try:
            line = input()
        except BaseException as exc:
            print("终端输入不可用: %s" % exc)
            break
        if line is None:
            continue
        text = str(line).strip()
        if not text:
            continue
        # ---- 格式切换命令：fmt / fmt N ----
        if text.lower().startswith("fmt"):
            parts = text.split()
            if len(parts) == 1:
                _print_format_list()
            else:
                try:
                    index = int(parts[1])
                except ValueError:
                    print("用法: fmt N（N=0~%d），或 fmt 查看列表"
                          % (len(UVC_FORMAT_LIST) - 1))
                    continue
                _fmt_request = index
                print("已提交格式切换请求 -> %d（主循环执行）" % index)
            continue
        # ---- 舵机角度 ----
        try:
            angle = int(text)
        except (TypeError, ValueError):
            print("无效输入 %r：输入 0~%d 的整数控制舵机，或 fmt N 切换格式"
                  % (text, SERVO_ANGLE_MAX))
            continue
        _servo_target = max(SERVO_ANGLE_MIN, min(SERVO_ANGLE_MAX, angle))
        print("目标 -> %d 度（当前 %d，缓动中...）" % (_servo_target,
                                                    _servo_current))


# -----------------------------------------------------------------------------
# 绘图工具
# -----------------------------------------------------------------------------
def _fill_rect(img, x, y, w, h, color):
    for kwargs in ({"fill": True}, {"thickness": -1}):
        try:
            img.draw_rectangle(x, y, w, h, color=color, thickness=1, **kwargs)
            return
        except Exception:
            continue
    try:
        img.draw_rectangle(x, y, w, h, color=color, thickness=2)
    except Exception:
        pass


def _snapshot_uvc(csc):
    """UVC.snapshot 返回 py_video_frame_info；用 CSC 转成 RGB565 Image。

    丢帧时重试，但限制次数并短暂 sleep：画面剧变时 MJPEG 解码跟不上会连续
    丢帧，若忙等死循环会占满 CPU、进一步加剧卡顿。超过 SNapshot_MAX_RETRIES
    次仍拿不到帧就返回 None（主循环跳过本帧检测），让出时间给解码恢复。
    """
    retries = 0
    while retries < SNAPSHOT_MAX_RETRIES:
        try:
            frame = UVC.snapshot()
        except Exception:
            frame = None
        if frame is not None:
            try:
                img = csc.convert(frame)   # frame_info -> RGB565 Image
            except Exception:
                img = None
            if img is not None:
                return img
        retries += 1
        time.sleep_ms(2)                   # 让出 CPU，等解码/传输恢复
    return None


# -----------------------------------------------------------------------------
# 主流程
# -----------------------------------------------------------------------------
def main():
    global _fmt_request
    servo_pwm = None
    csc = None
    try:
        # 注意顺序约束：Display.init 必须在 MediaManager.init 之前。
        # 显示缓冲先按配置尺寸建；open_uvc() 会优先协商出与配置相同的尺寸。
        Display.init(Display.VIRT, width=UVC_WIDTH * 2, height=UVC_HEIGHT,
                     to_ide=True, fps=60)
        MediaManager.init()

        pic_w, pic_h = open_uvc()

        # CSC 转换通道按"实际帧尺寸"创建：max 尺寸小于实际帧会导致
        # 转换错位 -> 彩屏，这是花屏的常见根因之一。
        csc = CSC(CSC.PIXEL_FORMAT_RGB_565, max_width=pic_w,
                  max_height=pic_h, buf_num=3)

        # 双画面并排：画布 = 两个原尺寸画面（按实际协商尺寸）
        canvas_w = pic_w * 2
        canvas_h = pic_h
        if (pic_w, pic_h) != (UVC_WIDTH, UVC_HEIGHT):
            print("警告: 实际帧 %dx%d 与配置不同，显示可能错位；"
                  "建议把 UVC_WIDTH/HEIGHT 改成 %d/%d 后重跑"
                  % (pic_w, pic_h, pic_w, pic_h))

        servo_pwm = init_servo()
        if servo_pwm is not None:
            thread.start_new_thread(servo_smooth_loop, (servo_pwm,))
            thread.start_new_thread(servo_input_loop, ())

        canvas = image.Image(canvas_w, canvas_h, image.RGB565)
        fps = time.clock()
        frame_count = 0
        print("== K230 USB 摄像头 LAB 检测 ==")
        print("视频 %dx%d  目标色=%s  最小面积=%d"
              % (pic_w, pic_h,
                 "全部" if TARGET_COLOR == 0 else
                 PROFILES.get(TARGET_COLOR, ("?",))[0], MIN_AREA))
        print("左半=掩膜，右半=画框（各 %dx%d 原尺寸）" % (pic_w, pic_h))

        while True:
            os.exitpoint()
            fps.tick()
            frame_count += 1

            # ---- 格式切换请求（终端输入 "fmt N"）在主循环里执行 ----
            if _fmt_request is not None:
                request = _fmt_request
                _fmt_request = None
                result = do_format_switch(request, pic_w, pic_h)
                if result is not None:
                    pic_w, pic_h = result
                    print("当前格式: %s  %dx%d"
                          % (UVC_FORMAT_LIST[UVC_FORMAT_INDEX][0],
                             pic_w, pic_h))

            img = _snapshot_uvc(csc)
            if img is None:
                # 连续丢帧（画面剧变/解码跟不上）：跳过本帧检测，
                # 不忙等、不显示坏帧，让解码和传输自行恢复
                continue

            report = []
            mask_rects = []

            for color_id, entry in PROFILES.items():
                if TARGET_COLOR and color_id != TARGET_COLOR:
                    continue
                name, ranges = entry
                th = [list(ranges)]
                blobs = img.find_blobs(th, area_threshold=MIN_AREA,
                                       pixels_threshold=MIN_AREA,
                                       merge=True)
                sizes = []
                for blob in blobs:
                    aspect = float(blob[2]) / max(1, blob[3])
                    if ASPECT_MIN and aspect < ASPECT_MIN:
                        continue
                    if ASPECT_MAX and aspect > ASPECT_MAX:
                        continue
                    if SHOW_DISPLAY:
                        img.draw_rectangle(blob[0], blob[1], blob[2], blob[3],
                                           color=(0, 255, 0), thickness=3)
                        img.draw_cross(blob[0] + blob[2] // 2,
                                       blob[1] + blob[3] // 2,
                                       color=(0, 255, 0), size=8, thickness=2)
                        img.draw_string_advanced(blob[0],
                                                 max(0, blob[1] - 24),
                                                 24, name, color=(255, 255, 0))
                        size_text = "W=%d H=%d A=%.2f" % (blob[2], blob[3],
                                                          aspect)
                        text_y = min(pic_h - 26, blob[1] + blob[3] + 4)
                        img.draw_string_advanced(blob[0], text_y, 20,
                                                 size_text,
                                                 color=(0, 255, 255))
                    mask_rects.append((blob[0], blob[1], blob[2], blob[3]))
                    sizes.append((blob[2], blob[3], aspect))
                sizes.sort(key=lambda s: s[0] * s[1], reverse=True)
                if sizes:
                    report.append("%s:%d W=%d H=%d A=%.2f"
                                  % (name, len(sizes), sizes[0][0],
                                     sizes[0][1], sizes[0][2]))
                else:
                    report.append("%s:0" % name)

            # ---- 分屏合成 + 显示（节流：DISPLAY_INTERVAL_FRAMES 帧一次）----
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
                    except Exception as exc:
                        print("binary 掩膜失败，退化为矩形近似: %s" % exc)
                        mask_img = None

                    if mask_img is not None:
                        canvas.draw_image(mask_img, 0, 0, alpha=256)
                    else:
                        for (bx, by, bw, bh) in mask_rects:
                            _fill_rect(canvas, bx, by, bw, bh, (255, 255, 255))

                    canvas.draw_image(img, pic_w, 0, alpha=256)

                    canvas.draw_string_advanced(8, 8, 24, "MASK",
                                                color=(255, 255, 255))
                    canvas.draw_string_advanced(pic_w + 8, 8, 24, "BOX",
                                                color=(255, 255, 255))
                    info = " ".join(report) if report else "NO COLOR"
                    canvas.draw_string_advanced(8, 40, 24, info,
                                                color=(0, 255, 255))
                    canvas.draw_string_advanced(8, 72, 20,
                                                "FPS %.1f" % fps.fps(),
                                                color=(255, 255, 0))
                    if SERVO_ENABLE:
                        canvas.draw_string_advanced(8, 100, 20,
                                                    "SERVO %d deg"
                                                    % _servo_current,
                                                    color=(255, 128, 0))

                    Display.show_image(canvas, 0, 0)
                except Exception as exc:
                    print("分屏合成失败: %s" % exc)

            # 及时回收每帧临时图像，避免 MMZ 内存耗尽（也是花屏诱因之一）
            del img
            if frame_count % 60 == 0:
                gc.collect()

            if PRINT_EVERY_N <= 1 or frame_count % PRINT_EVERY_N == 0:
                print("[USB-LAB] %s  fps=%.1f"
                      % (" ".join(report) if report else "NO COLOR",
                         fps.fps()))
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
            Display.deinit()
        except Exception:
            pass
        if csc is not None:
            try:
                csc.destroy()      # 释放 CSC 硬件通道
            except Exception:
                pass
        try:
            UVC.stop()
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
