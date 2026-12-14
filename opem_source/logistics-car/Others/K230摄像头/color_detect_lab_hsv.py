"""K230 颜色检测（立创·庐山派 K230 CanMV）—— 掩膜 + 矩形框双画面。

显示：左右并排两张 640x480 原尺寸画面（总画布 1280x480，不缩小）。
  左半 = 掩膜画面：命中目标颜色阈值的像素为白色，其余为黑
  右半 = 画框画面：原始画面上画外接矩形框 + 中心点 + 色名

颜色表只放"实测标定过"的颜色：目前只有黑色。
  新颜色标定流程：跑 color_read_lab_hsv.py 读数值 -> 在 LAB_PROFILES / HSV_PROFILES
  里新增一行 -> 把 TARGET_COLOR 改成对应编号（或 0=检测表中全部颜色）。

两套颜色空间：
  COLOR_SPACE = "lab"  画框走 img.find_blobs()（C 实现，快）。
                       掩膜优先走 img.binary()（像素级），失败自动退化
                       为"命中矩形填白"近似掩膜。
  COLOR_SPACE = "hsv"  get_pixel() 逐像素换算 HSV（纯 Python，慢）。

TARGET_COLOR：0=检测表中全部颜色；非 0=只检测该编号颜色。
诊断：分屏任何一步失败都会打印原因，并回退到单画面，不会整个退出。

舵机：排针丝印 12 号脚（= 芯片 GPIO47）复用为 PWM3 输出 50Hz 舵机信号。
      终端输入 0~180 的整数并回车，实时调整舵机角度（FS-K08，0.5~2.5ms）。
      注意：舵机供电建议外接 5V 并与板子共地，仅信号线接排针 12。
"""
import os
import time

try:
    import _thread as thread
except ImportError:
    import thread

from machine import PWM, FPIOA

from media.sensor import *
from media.display import *
from media.media import *

import image

# =============================================================================
# 测试配置
# =============================================================================
COLOR_SPACE = "lab"         # "lab" 或 "hsv"
TARGET_COLOR = 5            # 5=黑色；0=检测表中全部颜色
MIN_AREA = 1500             # 色块最小面积(像素)，小于此不画框
ASPECT_MIN = 0.0            # 色块宽/高比下限（0=不过滤）。黑色圆柱可填实测值，
ASPECT_MAX = 0.0            #   例如立着的圆柱 0.2~0.8，横着的 1.0~4.0
HSV_SAMPLE_STEP = 4         # HSV 模式的降采样步长（越大越快，矩形框越粗糙）
SENSOR_ID = 2
PICTURE_WIDTH = 640
PICTURE_HEIGHT = 480
PIXFORMAT = Sensor.RGB565   # find_blobs 需要 RGB565
DISPLAY_MODE = "VIRT"       # "VIRT"/"LCD"/"HDMI"
PRINT_EVERY_N = 10
# ---- 舵机（手动控制）----
SERVO_ENABLE = True         # True=启用舵机；False=只用检测不接舵机
SERVO_PIN = 47              # 排针丝印 12 号脚 = 芯片 GPIO47（官方舵机推荐脚）
SERVO_PWM_CH = 3            # GPIO47 可复用的 PWM 通道
SERVO_ANGLE_MIN = 0         # 舵机行程下限（度）
SERVO_ANGLE_MAX = 180       # 舵机行程上限（度）
SERVO_PULSE_MIN_NS = 500000     # 0.5ms -> SERVO_ANGLE_MIN
SERVO_PULSE_MAX_NS = 2500000    # 2.5ms -> SERVO_ANGLE_MAX
SERVO_INIT_ANGLE = 90       # 上电初始角度
SERVO_STEP_DEG = 2          # 插值：每步转动角度（越大越快）
SERVO_STEP_MS = 20          # 插值：每步间隔毫秒（越小越快）
# =============================================================================

# LAB 阈值（K230 find_blobs 坐标：L 0~100，a/b -128~127）
# 黑色 = 主程序 OpenCV LAB 表 (0,118,118)~(38,138,138) 的等价换算
#   => L 0~15，a -10~10，b -10~10。只有实测过的颜色才放进来。
LAB_PROFILES = {
    5: ("BLACK", (0, 15, -10, 10, -10, 10)),
}

# HSV 阈值（H 0~179, S 0~255, V 0~255）。黑色靠 V<=25，H/S 在暗处不可信。
HSV_PROFILES = {
    5: ("BLACK", ((0, 179, 0, 255, 0, 25),)),
}

PROFILES = LAB_PROFILES if COLOR_SPACE == "lab" else HSV_PROFILES

sensor = None


def _rgb_to_hsv(r, g, b):
    r = r / 255.0
    g = g / 255.0
    b = b / 255.0
    max_c = max(r, g, b)
    min_c = min(r, g, b)
    diff = max_c - min_c
    if diff == 0:
        h = 0
    elif max_c == r:
        h = 60.0 * (((g - b) / diff) % 6.0)
    elif max_c == g:
        h = 60.0 * (((b - r) / diff) + 2.0)
    else:
        h = 60.0 * (((r - g) / diff) + 4.0)
    s = 0.0 if max_c == 0 else diff / max_c
    return int(round(h / 2.0)), int(round(s * 255.0)), int(round(max_c * 255.0))


def _hsv_ranges_hit(h, s, v, ranges):
    for lo_h, hi_h, lo_s, hi_s, lo_v, hi_v in ranges:
        if lo_h <= h <= hi_h and lo_s <= s <= hi_s and lo_v <= v <= hi_v:
            return True
    return False


def _fill_rect(img, x, y, w, h, color):
    """画实心矩形。不同固件支持 fill 或 thickness=-1，逐个尝试，都能描边兜底。"""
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


def _init_display(w, h):
    if DISPLAY_MODE == "VIRT":
        # to_ide=True 必须带，画面才会进 IDE 帧缓冲区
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
# 舵机（排针12 = GPIO47 -> PWM3，50Hz，手动终端输入角度 + 插值缓动）
# -----------------------------------------------------------------------------
_servo_current = SERVO_INIT_ANGLE   # 当前实际角度（主循环显示用）
_servo_target = SERVO_INIT_ANGLE    # 目标角度（终端输入更新，插值线程逼近）


def init_servo():
    """FPIOA 复用 + PWM 初始化，返回 PWM 对象；SERVO_ENABLE=False 返回 None。"""
    if not SERVO_ENABLE:
        print("舵机已禁用（SERVO_ENABLE=False）")
        return None
    try:
        fpioa = FPIOA()
        fpioa.set_function(SERVO_PIN, getattr(FPIOA, "PWM%d" % SERVO_PWM_CH))
        pwm = PWM(SERVO_PWM_CH)
        pwm.freq(50)                     # 舵机标准 50Hz
        set_servo_pulse(pwm, SERVO_INIT_ANGLE)
        print("舵机就绪: 排针12(GPIO%d) -> PWM%d  初始角 %d 度"
              % (SERVO_PIN, SERVO_PWM_CH, SERVO_INIT_ANGLE))
        return pwm
    except BaseException as exc:
        print("舵机初始化失败（检测功能不受影响）: %s" % exc)
        return None


def set_servo_pulse(pwm, angle):
    """直接输出角度对应脉宽（不做插值）；限幅到 SERVO_ANGLE_MIN~MAX。"""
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
    """后台插值线程：每 SERVO_STEP_MS 把当前角度向目标推进一小步。

    缓动使舵机电流变化平缓，避免瞬间大电流拉低 5V 电源、
    干扰同一电源轨上的摄像头（QR/颜色识别掉线）。
    """
    while True:
        diff = _servo_target - _servo_current
        if diff != 0:
            step = (SERVO_STEP_DEG if abs(diff) > SERVO_STEP_DEG
                    else abs(diff))
            set_servo_pulse(pwm, _servo_current + (step if diff > 0 else -step))
        time.sleep_ms(SERVO_STEP_MS)


def servo_input_loop():
    """后台线程：阻塞读终端输入，只更新目标角度（由插值线程缓慢逼近）。"""
    print("舵机控制：终端输入 0~180 整数并回车，舵机缓动到该角度"
          "（每 %dms 步进 %d 度）" % (SERVO_STEP_MS, SERVO_STEP_DEG))
    global _servo_target
    while True:
        try:
            line = input()
        except BaseException as exc:
            print("终端输入不可用: %s" % exc)
            break
        if line is None:
            continue
        try:
            angle = int(str(line).strip())
        except (TypeError, ValueError):
            print("无效输入 %r，请输入 0~%d 的整数"
                  % (line, SERVO_ANGLE_MAX))
            continue
        _servo_target = max(SERVO_ANGLE_MIN, min(SERVO_ANGLE_MAX, angle))
        print("目标 -> %d 度（当前 %d，缓动中...）" % (_servo_target,
                                                    _servo_current))


def main():
    global sensor
    servo_pwm = None
    try:
        # 探测提示必须用 gc2093 模式表里真实存在的模式：1280x960@90。
        # 640x480 的任何帧率都不在模式表里（会报 Can not found sensor），
        # 输出尺寸在 set_framesize 里再降到 PICTURE_WIDTH/HEIGHT。
        sensor = Sensor(id=SENSOR_ID, width=1280, height=960, fps=90)
        sensor.reset()
        sensor.set_framesize(width=PICTURE_WIDTH, height=PICTURE_HEIGHT,
                             chn=CAM_CHN_ID_0)
        sensor.set_pixformat(PIXFORMAT, chn=CAM_CHN_ID_0)

        # 双画面并排：画布 = 两个原尺寸画面，不缩小
        canvas_w = PICTURE_WIDTH * 2
        canvas_h = PICTURE_HEIGHT
        disp_w, disp_h = _init_display(canvas_w, canvas_h)
        MediaManager.init()
        sensor.run()

        # 舵机初始化 + 后台线程（输入线程更新目标角，插值线程缓动逼近）
        servo_pwm = init_servo()
        if servo_pwm is not None:
            thread.start_new_thread(servo_smooth_loop, (servo_pwm,))
            thread.start_new_thread(servo_input_loop, ())

        fps = time.clock()
        frame_count = 0
        canvas = image.Image(canvas_w, canvas_h, image.RGB565)
        print("== K230 颜色检测（掩膜 + 矩形框双画面）==")
        print("颜色空间=%s  目标色=%s  最小面积=%d" %
              (COLOR_SPACE.upper(),
               "全部" if TARGET_COLOR == 0 else
               PROFILES.get(TARGET_COLOR, ("?",))[0], MIN_AREA))
        print("左半=掩膜画面，右半=画框画面（各 %dx%d 原尺寸）"
              % (PICTURE_WIDTH, PICTURE_HEIGHT))

        while True:
            os.exitpoint()
            fps.tick()
            frame_count += 1
            img = sensor.snapshot(chn=CAM_CHN_ID_0)

            report = []
            mask_rects = []        # (x, y, w, h)：命中区域（近似掩膜用）

            for color_id, entry in PROFILES.items():
                # TARGET_COLOR=0 时此条件为假 -> 检测表中全部颜色
                if TARGET_COLOR and color_id != TARGET_COLOR:
                    continue
                name, ranges = entry

                if COLOR_SPACE == "lab":
                    th = [list(ranges)]
                    blobs = img.find_blobs(th, area_threshold=MIN_AREA,
                                           pixels_threshold=MIN_AREA,
                                           merge=True)
                    sizes = []   # (w, h, aspect)，按面积从大到小
                    for blob in blobs:
                        # 宽高比过滤：排除形状不对的杂斑（圆柱可用）
                        aspect = float(blob[2]) / max(1, blob[3])
                        if ASPECT_MIN and aspect < ASPECT_MIN:
                            continue
                        if ASPECT_MAX and aspect > ASPECT_MAX:
                            continue
                        img.draw_rectangle(blob[0], blob[1], blob[2], blob[3],
                                           color=(0, 255, 0), thickness=3)
                        # 中心点用外接矩形的几何中心（圆柱对称，比像素质心稳）
                        img.draw_cross(blob[0] + blob[2] // 2,
                                       blob[1] + blob[3] // 2,
                                       color=(0, 255, 0), size=8, thickness=2)
                        img.draw_string_advanced(blob[0], max(0, blob[1] - 24),
                                                 24, name, color=(255, 255, 0))
                        # 尺寸：宽 W、高 H（像素）、宽高比 A=W/H，画在框下方
                        size_text = "W=%d H=%d A=%.2f" % (blob[2], blob[3],
                                                          aspect)
                        text_y = min(PICTURE_HEIGHT - 26, blob[1] + blob[3] + 4)
                        img.draw_string_advanced(blob[0], text_y, 20,
                                                 size_text, color=(0, 255, 255))
                        mask_rects.append((blob[0], blob[1], blob[2], blob[3]))
                        sizes.append((blob[2], blob[3], aspect))
                    sizes.sort(key=lambda s: s[0] * s[1], reverse=True)
                    if sizes:
                        report.append("%s:%d W=%d H=%d A=%.2f"
                                      % (name, len(sizes), sizes[0][0],
                                         sizes[0][1], sizes[0][2]))
                    else:
                        report.append("%s:0" % name)
                else:
                    boxes = []
                    for yy in range(0, PICTURE_HEIGHT, HSV_SAMPLE_STEP):
                        for xx in range(0, PICTURE_WIDTH, HSV_SAMPLE_STEP):
                            r, g, b = img.get_pixel(xx, yy)
                            h, s, v = _rgb_to_hsv(r, g, b)
                            if _hsv_ranges_hit(h, s, v, ranges):
                                boxes.append((xx, yy))
                    if boxes:
                        min_x = min(p[0] for p in boxes)
                        max_x = max(p[0] for p in boxes)
                        min_y = min(p[1] for p in boxes)
                        max_y = max(p[1] for p in boxes)
                        w = max_x - min_x + 1
                        h = max_y - min_y + 1
                        if w * h >= MIN_AREA:
                            aspect = float(w) / max(1, h)
                            if ASPECT_MIN and aspect < ASPECT_MIN:
                                report.append("%s:0" % name)
                                continue
                            if ASPECT_MAX and aspect > ASPECT_MAX:
                                report.append("%s:0" % name)
                                continue
                            img.draw_rectangle(min_x, min_y, w, h,
                                               color=(0, 255, 0), thickness=3)
                            img.draw_cross((min_x + max_x) // 2,
                                           (min_y + max_y) // 2,
                                           color=(0, 255, 0), size=8, thickness=2)
                            img.draw_string_advanced(min_x, max(0, min_y - 24),
                                                     24, name,
                                                     color=(255, 255, 0))
                            # 尺寸：宽 W、高 H（像素）、宽高比 A=W/H
                            size_text = "W=%d H=%d A=%.2f" % (w, h, aspect)
                            text_y = min(PICTURE_HEIGHT - 26, max_y + 4)
                            img.draw_string_advanced(min_x, text_y, 20,
                                                     size_text,
                                                     color=(0, 255, 255))
                            mask_rects.append((min_x, min_y, w, h))
                            report.append("%s:1 W=%d H=%d A=%.2f"
                                          % (name, w, h, aspect))
                        else:
                            report.append("%s:0" % name)
                    else:
                        report.append("%s:0" % name)

            # ---- 分屏合成：左=掩膜(原尺寸)，右=画框(原尺寸) ----
            try:
                canvas.clear()

                # 左半：掩膜。优先像素级 binary()，失败退化为矩形填白
                mask_img = None
                if COLOR_SPACE == "lab":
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

                # 右半：画框后的原图（原尺寸，不缩放）
                canvas.draw_image(img, PICTURE_WIDTH, 0, alpha=256)

                # 文字
                canvas.draw_string_advanced(8, 8, 24, "MASK",
                                            color=(255, 255, 255))
                canvas.draw_string_advanced(PICTURE_WIDTH + 8, 8, 24, "BOX",
                                            color=(255, 255, 255))
                info = " ".join(report) if report else "NO COLOR"
                canvas.draw_string_advanced(8, 40, 24, info,
                                            color=(0, 255, 255))
                canvas.draw_string_advanced(8, 72, 20,
                                            "%s FPS %.1f"
                                            % (COLOR_SPACE.upper(), fps.fps()),
                                            color=(255, 255, 0))
                if SERVO_ENABLE:
                    canvas.draw_string_advanced(8, 100, 20,
                                                "SERVO %d deg"
                                                % _servo_current,
                                                color=(255, 128, 0))

                Display.show_image(canvas,
                                   x=int((disp_w - canvas_w) / 2),
                                   y=int((disp_h - canvas_h) / 2))
            except Exception as exc:
                # 分屏任何一步失败都不退出，回退到单画面
                print("分屏合成失败，回退单画面: %s" % exc)
                info = " ".join(report) if report else "NO COLOR"
                img.draw_string_advanced(8, 8, 24, info, color=(0, 255, 255))
                Display.show_image(img,
                                   x=int((disp_w - PICTURE_WIDTH) / 2),
                                   y=int((disp_h - PICTURE_HEIGHT) / 2))

            if PRINT_EVERY_N <= 1 or frame_count % PRINT_EVERY_N == 0:
                print("[%s] %s  fps=%.1f"
                      % (COLOR_SPACE.upper(),
                         " ".join(report) if report else "NO COLOR",
                         fps.fps()))
    except KeyboardInterrupt:
        print("用户停止")
    except BaseException as exc:
        print("异常: %s" % exc)
    finally:
        if servo_pwm is not None:
            try:
                servo_pwm.deinit()      # 释放 PWM，舵机卸力
            except Exception:
                pass
        if isinstance(sensor, Sensor):
            sensor.stop()
        try:
            Display.deinit()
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
