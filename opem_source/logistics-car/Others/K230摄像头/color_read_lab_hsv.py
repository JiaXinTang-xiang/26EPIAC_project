"""K230 颜色空间取值程序（立创·庐山派 K230 CanMV）—— LAB 与 HSV 双读数。

用途：把目标颜色的物料放到镜头正前方、充满画面中心的采样框，实时显示该区域的
      LAB 与 HSV 数值，用来标定 color_detect_lab_hsv.py 里的检测阈值。

数据来源：
  LAB：直接用 CanMV 内置的 img.get_statistics(roi=...) 统计，输出中值与 min/max
       —— 和 img.find_blobs() 的 LAB 阈值是同一套坐标系（L 0~100，a/b -128~127）。
  HSV：get_statistics 不提供 HSV，这里从中心采样框逐像素 get_pixel（返回 RGB888
       元组）自己换算。为了不拖慢帧率，采样框别开太大、SAMPLE_STEP 调大即可。

注意：K230 的 get_pixel() 对 RGB565 图像返回的是 RGB888 元组 (r, g, b)，
      不是 LAB/HSV，所以 HSV 是纯 Python 换算出来的。

屏幕显示：中心采样框 + 十字 + LAB 中值/范围 + HSV 中值/范围。
终端：每 PRINT_EVERY_N 帧打印一次。退出：IDE 停止按钮。
"""
import os
import time

from media.sensor import *
from media.display import *
from media.media import *

# =============================================================================
# 测试配置
# =============================================================================
COLOR_NAME = "TARGET"       # 只是屏幕标签，可改成 "RED"/"YELLOW" 等
ROI_SIZE = 40               # 中心采样框边长(像素)
SAMPLE_STEP = 2             # HSV 采样的步长：2=每2个像素取一个（越大越快）
SHOW_LAB = True             # 屏幕显示 LAB 读数
SHOW_HSV = True             # 屏幕显示 HSV 读数
PRINT_EVERY_N = 10          # 每多少帧往终端打印一次
SENSOR_ID = 2
PICTURE_WIDTH = 640
PICTURE_HEIGHT = 480
PIXFORMAT = Sensor.RGB565   # get_statistics 需要彩色图
DISPLAY_MODE = "VIRT"       # "VIRT"/"LCD"/"HDMI"
# =============================================================================

sensor = None


def _rgb_to_hsv(r, g, b):
    """RGB888 (0~255) -> HSV。返回 (h 0~179, s 0~255, v 0~255)。"""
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


def _median(values):
    if not values:
        return 0
    ordered = sorted(values)
    return ordered[len(ordered) // 2]


def _init_display(w, h):
    if DISPLAY_MODE == "VIRT":
        # 直接用 sensor 实际输出尺寸（set_framesize 会自动把宽对齐到 16）
        # to_ide=True 必须带，画面才会进 IDE 帧缓冲区
        dw, dh = sensor.width(), sensor.height()
        Display.init(Display.VIRT, width=dw, height=dh, to_ide=True, fps=60)
        return dw, dh
    if DISPLAY_MODE == "LCD":
        Display.init(Display.ST7701, width=800, height=480, to_ide=True)
        return 800, 480
    if DISPLAY_MODE == "HDMI":
        Display.init(Display.LT9611, width=1920, height=1080, to_ide=True)
        return 1920, 1080
    raise ValueError("DISPLAY_MODE 必须是 VIRT / LCD / HDMI")


def main():
    global sensor
    try:
        # 探测提示必须用 gc2093 模式表里真实存在的模式：1280x960@90。
        # 640x480 的任何帧率都不在模式表里（会报 Can not found sensor），
        # 输出尺寸在 set_framesize 里再降到 PICTURE_WIDTH/HEIGHT。
        sensor = Sensor(id=SENSOR_ID, width=1280, height=960, fps=90)
        sensor.reset()
        sensor.set_framesize(width=PICTURE_WIDTH, height=PICTURE_HEIGHT,
                             chn=CAM_CHN_ID_0)
        sensor.set_pixformat(PIXFORMAT, chn=CAM_CHN_ID_0)

        disp_w, disp_h = _init_display(PICTURE_WIDTH, PICTURE_HEIGHT)
        MediaManager.init()
        sensor.run()
        # 采样框（画面中心）
        cx, cy = PICTURE_WIDTH // 2, PICTURE_HEIGHT // 2
        half = ROI_SIZE // 2
        x1, y1 = cx - half, cy - half
        x2, y2 = cx + half, cy + half

        fps = time.clock()
        frame_count = 0
        print("== K230 颜色空间取值 ==")
        print("颜色=%s  采样框 %dx%d @中心  把物料对准中心框，IDE 停止退出"
              % (COLOR_NAME, ROI_SIZE, ROI_SIZE))
        print("若 IDE 里没画面：请在 CanMV IDE K230 打开“帧缓冲区”窗口（菜单-工具-机器视觉）")

        while True:
            os.exitpoint()
            fps.tick()
            frame_count += 1
            img = sensor.snapshot(chn=CAM_CHN_ID_0)

            # ---- LAB 统计（CanMV 内置，与 find_blobs 同坐标系）----
            lab = img.get_statistics(roi=(x1, y1, ROI_SIZE, ROI_SIZE))
            l_med = int(lab.l_median())
            a_med = int(lab.a_median())
            b_med = int(lab.b_median())
            l_lo, l_hi = int(lab.l_min()), int(lab.l_max())
            a_lo, a_hi = int(lab.a_min()), int(lab.a_max())
            b_lo, b_hi = int(lab.b_min()), int(lab.b_max())

            # ---- HSV 换算（采样框内逐像素）----
            h_list, s_list, v_list = [], [], []
            for yy in range(y1, y2, SAMPLE_STEP):
                for xx in range(x1, x2, SAMPLE_STEP):
                    r, g, b = img.get_pixel(xx, yy)
                    h, s, v = _rgb_to_hsv(r, g, b)
                    h_list.append(h)
                    s_list.append(s)
                    v_list.append(v)
            h_med = _median(h_list)
            s_med = _median(s_list)
            v_med = _median(v_list)

            # ---- 画面叠加 ----
            img.draw_rectangle(x1, y1, ROI_SIZE, ROI_SIZE,
                               color=(0, 255, 0), thickness=2)
            img.draw_cross(cx, cy, color=(0, 255, 0), size=8, thickness=1)
            line_y = 8
            img.draw_string_advanced(8, line_y, 24, COLOR_NAME,
                                     color=(255, 255, 255))
            line_y += 30
            if SHOW_LAB:
                img.draw_string_advanced(
                    8, line_y, 22,
                    "LAB med %d %d %d  [%d..%d %d..%d %d..%d]"
                    % (l_med, a_med, b_med, l_lo, l_hi, a_lo, a_hi, b_lo, b_hi),
                    color=(0, 255, 255))
                line_y += 28
            if SHOW_HSV:
                img.draw_string_advanced(
                    8, line_y, 22,
                    "HSV med %d %d %d" % (h_med, s_med, v_med),
                    color=(0, 200, 255))
                line_y += 28
            img.draw_string_advanced(8, line_y, 20,
                                     "FPS %.1f" % fps.fps(),
                                     color=(255, 255, 0))

            Display.show_image(img,
                               x=int((disp_w - PICTURE_WIDTH) / 2),
                               y=int((disp_h - PICTURE_HEIGHT) / 2))

            if PRINT_EVERY_N <= 1 or frame_count % PRINT_EVERY_N == 0:
                print("LAB med %d %d %d  range L[%d..%d] A[%d..%d] B[%d..%d]"
                      " | HSV med %d %d %d"
                      % (l_med, a_med, b_med, l_lo, l_hi, a_lo, a_hi, b_lo, b_hi,
                         h_med, s_med, v_med))
    except KeyboardInterrupt:
        print("用户停止")
    except BaseException as exc:
        print("异常: %s" % exc)
    finally:
        if isinstance(sensor, Sensor):
            sensor.stop()
        Display.deinit()
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        MediaManager.deinit()


if __name__ == "__main__":
    main()
