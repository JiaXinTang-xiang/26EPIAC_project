"""K230 二维码识别测试（立创·庐山派 K230 CanMV）。

用法：CanMV IDE K230 打开本文件直接运行。默认用 VIRT 虚拟显示器，
      画面通过 IDE 的"帧缓冲区"显示，不需要外接屏幕；也可改 DISPLAY_MODE
      使用 3.1 寸屏(LCD)或 HDMI。

识别：img.find_qrcodes()，对每个二维码画红色矩形框 + 打印 payload 到终端。
退出：IDE 停止按钮（依赖 os.exitpoint）。

API 均按庐山派官方文档（wiki.lckfb.com）编写：
  - Sensor(id=2) 默认 CSI2；set_framesize/set_pixformat 都要带 chn=CAM_CHN_ID_0
  - Display.init(...) 必须在 MediaManager.init() 之前
  - sensor.run() 必须在 MediaManager.init() 之后
  - 清理顺序：sensor.stop() -> Display.deinit() -> sleep -> MediaManager.deinit()
"""
import os
import time

from media.sensor import *
from media.display import *
from media.media import *

# =============================================================================
# 测试配置
# =============================================================================
SENSOR_ID = 2               # 庐山派默认摄像头 CSI2
PICTURE_WIDTH = 640
PICTURE_HEIGHT = 480
PIXFORMAT = Sensor.RGB565   # 二维码识别推荐 RGB565；灰度图 Sensor.GRAYSCALE 也可
DISPLAY_MODE = "VIRT"       # "VIRT"=IDE帧缓冲区  "LCD"=3.1寸屏  "HDMI"=HDMI屏
SHOW_FPS = True
# =============================================================================

sensor = None
DISPLAY_WIDTH = PICTURE_WIDTH
DISPLAY_HEIGHT = PICTURE_HEIGHT


def _init_display():
    global DISPLAY_WIDTH, DISPLAY_HEIGHT
    if DISPLAY_MODE == "VIRT":
        # 虚拟显示器：只在 IDE 帧缓冲区显示，不要求接屏。
        # 直接用 sensor 的实际输出尺寸（set_framesize 会自动把宽对齐到 16）。
        # 注意：必须带 to_ide=True，画面才会送到 IDE 帧缓冲区。
        DISPLAY_WIDTH = sensor.width()
        DISPLAY_HEIGHT = sensor.height()
        Display.init(Display.VIRT, width=DISPLAY_WIDTH,
                     height=DISPLAY_HEIGHT, to_ide=True, fps=60)
    elif DISPLAY_MODE == "LCD":
        DISPLAY_WIDTH, DISPLAY_HEIGHT = 800, 480
        Display.init(Display.ST7701, width=DISPLAY_WIDTH,
                     height=DISPLAY_HEIGHT, to_ide=True)
    elif DISPLAY_MODE == "HDMI":
        DISPLAY_WIDTH, DISPLAY_HEIGHT = 1920, 1080
        Display.init(Display.LT9611, width=DISPLAY_WIDTH,
                     height=DISPLAY_HEIGHT, to_ide=True)
    else:
        raise ValueError("DISPLAY_MODE 必须是 VIRT / LCD / HDMI")


def main():
    global sensor
    try:
        # 探测提示必须是 gc2093 模式表里真实存在的模式：1280x960@90。
        # 640x480 的任何帧率都不在模式表里（会报 "Can not found sensor"），
        # 输出尺寸在 set_framesize 里再降到 PICTURE_WIDTH/HEIGHT。
        sensor = Sensor(id=SENSOR_ID, width=1280, height=960, fps=90)
        sensor.reset()
        sensor.set_framesize(width=PICTURE_WIDTH, height=PICTURE_HEIGHT,
                             chn=CAM_CHN_ID_0)
        sensor.set_pixformat(PIXFORMAT, chn=CAM_CHN_ID_0)

        _init_display()
        MediaManager.init()
        sensor.run()

        fps = time.clock()
        print("== K230 二维码识别 ==")
        print("分辨率 %dx%d  显示=%s  把二维码正对镜头，IDE 停止退出"
              % (PICTURE_WIDTH, PICTURE_HEIGHT, DISPLAY_MODE))
        print("若 IDE 里没画面：请在 CanMV IDE K230 打开“帧缓冲区”窗口（菜单-工具-机器视觉）")

        while True:
            os.exitpoint()
            fps.tick()
            img = sensor.snapshot(chn=CAM_CHN_ID_0)

            codes = img.find_qrcodes()
            for code in codes:
                rect = code.rect()
                img.draw_rectangle([v for v in rect], color=(255, 0, 0),
                                   thickness=3)
                payload = code.payload() or ""
                img.draw_string_advanced(rect[0], max(0, rect[1] - 24), 24,
                                         payload, color=(0, 255, 0))
                print("QR payload=%r rect=(%d,%d,%d,%d)"
                      % (payload, rect[0], rect[1], rect[2], rect[3]))

            if SHOW_FPS:
                img.draw_string_advanced(8, 8, 24, "FPS %.1f" % fps.fps(),
                                         color=(255, 255, 0))

            Display.show_image(img,
                               x=int((DISPLAY_WIDTH - PICTURE_WIDTH) / 2),
                               y=int((DISPLAY_HEIGHT - PICTURE_HEIGHT) / 2))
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
