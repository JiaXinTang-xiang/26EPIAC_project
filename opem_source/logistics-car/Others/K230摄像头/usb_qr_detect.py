"""K230 USB 摄像头 QR 识别（立创·庐山派）—— 加固版。

与 usb_lab_detect.py 同一套 USB 取帧与加固策略：
  - UVC 采集 -> CSC 转 RGB565 -> img.find_qrcodes()
  - 丢帧限次重试 + 短 sleep（画面剧变时不忙等、不显示坏帧）
  - SHOW_DISPLAY 开关：False=纯识别只打印（排查显示链路问题后推荐），
    True=VIRT 预览（每 DISPLAY_INTERVAL_FRAMES 帧显示一次）
  - 每帧及时释放图像 + 定期 GC
  - USB 格式列表，终端输入 "fmt N" 切换

用法：IDE 直接运行。识别到二维码时终端打印 payload 与矩形框；
      终端输入 fmt / fmt N 管理 USB 图像格式。
"""
import gc
import os
import time

try:
    import _thread as thread
except ImportError:
    import thread

from media.display import *
from media.media import *
from media.uvc import UVC
from nonai2d import CSC

import image

# =============================================================================
# 配置
# =============================================================================
UVC_WIDTH = 640
UVC_HEIGHT = 480
UVC_FPS = 30
SNAPSHOT_MAX_RETRIES = 40  # 连续丢帧最大重试次数，超过跳过本帧

SHOW_DISPLAY = False       # True=VIRT 预览（彩屏/卡顿排查：先设 False）
DISPLAY_INTERVAL_FRAMES = 2  # 每 N 帧显示一次
MIN_QR_SIZE = 30           # 二维码最小边长(像素)，过滤噪点假识别
PRINT_EVERY_N = 20         # 无二维码时每 N 帧打印一次心跳

UVC_FORMAT_LIST = [
    ("MJPEG", ("FORMAT_MJPEG", "FOURCC_MJPEG")),
    ("YUY2",  ("FORMAT_YUY2",  "FOURCC_YUY2")),
    ("UYVY",  ("FORMAT_UYVY",  "FOURCC_UYVY")),
    ("NV12",  ("FORMAT_NV12",  "FOURCC_NV12")),
    ("I420",  ("FORMAT_I420",  "FOURCC_I420")),
]
UVC_FORMAT_INDEX = 0
# =============================================================================

_fmt_request = None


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
        raise RuntimeError("未检测到 USB 摄像头（UVC）")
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


def input_loop():
    """后台线程：终端 fmt 命令（fmt / fmt N）。"""
    global _fmt_request
    print("终端命令: fmt 查看格式列表，fmt N 切换格式")
    while True:
        try:
            line = input()
        except BaseException:
            break
        if line is None:
            continue
        text = str(line).strip().lower()
        if not text.startswith("fmt"):
            print("未知命令 %r（支持: fmt / fmt N）" % text)
            continue
        parts = text.split()
        if len(parts) == 1:
            _print_format_list()
            continue
        try:
            index = int(parts[1])
        except ValueError:
            print("用法: fmt N（N=0~%d）" % (len(UVC_FORMAT_LIST) - 1))
            continue
        _fmt_request = index
        print("已提交格式切换请求 -> %d（主循环执行）" % index)


# -----------------------------------------------------------------------------
# 主流程
# -----------------------------------------------------------------------------
def main():
    global _fmt_request
    csc = None
    try:
        MediaManager.init()
        pic_w, pic_h = open_uvc()

        if SHOW_DISPLAY:
            # VIRT 预览：按实际帧尺寸初始化
            Display.init(Display.VIRT, width=pic_w, height=pic_h,
                         to_ide=True, fps=60)
        csc = CSC(CSC.PIXEL_FORMAT_RGB_565, max_width=pic_w,
                  max_height=pic_h, buf_num=3)

        thread.start_new_thread(input_loop, ())

        fps = time.clock()
        frame_count = 0
        last_payload = None
        print("== K230 USB 摄像头 QR 识别 ==")
        print("视频 %dx%d  SHOW_DISPLAY=%s  把二维码正对镜头"
              % (pic_w, pic_h, SHOW_DISPLAY))

        while True:
            os.exitpoint()
            fps.tick()
            frame_count += 1

            # ---- 格式切换请求 ----
            if _fmt_request is not None:
                request = _fmt_request
                _fmt_request = None
                result = do_format_switch(request, pic_w, pic_h)
                if result is not None:
                    pic_w, pic_h = result
                    print("当前格式: %s" % UVC_FORMAT_LIST[UVC_FORMAT_INDEX][0])

            img = _snapshot_uvc(csc)
            if img is None:
                continue        # 连续丢帧：跳过本帧

            # ---- QR 识别（必须在画框之前做）----
            codes = img.find_qrcodes()

            if codes:
                code = codes[0]
                payload = code.payload() or ""
                rect = [int(v) for v in code.rect()]
                cx, cy = rect[0] + rect[2] // 2, rect[1] + rect[3] // 2
                if rect[2] >= MIN_QR_SIZE and rect[3] >= MIN_QR_SIZE:
                    if payload != last_payload:
                        print("QR payload=%r rect=(%d,%d,%d,%d) center=(%d,%d)"
                              % (payload, rect[0], rect[1], rect[2], rect[3],
                                 cx, cy))
                        last_payload = payload
                    if SHOW_DISPLAY:
                        img.draw_rectangle(rect[0], rect[1], rect[2], rect[3],
                                           color=(0, 255, 0), thickness=3)
                        img.draw_cross(cx, cy, color=(255, 0, 0),
                                       size=8, thickness=2)
                        img.draw_string_advanced(rect[0], max(0, rect[1] - 24),
                                                 24, payload[:24],
                                                 color=(0, 255, 0))
                else:
                    last_payload = None
            else:
                last_payload = None
                if frame_count % PRINT_EVERY_N == 0:
                    print("NO QR  fps=%.1f" % fps.fps())

            # ---- 显示（可选，节流）----
            if (SHOW_DISPLAY and
                    frame_count % max(1, DISPLAY_INTERVAL_FRAMES) == 0):
                try:
                    img.draw_string_advanced(8, 8, 20, "FPS %.1f" % fps.fps(),
                                             color=(255, 255, 0))
                    Display.show_image(img, 0, 0)
                except Exception:
                    pass

            del img
            if frame_count % 60 == 0:
                gc.collect()
    except KeyboardInterrupt:
        print("用户停止")
    except BaseException as exc:
        print("异常: %s" % exc)
    finally:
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
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        try:
            MediaManager.deinit()
        except Exception:
            pass


if __name__ == "__main__":
    main()
