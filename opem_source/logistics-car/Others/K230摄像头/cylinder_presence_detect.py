"""K230 黑色圆柱存在性检测（立创·庐山派）—— USB 摄像头 + ROI 判定"有/没有"。

适用场景：摄像头斜向下固定视角，只需回答"ROI 里有没有黑色圆柱"，
          不需要位置。针对纯颜色+长宽比容易误识别的问题做了几项改进：

  1. 判定指标换成"面积占比"而不是外接矩形宽高比：
     斜视角下圆柱投影的高宽比随俯仰角/透视变化，很不可靠；
     而 ROI 内黑色像素面积占比只跟物体实际大小有关，透视影响小得多。
  2. 密度约束：最大色块必须是"实心"的（像素数/外接矩形面积 >= DENSITY_MIN），
     过滤阴影里的稀疏噪点、细线等。
  3. 面积上下限双门控：太小=噪点，太大=镜头被遮/全黑，都不算"有"。
  4. 时间一致性（滞回）：连续 CONFIRM_FRAMES 帧满足条件才判"出现"，
     连续 CLEAR_FRAMES 帧不满足才判"消失"，防单帧抖动。
  5. USB 加固同 usb_lab_detect：丢帧重试、SHOW_DISPLAY 开关、格式切换、GC。

输出：终端打印 PRESENT 1/0 + 面积占比；屏幕（可选）显示 ROI 框和状态。
用法：IDE 运行；终端 fmt/fmt N 切换 USB 格式。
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
SNAPSHOT_MAX_RETRIES = 40

# ---- 目标物：黑色圆柱，直径 5cm、长 10cm ----
CYL_DIAMETER_MM = 50     # 直径 5cm（仅文档参考，不参与计算）
CYL_LENGTH_MM = 100      # 长 10cm
# 摆放方向：立着(直径=宽,长=高)时投影宽高比约 1:2，透视会压缩高度；
#          躺着时约 2:1。这里作为"弱约束"粗筛，不做主判据（主判据是面积占比）。
CYL_ORIENTATION = "vertical"   # "vertical" / "horizontal" / "any"
ASPECT_LO = 0.30          # vertical: 0.30~0.90（透视压缩后可能更低）
ASPECT_HI = 0.90          # horizontal 建议改 1.3~3.5；any 不生效

# ROI：归一化 (x, y, w, h)。圆柱应落入的区域，按实际画面调整。
ROI_FRAC = (0.15, 0.15, 0.70, 0.70)

# 面积占比窗口：圆柱在 ROI 里的投影面积比例。
# 标定方法：ROI 空着跑，记录 ratio 基线（应 <0.02）；
#          放入圆柱，记录 ratio 典型值，AREA_MIN 取典型值的一半、AREA_MAX 取 1.5 倍。
AREA_MIN = 0.03           # 占比下限（<此=没有）
AREA_MAX = 0.65           # 占比上限（>此=镜头被遮/全黑，判异常为"无"）
DENSITY_MIN = 0.45        # 最大色块实心度下限：像素数/外接矩形面积
CONFIRM_FRAMES = 5        # 连续多少帧满足条件才判"出现"
CLEAR_FRAMES = 5          # 连续多少帧不满足才判"消失"

TARGET_COLOR = 5          # 5=黑色（LAB_PROFILES 键）

SHOW_DISPLAY = True       # True=VIRT 预览（彩屏/卡顿排查时才临时设 False）
DISPLAY_INTERVAL_FRAMES = 2
PRINT_EVERY_N = 10

UVC_FORMAT_LIST = [
    ("MJPEG", ("FORMAT_MJPEG", "FOURCC_MJPEG")),
    ("YUY2",  ("FORMAT_YUY2",  "FOURCC_YUY2")),
    ("UYVY",  ("FORMAT_UYVY",  "FOURCC_UYVY")),
    ("NV12",  ("FORMAT_NV12",  "FOURCC_NV12")),
    ("I420",  ("FORMAT_I420",  "FOURCC_I420")),
]
UVC_FORMAT_INDEX = 0
# =============================================================================

# LAB 阈值（K230 find_blobs 坐标：L 0~100，a/b -128~127）
LAB_PROFILES = {
    5: ("BLACK", (0, 15, -10, 10, -10, 10)),
}
PROFILES = LAB_PROFILES

_fmt_request = None


# -----------------------------------------------------------------------------
# UVC（同 usb_lab_detect.py，加固版）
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


# -----------------------------------------------------------------------------
# 存在性判定
# -----------------------------------------------------------------------------
def roi_rect(pic_w, pic_h):
    fx, fy, fw, fh = ROI_FRAC
    x = int(pic_w * fx)
    y = int(pic_h * fy)
    w = max(1, int(pic_w * fw))
    h = max(1, int(pic_h * fh))
    return x, y, w, h


def evaluate_presence(img, x, y, w, h, threshold):
    """在 ROI 内做颜色检测，返回 (命中面积占比, 最大色块密度, 最大色块宽高比)。"""
    try:
        blobs = img.find_blobs([list(threshold)], roi=(x, y, w, h),
                               area_threshold=200, pixels_threshold=200,
                               merge=True)
    except Exception:
        return 0.0, 0.0, 0.0
    total_area = w * h
    hit = 0
    best_density = 0.0
    best_aspect = 0.0
    for blob in blobs:
        pixels = int(blob.pixels())
        hit += pixels
        rect_area = max(1, blob[2] * blob[3])
        density = pixels / float(rect_area)
        if density > best_density:
            best_density = density
            best_aspect = float(blob[2]) / max(1, blob[3])
    ratio = hit / float(total_area)
    return ratio, best_density, best_aspect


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
            Display.init(Display.VIRT, width=pic_w, height=pic_h,
                         to_ide=True, fps=60)
        csc = CSC(CSC.PIXEL_FORMAT_RGB_565, max_width=pic_w,
                  max_height=pic_h, buf_num=3)

        thread.start_new_thread(input_loop, ())

        rx, ry, rw, rh = roi_rect(pic_w, pic_h)
        threshold = PROFILES[TARGET_COLOR][1]

        fps = time.clock()
        frame_count = 0
        present = False
        confirm_count = 0
        clear_count = 0
        print("== K230 黑色圆柱存在性检测 ==")
        print("视频 %dx%d  ROI=(%d,%d,%d,%d)  面积占比 %.2f~%.2f  密度>=%.2f"
              % (pic_w, pic_h, rx, ry, rw, rh, AREA_MIN, AREA_MAX,
                 DENSITY_MIN))
        print("连续 %d 帧确认出现 / %d 帧确认消失" % (CONFIRM_FRAMES,
                                                     CLEAR_FRAMES))

        while True:
            os.exitpoint()
            fps.tick()
            frame_count += 1

            if _fmt_request is not None:
                request = _fmt_request
                _fmt_request = None
                result = do_format_switch(request, pic_w, pic_h)
                if result is not None:
                    pic_w, pic_h = result
                    rx, ry, rw, rh = roi_rect(pic_w, pic_h)
                    print("当前格式: %s" % UVC_FORMAT_LIST[UVC_FORMAT_INDEX][0])

            img = _snapshot_uvc(csc)
            if img is None:
                continue

            # ---- ROI 内黑色检测 ----
            ratio, density, aspect = evaluate_presence(img, rx, ry, rw, rh,
                                                       threshold)

            # 帧条件：面积占比在窗口内 + 最大色块实心 + 宽高比弱约束
            aspect_ok = True
            if CYL_ORIENTATION != "any":
                aspect_ok = ASPECT_LO <= aspect <= ASPECT_HI
            frame_ok = (AREA_MIN <= ratio <= AREA_MAX and
                        density >= DENSITY_MIN and aspect_ok)

            # 滞回状态机：连续确认/清除，防单帧抖动
            if frame_ok:
                confirm_count += 1
                clear_count = 0
            else:
                clear_count += 1
                confirm_count = 0
            if confirm_count >= CONFIRM_FRAMES:
                if not present:
                    print("PRESENT 1  ratio=%.3f density=%.2f"
                          % (ratio, density))
                present = True
            if clear_count >= CLEAR_FRAMES:
                if present:
                    print("PRESENT 0  ratio=%.3f" % ratio)
                present = False

            # ---- 显示（可选，节流）----
            if (SHOW_DISPLAY and
                    frame_count % max(1, DISPLAY_INTERVAL_FRAMES) == 0):
                try:
                    color = (0, 255, 0) if present else (0, 0, 255)
                    img.draw_rectangle(rx, ry, rw, rh, color=color,
                                       thickness=3)
                    img.draw_string_advanced(
                        rx + 4, ry + 4, 24,
                        "PRESENT %d ratio=%.3f" % (1 if present else 0,
                                                   ratio),
                        color=color)
                    img.draw_string_advanced(8, 8, 20,
                                             "FPS %.1f" % fps.fps(),
                                             color=(255, 255, 0))
                    Display.show_image(img, 0, 0)
                except Exception:
                    pass

            if frame_count % PRINT_EVERY_N == 0:
                print("tick present=%d ratio=%.3f density=%.2f fps=%.1f"
                      % (1 if present else 0, ratio, density, fps.fps()))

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
