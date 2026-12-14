"""K230 黑色圆柱识别程序（立创·庐山派）—— USB 摄像头 + 颜色/特征双重检测。

第一级（颜色）：全图找黑色色块，面积占比/实心密度/宽高比门控 + 滞回。
第二级（特征）：颜色命中后，裁剪"颜色框+外扩像素"（与 feature_capture.py
                完全一致），Ai2d 硬件缩放 224x224 -> KPU 提特征
                -> 与特征库正/反样本余弦比对（双阈值）。
两级都过且连续确认才输出 PRESENT 1。

依赖特征库：先运行 feature_capture.py 拍 pos/neg 样本（终端 a/b），
本程序只做识别。终端命令：
  fmt [N]        查看/切换 USB 图像格式
  feat on/off    启用/禁用特征级
  list_db        查看特征库
  del_db N|pos|neg  删除样本

输出（单行，两级写明）：
  P=1 | L1 OK r=0.234 d=0.81 a=0.52 | L2 OK pos=0.86 neg=0.31 | fps=24.1
  L1=颜色级(面积/密度/宽高比)；L2=特征级(OK/FAIL/SKIP/--)
"""
import gc
import math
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

try:
    import nncase_runtime as nn
    import ulab.numpy as np
    from libs.AI2D import Ai2d
    FEATURE_AVAILABLE = True
    FEATURE_ERROR = ""
except ImportError as exc:
    FEATURE_AVAILABLE = False
    FEATURE_ERROR = "缺少模块: %s" % exc

import image

# =============================================================================
# 配置
# =============================================================================
UVC_WIDTH = 640
UVC_HEIGHT = 480
UVC_FPS = 30
SNAPSHOT_MAX_RETRIES = 40

KMODEL_PATH = "/sdcard/examples/kmodel/recognition.kmodel"
MODEL_INPUT_SIZE = (224, 224)
DB_PATH = "/sdcard/features/"
CROP_MARGIN = 16          # 裁剪区 = 颜色框四边外扩像素（须与采集程序一致）

FEATURE_ENABLE = True     # 特征级开关
FEATURE_THRESHOLD = 0.70  # 正样本相似度下限
FEATURE_MARGIN = 0.10     # 正样本需比最像反样本高出这么多

CYL_ORIENTATION = "vertical"   # "vertical" / "horizontal" / "any"
ASPECT_LO = 0.30
ASPECT_HI = 0.90
AREA_MIN = 0.02           # 全图黑色面积占比下限
AREA_MAX = 0.50           # 全图黑色面积占比上限
DENSITY_MIN = 0.45        # 最大色块实心度下限
CONFIRM_FRAMES = 5
CLEAR_FRAMES = 5

TARGET_COLOR = 5
SHOW_DISPLAY = True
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

LAB_PROFILES = {
    5: ("BLACK", (0, 15, -10, 10, -10, 10)),
}

_fmt_request = None
_cmd_feat_toggle = None
_cmd_list_db = False
_cmd_del_db = None


def _file_exists(path):
    try:
        os.stat(path)
        return True
    except OSError:
        return False


# -----------------------------------------------------------------------------
# UVC（同 feature_capture.py）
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
    selected = None
    preferred = _format_fourcc(UVC_FORMAT_LIST[UVC_FORMAT_INDEX])
    if preferred is not None:
        try:
            succ, actual = UVC.select_video_mode(
                UVC.video_mode(UVC_WIDTH, UVC_HEIGHT, preferred, UVC_FPS))
            if succ:
                selected = actual
        except BaseException:
            pass
    for fourcc in _fourcc_candidates():
        if selected is not None:
            break
        try:
            succ, actual = UVC.select_video_mode(
                UVC.video_mode(UVC_WIDTH, UVC_HEIGHT, fourcc, UVC_FPS))
            if succ:
                selected = actual
                break
        except BaseException:
            pass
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
        if (w or pic_w, h or pic_h) != (pic_w, pic_h):
            UVC.stop()
            rollback()
            return None
        UVC.start(cvt=True)
        UVC_FORMAT_INDEX = index
        return (w or pic_w, h or pic_h)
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


# -----------------------------------------------------------------------------
# 特征提取（Ai2d 官方预处理 + nn.kpu，与 feature_capture.py 完全一致）
# -----------------------------------------------------------------------------
class FeatureEngine:
    def __init__(self):
        self.kpu = nn.kpu()
        self.kpu.load_kmodel(KMODEL_PATH)
        self.tw, self.th = MODEL_INPUT_SIZE
        self.ai2d = Ai2d(0)
        self.ai2d.set_ai2d_dtype(nn.ai2d_format.NCHW_FMT,
                                 nn.ai2d_format.NCHW_FMT,
                                 np.uint8, np.uint8)
        self.ready = True

    def extract(self, img, cx, cy, cw, ch):
        cx = max(0, cx)
        cy = max(0, cy)
        cw = min(img.width() - cx, cw)
        ch = min(img.height() - cy, ch)
        if cw < 8 or ch < 8:
            return None
        patch = img.copy(roi=(cx, cy, cw, ch))
        np_rgb = patch.to_rgb888().to_numpy_ref()
        h, w = np_rgb.shape[0], np_rgb.shape[1]
        tmp = np_rgb.reshape((h * w, 3))
        trans = tmp.transpose()
        chw = trans.reshape((3, h, w))
        # Ai2d 硬件要求输入宽高 16 对齐：块放 16 对齐零数组左上角
        ah = ((h + 15) // 16) * 16
        aw = ((w + 15) // 16) * 16
        inp = np.zeros((1, 3, ah, aw), dtype=np.uint8)
        inp[0, :, :h, :w] = chw
        out = np.zeros((1, 3, self.th, self.tw), dtype=np.uint8)
        try:
            self.ai2d.resize(nn.interp_method.tf_bilinear,
                             nn.interp_mode.half_pixel)
            builder = self.ai2d.build([1, 3, ah, aw],
                                      [1, 3, self.th, self.tw])
            builder.run(nn.from_numpy(inp), nn.from_numpy(out))
        except BaseException as exc:
            print("Ai2d 预处理失败: %s" % exc)
            return None
        try:
            self.kpu.set_input_tensor(0, nn.from_numpy(out))
            self.kpu.run()
            result = self.kpu.get_output_tensor(0).to_numpy()
        except BaseException as exc:
            print("KPU 推理失败: %s" % exc)
            return None
        return np.array(result.reshape(-1), dtype=np.float32)


# -----------------------------------------------------------------------------
# 特征库
# -----------------------------------------------------------------------------
def pick_db_path():
    """探测可写的特征库目录（与 feature_capture.py 一致，保证共用同一目录）。"""
    global DB_PATH
    for base in ("/sdcard", "/data", "/root"):
        path = base + "/features/"
        try:
            os.mkdir(path)
        except OSError:
            pass
        try:
            probe = path + ".wtest"
            with open(probe, "w") as stream:
                stream.write("x")
            os.remove(probe)
            DB_PATH = path
            print("特征库目录: %s" % DB_PATH)
            return path
        except OSError:
            continue
    return None


def _db_files():
    try:
        names = os.listdir(DB_PATH)
    except OSError:
        return []
    return [n for n in names if n.endswith(".bin")]


def _cosine(a, b):
    dot = float(np.sum(a * b))
    na = math.sqrt(max(0.0, float(np.sum(a * a))))
    nb = math.sqrt(max(0.0, float(np.sum(b * b))))
    if na < 1e-9 or nb < 1e-9:
        return 0.0
    return dot / (na * nb)


def match_feature(vec):
    pos_best = -1.0
    neg_best = -1.0
    total = 0
    for name in _db_files():
        try:
            with open(DB_PATH + name, "rb") as stream:
                data = stream.read()
        except OSError:
            continue
        other = np.frombuffer(data, dtype=np.float32)
        score = _cosine(vec, other)
        total += 1
        if name.startswith("pos_"):
            if score > pos_best:
                pos_best = score
        else:
            if score > neg_best:
                neg_best = score
    return pos_best, neg_best, total


def list_db():
    files = sorted(_db_files())
    if not files:
        print("特征库为空（先运行 feature_capture.py 采集）")
        return
    pos_count = sum(1 for n in files if n.startswith("pos_"))
    print("特征库: pos=%d neg=%d" % (pos_count, len(files) - pos_count))
    for i, name in enumerate(files):
        print("  [%d] %s" % (i, name))


def delete_db(spec):
    files = sorted(_db_files())
    removed = 0
    if spec in ("pos", "neg"):
        for name in files:
            if name.startswith(spec + "_"):
                try:
                    os.remove(DB_PATH + name)
                    removed += 1
                except OSError:
                    pass
    elif isinstance(spec, int):
        if 0 <= spec < len(files):
            try:
                os.remove(DB_PATH + files[spec])
                print("已删除 [%d] %s" % (spec, files[spec]))
            except OSError as exc:
                print("删除失败: %s" % exc)
            return
        print("索引超出范围 0~%d（先 list_db）" % (len(files) - 1))
        return
    print("已删除 %d 个特征文件" % removed)


# -----------------------------------------------------------------------------
# 终端命令线程
# -----------------------------------------------------------------------------
def input_loop():
    global _fmt_request, _cmd_feat_toggle, _cmd_list_db, _cmd_del_db
    print("终端命令: feat on/off | fmt [N] | list_db | del_db N|pos|neg")
    while True:
        try:
            line = input()
        except BaseException:
            break
        if line is None:
            continue
        text = str(line).strip().lower()
        if text == "list_db":
            _cmd_list_db = True
        elif text.startswith("del_db"):
            parts = text.split()
            if len(parts) >= 2:
                if parts[1] in ("pos", "neg"):
                    _cmd_del_db = parts[1]
                else:
                    try:
                        _cmd_del_db = int(parts[1])
                    except ValueError:
                        print("用法: del_db N | del_db pos | del_db neg")
        elif text.startswith("feat"):
            parts = text.split()
            if len(parts) == 2:
                _cmd_feat_toggle = parts[1] in ("on", "1", "true")
        elif text.startswith("fmt"):
            parts = text.split()
            if len(parts) == 1:
                for i, e in enumerate(UVC_FORMAT_LIST):
                    print(" %s[%d] %s" % ("*" if i == UVC_FORMAT_INDEX
                                          else " ", i, e[0]))
                continue
            try:
                _fmt_request = int(parts[1])
            except ValueError:
                print("用法: fmt N（N=0~%d）" % (len(UVC_FORMAT_LIST) - 1))
        else:
            print("未知命令 %r" % text)


# -----------------------------------------------------------------------------
# 主流程
# -----------------------------------------------------------------------------
def main():
    global _fmt_request, _cmd_feat_toggle, _cmd_list_db, _cmd_del_db
    global FEATURE_ENABLE
    csc = None
    engine = None
    try:
        print("[init] 1/6 MediaManager ...")
        MediaManager.init()
        print("[init] 2/6 open_uvc ...")
        pic_w, pic_h = open_uvc()
        print("[init] 3/6 Display ...")
        if SHOW_DISPLAY:
            Display.init(Display.VIRT, width=pic_w, height=pic_h,
                         to_ide=True, fps=60)
        csc = CSC(CSC.PIXEL_FORMAT_RGB_565, max_width=pic_w,
                  max_height=pic_h, buf_num=3)
        print("[init] 4/6 特征引擎 ...")
        if FEATURE_ENABLE:
            if not FEATURE_AVAILABLE or not _file_exists(KMODEL_PATH):
                print("特征级不可用: %s -> 仅颜色级" % FEATURE_ERROR)
                engine = None
            else:
                try:
                    if pick_db_path() is None:
                        print("找不到可写特征库目录 -> 仅颜色级")
                        engine = None
                    else:
                        engine = FeatureEngine()
                        print("特征引擎就绪（Ai2d + %s）" % KMODEL_PATH)
                except BaseException as exc:
                    print("特征引擎失败，退化为纯颜色级: %s" % exc)
                    engine = None
        print("[init] 5/6 输入线程 ...")
        thread.start_new_thread(input_loop, ())
        threshold = LAB_PROFILES[TARGET_COLOR][1]

        fps = time.clock()
        frame_count = 0
        present = False
        confirm_count = 0
        clear_count = 0
        print("[init] 6/6 进入主循环")
        print("== K230 黑色圆柱识别（颜色 + 特征双重检测）==")
        print("特征级=%s  特征库样本=%d"
              % ("开" if (FEATURE_ENABLE and engine is not None) else "关",
                 len(_db_files())))

        while True:
            os.exitpoint()
            fps.tick()
            frame_count += 1

            # ---- 终端命令 ----
            if _fmt_request is not None:
                req = _fmt_request
                _fmt_request = None
                result = do_format_switch(req, pic_w, pic_h)
                if result is not None:
                    pic_w, pic_h = result
                    print("当前格式: %s" % UVC_FORMAT_LIST[UVC_FORMAT_INDEX][0])
            if _cmd_feat_toggle is not None:
                FEATURE_ENABLE = _cmd_feat_toggle
                _cmd_feat_toggle = None
                print("特征级: %s" % ("开" if FEATURE_ENABLE else "关"))
            if _cmd_list_db:
                _cmd_list_db = False
                list_db()
            if _cmd_del_db is not None:
                spec = _cmd_del_db
                _cmd_del_db = None
                delete_db(spec)

            img = _snapshot_uvc(csc)
            if img is None:
                continue

            # ---- 第一级：颜色（全图黑色面积/密度/宽高比）----
            try:
                blobs = img.find_blobs([list(threshold)], area_threshold=200,
                                       pixels_threshold=200, merge=True)
            except Exception:
                blobs = []
            hit = 0
            best_density = 0.0
            best_aspect = 0.0
            best_rect = None
            for blob in blobs:
                pixels = int(blob.pixels())
                hit += pixels
                rect_area = max(1, blob[2] * blob[3])
                density = pixels / float(rect_area)
                if density > best_density:
                    best_density = density
                    best_aspect = float(blob[2]) / max(1, blob[3])
                    best_rect = (blob[0], blob[1], blob[2], blob[3])
            ratio = hit / float(max(1, pic_w * pic_h))
            aspect_ok = (CYL_ORIENTATION == "any" or
                         ASPECT_LO <= best_aspect <= ASPECT_HI)
            frame_ok = (AREA_MIN <= ratio <= AREA_MAX and
                        best_density >= DENSITY_MIN and aspect_ok)

            # 裁剪区 = 颜色框 + 外扩（与采集程序一致）
            crop = None
            if best_rect is not None:
                bx, by, bw, bh = best_rect
                crop = (max(0, bx - CROP_MARGIN), max(0, by - CROP_MARGIN),
                        min(pic_w, bw + 2 * CROP_MARGIN),
                        min(pic_h, bh + 2 * CROP_MARGIN))

            # ---- 第二级：特征（颜色命中才跑）----
            feat_ok = True
            feat_pos = -1.0
            feat_neg = -1.0
            if (FEATURE_ENABLE and engine is not None and frame_ok
                    and _db_files() and crop is not None):
                vec = engine.extract(img, crop[0], crop[1], crop[2], crop[3])
                if vec is not None:
                    feat_pos, feat_neg, total = match_feature(vec)
                    if total > 0:
                        feat_ok = (feat_pos >= FEATURE_THRESHOLD and
                                   feat_pos - feat_neg >= FEATURE_MARGIN)

            # ---- 滞回状态机 ----
            final_ok = frame_ok and feat_ok
            if final_ok:
                confirm_count += 1
                clear_count = 0
            else:
                clear_count += 1
                confirm_count = 0
            changed = None
            if confirm_count >= CONFIRM_FRAMES and not present:
                present = True
                changed = "出现"
            if clear_count >= CLEAR_FRAMES and present:
                present = False
                changed = "消失"

            # ---- 单行输出：两级分开写明 ----
            if not frame_ok:
                l2_state = "--"
            elif engine is None or not _db_files() or not FEATURE_ENABLE:
                l2_state = "SKIP"
            elif feat_ok:
                l2_state = "OK"
            else:
                l2_state = "FAIL"
            out_line = ("P=%d | L1 %s r=%.3f d=%.2f a=%.2f"
                        " | L2 %s pos=%.2f neg=%.2f | fps=%.1f"
                        % (1 if present else 0,
                           "OK" if frame_ok else "FAIL",
                           ratio, best_density, best_aspect,
                           l2_state, feat_pos, feat_neg, fps.fps()))
            if changed is not None:
                print(out_line + "  <- %s" % changed)
            elif frame_count % PRINT_EVERY_N == 0:
                print(out_line)

            # ---- 显示（可选，节流）----
            if (SHOW_DISPLAY and
                    frame_count % max(1, DISPLAY_INTERVAL_FRAMES) == 0):
                try:
                    color = (0, 255, 0) if present else (0, 0, 255)
                    if best_rect is not None:
                        bx, by, bw, bh = best_rect
                        img.draw_rectangle(bx, by, bw, bh, color=color,
                                           thickness=3)
                    if crop is not None:
                        cx, cy, cw, ch = crop
                        img.draw_rectangle(cx, cy, cw, ch,
                                           color=(255, 0, 0), thickness=2)
                    img.draw_string_advanced(
                        8, 8, 24, "P%d r=%.3f pos=%.2f"
                        % (1 if present else 0, ratio, feat_pos),
                        color=color)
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
