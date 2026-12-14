"""K230 特征采集程序（立创·庐山派）—— USB 摄像头 + 官方 Ai2d 预处理。

功能：纯特征采集，不做识别判定。
  画面实时显示：绿框=颜色命中色块（颜色掩膜），红框=固定采集窗口。
  按 K230 usr 用户键采集样本；正/负样本由 CAPTURE_LABEL 常量选择，
  特征经 Ai2d 等比例缩放+letterbox 到 224x224 后由 KPU 提取，存 /sdcard/features/。

预处理（与官方自学习例程相同机制）：
  颜色框中心定位固定 320x320 窗口 -> image.copy(roi) 裁剪 -> Ai2d 缩放 224x224
  -> nn.kpu 推理 -> 特征向量(float32) -> 存 bin

拍摄控制：
  CAPTURE_LABEL = "pos" 或 "neg"，按 usr 用户键每次拍一张
终端命令（仅管理特征库，不负责拍摄）：
  list_db        列特征库（带索引）
  del_db N      删除索引 N；del_db pos|neg 删整类
  clear_db       清空
  fmt [N]        查看/切换 USB 图像格式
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
from machine import Pin, FPIOA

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
# 固定源窗口：必须使用 16 对齐尺寸；颜色框只用于定位窗口中心。
CROP_WINDOW_W = 320
CROP_WINDOW_H = 320

TARGET_COLOR = 5          # 5=黑色（LAB_PROFILES 键）
SHOW_DISPLAY = True       # 显示采集视图（绿框+红框）
DISPLAY_INTERVAL_FRAMES = 2
PRINT_EVERY_N = 10
# Start with raw-window capture to validate USB/TF-card I/O before enabling KPU.
FEATURE_IN_CAPTURE = True
# 采集类别在程序中固定选择，按 usr 用户键拍摄："pos" 正样本，"neg" 负样本。
CAPTURE_LABEL = "pos"
USR_KEY_GPIO = 21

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

_fmt_request = None
_capture_request = False
_cmd_list_db = False
_cmd_clear_db = False
_cmd_del_db = None


def _file_exists(path):
    try:
        os.stat(path)
        return True
    except OSError:
        return False


# -----------------------------------------------------------------------------
# UVC（加固版，同前）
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
# 特征提取（Ai2d 官方预处理 + nn.kpu）
# -----------------------------------------------------------------------------
class FeatureEngine:
    """固定 320x320 源窗口 -> Ai2d 224x224 -> KPU。"""

    def __init__(self):
        print("[feat] 创建 nn.kpu ...")
        self.kpu = nn.kpu()
        print("[feat] 加载模型 %s ..." % KMODEL_PATH)
        self.kpu.load_kmodel(KMODEL_PATH)
        print("[feat] 模型加载完成")
        self.tw, self.th = MODEL_INPUT_SIZE
        self.ai2d = Ai2d(0)
        self.ai2d.set_ai2d_dtype(nn.ai2d_format.NCHW_FMT,
                                 nn.ai2d_format.NCHW_FMT,
                                 np.uint8, np.uint8)
        self.ai2d.resize(nn.interp_method.tf_bilinear,
                         nn.interp_mode.half_pixel)
        # 当前固件中 build() 是 deprecated 配置调用，返回 None；不要检查返回值。
        self.ai2d.build([1, 3, CROP_WINDOW_H, CROP_WINDOW_W],
                        [1, 3, self.th, self.tw])
        self.ready = True

    def extract(self, img, cx, cy, cw, ch):
        """从固定源窗口提取特征，采集和识别必须共用此函数。"""
        cx = max(0, cx)
        cy = max(0, cy)
        if cw != CROP_WINDOW_W or ch != CROP_WINDOW_H:
            return None
        if cx + cw > img.width() or cy + ch > img.height():
            return None
        patch = img.copy(roi=(cx, cy, cw, ch))
        rgb = patch.to_rgb888()
        np_rgb = rgb.to_numpy_ref()
        h, w = np_rgb.shape[0], np_rgb.shape[1]
        if (w, h) != (CROP_WINDOW_W, CROP_WINDOW_H):
            return None
        tmp = np_rgb.reshape((h * w, 3))
        trans = tmp.transpose()
        chw = trans.reshape((3, h, w))
        inp = np.zeros((1, 3, CROP_WINDOW_H, CROP_WINDOW_W), dtype=np.uint8)
        inp[0, :, :h, :w] = chw
        try:
            out = np.zeros((1, 3, self.th, self.tw), dtype=np.uint8)
            ai2d_output = self.ai2d.run(inp)
        except BaseException as exc:
            raise RuntimeError("Ai2d 预处理失败: %s" % exc)
        try:
            self.kpu.set_input_tensor(0, ai2d_output)
            self.kpu.run()
            result = self.kpu.get_output_tensor(0).to_numpy()
        except BaseException as exc:
            raise RuntimeError("KPU 推理失败: %s" % exc)
        return np.array(result.reshape(-1), dtype=np.float32)

    def deinit(self):
        self.ready = False
        try:
            deinit = getattr(self.ai2d, "deinit", None)
            if deinit is not None:
                deinit()
        except Exception:
            pass
        try:
            deinit = getattr(self.kpu, "deinit", None)
            if deinit is not None:
                deinit()
        except Exception:
            pass


def crop_region(pic_w, pic_h, best_rect):
    """以颜色框中心定位固定窗口；靠近边缘时平移，仍保持固定尺寸。"""
    if best_rect is None:
        return None
    bx, by, bw, bh = [int(v) for v in best_rect]
    if pic_w < CROP_WINDOW_W or pic_h < CROP_WINDOW_H:
        return None
    cx = bx + bw // 2
    cy = by + bh // 2
    x = max(0, min(pic_w - CROP_WINDOW_W, cx - CROP_WINDOW_W // 2))
    y = max(0, min(pic_h - CROP_WINDOW_H, cy - CROP_WINDOW_H // 2))
    return (x, y, CROP_WINDOW_W, CROP_WINDOW_H)


# -----------------------------------------------------------------------------
# 特征库
# -----------------------------------------------------------------------------
def pick_db_path():
    """探测一个可写的特征库目录，返回带尾斜杠的路径或 None。

    优先 /sdcard/features/（TF 卡），不可写时依次尝试 /data/、/root/。
    """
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


def save_feature(label, vec):
    try:
        os.mkdir(DB_PATH)
    except OSError:
        pass
    count = len([n for n in _db_files() if n.startswith(label + "_")])
    path = "%s%s_%d.bin" % (DB_PATH, label, count)
    try:
        with open(path, "wb") as stream:
            stream.write(np.array(vec, dtype=np.float32).tobytes())
    except OSError as exc:
        print("特征保存失败: %s" % exc)
        return
    print("已保存 %s（%s 共 %d 个）" % (path, label, count + 1))


def save_raw_window(label, img, crop):
    """Save one fixed RGB888 crop without invoking Ai2d/KPU."""
    cx, cy, cw, ch = crop
    patch = img.copy(roi=(cx, cy, cw, ch))
    data = patch.to_rgb888().to_numpy_ref()
    try:
        os.mkdir(DB_PATH)
    except OSError:
        pass
    count = len([n for n in _db_files()
                 if n.startswith("raw_" + label + "_")])
    path = "%sraw_%s_%d.bin" % (DB_PATH, label, count)
    with open(path, "wb") as stream:
        stream.write(data.tobytes())
    print("已保存原始窗口 %s" % path)


def list_db():
    files = sorted(_db_files())
    if not files:
        print("特征库为空")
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
    global _fmt_request
    global _cmd_list_db, _cmd_clear_db, _cmd_del_db
    print("终端控制（不负责拍摄）: list_db  del_db N|pos|neg  clear_db  fmt [N]")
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
        elif text == "clear_db":
            _cmd_clear_db = True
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


def init_usr_key():
    """官方例程使用的 K230 usr 键：GPIO21，低电平按下。"""
    fpioa = FPIOA()
    fpioa.set_function(USR_KEY_GPIO, FPIOA.GPIO21)
    key = Pin(USR_KEY_GPIO, Pin.IN, Pin.PULL_UP)
    print("usr 按键就绪: GPIO%d（低电平触发，当前采集 %s）"
          % (USR_KEY_GPIO, CAPTURE_LABEL))
    return key


def usr_pressed(key):
    """检测一次按键边沿；按住不重复触发。"""
    if key.value() != 0:
        return False
    time.sleep_ms(10)
    if key.value() != 0:
        return False
    while key.value() == 0:
        time.sleep_ms(10)
    return True


# -----------------------------------------------------------------------------
# 主流程
# -----------------------------------------------------------------------------
def main():
    global _fmt_request, _capture_request
    global _cmd_list_db, _cmd_clear_db, _cmd_del_db
    csc = None
    engine = None
    try:
        print("[init] 1/6 MediaManager ...")
        MediaManager.init()
        print("[init] 2/6 open_uvc ...")
        pic_w, pic_h = open_uvc()
        print("[init] 3/6 Display ...")
        Display.init(Display.VIRT, width=pic_w, height=pic_h,
                     to_ide=True, fps=60)
        csc = CSC(CSC.PIXEL_FORMAT_RGB_565, max_width=pic_w,
                  max_height=pic_h, buf_num=3)
        print("[init] 4/6 特征引擎 ...")
        if not FEATURE_IN_CAPTURE:
            print("[init] 安全采集模式：跳过 Ai2d/KPU，仅保存 raw_* 窗口")
            engine = None
        elif not FEATURE_AVAILABLE or not _file_exists(KMODEL_PATH):
            raise RuntimeError("特征级不可用: %s" % FEATURE_ERROR)
        if pick_db_path() is None:
            raise RuntimeError("找不到可写的特征库目录"
                               "（检查是否插入 TF 卡、/sdcard 是否可写）")
        if FEATURE_IN_CAPTURE:
            engine = FeatureEngine()
        if CAPTURE_LABEL not in ("pos", "neg"):
            raise ValueError("CAPTURE_LABEL 必须是 pos 或 neg")
        usr_key = init_usr_key()
        print("[init] 5/6 输入线程 ...")
        thread.start_new_thread(input_loop, ())
        threshold = LAB_PROFILES[TARGET_COLOR][1]

        fps = time.clock()
        frame_count = 0
        print("[init] 6/6 进入主循环")
        print("== K230 特征采集 ==")
        print("绿框=颜色色块  红框=固定裁剪区+等比例缩放  按 usr 拍 %s 样本"
              % CAPTURE_LABEL)

        while True:
            os.exitpoint()
            fps.tick()
            frame_count += 1

            if usr_pressed(usr_key):
                _capture_request = True
                print("usr 按键触发：准备保存 %s 样本" % CAPTURE_LABEL)

            # ---- 终端命令 ----
            if _fmt_request is not None:
                req = _fmt_request
                _fmt_request = None
                result = do_format_switch(req, pic_w, pic_h)
                if result is not None:
                    pic_w, pic_h = result
                    print("当前格式: %s" % UVC_FORMAT_LIST[UVC_FORMAT_INDEX][0])
            if _cmd_list_db:
                _cmd_list_db = False
                list_db()
            if _cmd_del_db is not None:
                spec = _cmd_del_db
                _cmd_del_db = None
                delete_db(spec)
            if _cmd_clear_db:
                _cmd_clear_db = False
                delete_db("pos")
                delete_db("neg")

            img = _snapshot_uvc(csc)
            if img is None:
                continue

            # ---- 颜色检测（全图），找最大黑色色块 ----
            try:
                blobs = img.find_blobs([list(threshold)], area_threshold=200,
                                       pixels_threshold=200, merge=True)
            except Exception:
                blobs = []
            best_rect = None
            best_area = 0
            for blob in blobs:
                area = int(blob.pixels())
                if area > best_area:
                    best_area = area
                    best_rect = (blob[0], blob[1], blob[2], blob[3])

            # 颜色框只定位固定源窗口，采集协议与识别完全一致。
            crop = crop_region(pic_w, pic_h, best_rect)

            # ---- 采集命令 ----
            if _capture_request:
                _capture_request = False
                if crop is None:
                    print("采集失败：当前没有命中色块，请把物体放入画面后重新按 usr")
                else:
                    gc.collect()
                    label = CAPTURE_LABEL
                    if not FEATURE_IN_CAPTURE:
                        save_raw_window(label, img, crop)
                    else:
                        # Ai2d/KPU failure is fatal; do not keep using a bad runtime.
                        vec = engine.extract(img, crop[0], crop[1],
                                             crop[2], crop[3])
                        if vec is None:
                            raise RuntimeError("特征提取失败")
                        save_feature(label, vec)
                        del vec
                    gc.collect()

            # ---- 显示：绿框(色块) + 红框(裁剪区) ----
            if frame_count % max(1, DISPLAY_INTERVAL_FRAMES) == 0:
                try:
                    if best_rect is not None:
                        bx, by, bw, bh = best_rect
                        img.draw_rectangle(bx, by, bw, bh,
                                           color=(0, 255, 0), thickness=2)
                    if crop is not None:
                        cx, cy, cw, ch = crop
                        img.draw_rectangle(cx, cy, cw, ch,
                                           color=(255, 0, 0), thickness=3)
                        img.draw_string_advanced(cx, max(0, cy - 24), 22,
                                                 "CROP", color=(255, 0, 0))
                    img.draw_string_advanced(
                        8, 8, 22,
                        "CAPTURE pos=%d neg=%d"
                        % (sum(1 for n in _db_files()
                               if n.startswith("pos_")),
                           sum(1 for n in _db_files()
                               if n.startswith("neg_"))),
                        color=(255, 255, 0))
                    Display.show_image(img, 0, 0)
                except Exception:
                    pass

            if frame_count % PRINT_EVERY_N == 0:
                print("CAP | blobs=%d pos=%d neg=%d | fps=%.1f"
                      % (len(blobs),
                         sum(1 for n in _db_files()
                             if n.startswith("pos_")),
                         sum(1 for n in _db_files()
                             if n.startswith("neg_")),
                         fps.fps()))

            del img
            if frame_count % 60 == 0:
                gc.collect()
    except KeyboardInterrupt:
        print("用户停止")
    except BaseException as exc:
        print("异常: %s" % exc)
    finally:
        if engine is not None:
            try:
                engine.deinit()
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
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        try:
            MediaManager.deinit()
        except Exception:
            pass


if __name__ == "__main__":
    main()
