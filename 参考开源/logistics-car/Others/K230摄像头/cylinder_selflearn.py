"""K230 黑色圆柱存在性检测（两级：颜色门控 + 自学习特征库）—— 庐山派 + USB 摄像头。

第一级（颜色，总是运行）：
  ROI 内黑色面积占比 + 色块实心度 + 宽高比弱约束 + 滞回时间确认，
  逻辑与 cylinder_presence_detect.py 完全相同。

第二级（特征库，可选）：
  颜色级判定"可能命中"后，把命中的最大色块裁剪出来，用 KPU 特征提取模型
  （recognition.kmodel，官方自学习例程同款）提取特征向量，与特征库里的
  正样本(黑圆柱多角度)/反样本(黑色杂物、阴影、空场景)做余弦相似度比对：
      正样本最高分 >= FEATURE_THRESHOLD
      且 正样本最高分 - 反样本最高分 >= FEATURE_MARGIN
  两级都通过才输出 PRESENT 1。这样"黑色的东西"和"黑色圆柱"被区分开。

特征库管理（终端命令）：
  cap_pos    把当前画面里的命中色块拍成正样本（多角度多拍几张）
  cap_neg    把容易误判的场景/杂物拍成反样本
  list_db    列出特征库
  clear_db   清空特征库
  feat on/off 启用/禁用特征级
  fmt N      切换 USB 图像格式

依赖：特征级需要固件自带 /sdcard/examples/kmodel/recognition.kmodel
      （官方自学习例程同款模型）和 nncase_runtime/ulab 模块。
      缺失时程序自动退化为纯颜色级并打印原因，颜色级不受影响。

用法：先跑 cap_pos 拍 5~10 张圆柱不同角度的正样本、cap_neg 拍反样本，
      再正常检测。特征库保存在 /sdcard/features/。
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

import image

# =============================================================================
# 配置
# =============================================================================
UVC_WIDTH = 640
UVC_HEIGHT = 480
UVC_FPS = 30
SNAPSHOT_MAX_RETRIES = 40

# ---- 目标物：黑色圆柱 直径5cm 长10cm ----
CYL_ORIENTATION = "vertical"   # "vertical" / "horizontal" / "any"
ASPECT_LO = 0.30
ASPECT_HI = 0.90

# 颜色检测在全图上进行（无 ROI 限制）。
# 面积占比 = 全图黑色像素数 / 全图面积。全图占比比小 ROI 占比小得多：
#   例：圆柱投影约 100x200=20000 像素，640x480 全图 307200 像素 -> 占比约 6.5%。
#   标定：空场景跑看 ratio 基线（应<0.01），放圆柱看典型值，
#         AREA_MIN 取典型值一半左右、AREA_MAX 取典型值 2 倍左右。
AREA_MIN = 0.02
AREA_MAX = 0.50
DENSITY_MIN = 0.45
CONFIRM_FRAMES = 5
CLEAR_FRAMES = 5

# ---- 特征级 ----
FEATURE_ENABLE = True      # True=颜色命中后做特征库确认（依赖齐全才生效）
FEATURE_LOG = True         # 输出 Ai2d/KPU 阶段日志，便于板端定位卡点
KMODEL_PATH = "/sdcard/examples/kmodel/recognition.kmodel"
MODEL_INPUT_SIZE = (224, 224)   # 模型输入尺寸，若跑不通按板子例程实际值修改
DB_PATH = "/sdcard/features/"   # 特征库目录（pos_*.bin / neg_*.bin）
FEATURE_THRESHOLD = 0.70   # 正样本相似度下限
FEATURE_MARGIN = 0.10      # 正样本需比最像的反样本高出这么多

# 固定源窗口：颜色框只用于定位中心；宽高必须 16 对齐。
CROP_WINDOW_W = 320
CROP_WINDOW_H = 320

# ---- 模式 ----
START_MODE = "capture"      # 启动进入的模式："detect"=识别 / "capture"=采集
CAPTURE_SHOW_DISPLAY = True  # 采集模式强制预览并显示裁剪框（True 才能看到框）

TARGET_COLOR = 5

SHOW_DISPLAY = True       # 识别模式也显示画面（卡顿排查时才临时设 False）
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
PROFILES = LAB_PROFILES

_fmt_request = None
_cmd_cap_pos = False
_cmd_cap_neg = False
_cmd_list_db = False
_cmd_clear_db = False
_cmd_feat_toggle = None
_cmd_mode_toggle = None     # 请求切换模式："capture" / "detect"
_cmd_del_db = None          # 删除请求：int(索引) / "pos" / "neg"
_mode = START_MODE          # 当前模式："capture" / "detect"


# -----------------------------------------------------------------------------
# 特征级依赖探测
# -----------------------------------------------------------------------------
FEATURE_AVAILABLE = False
FEATURE_ERROR = ""


def _file_exists(path):
    """MicroPython 没有 os.path.isfile，用 os.stat 判断文件是否存在。"""
    try:
        os.stat(path)
        return True
    except OSError:
        return False


try:
    import nncase_runtime as nn
    import ulab.numpy as np
    from libs.AI2D import Ai2d
    FEATURE_AVAILABLE = True
except ImportError as exc:
    FEATURE_ERROR = "缺少模块: %s" % exc
if FEATURE_AVAILABLE and not _file_exists(KMODEL_PATH):
    FEATURE_AVAILABLE = False
    FEATURE_ERROR = "特征模型不存在: %s" % KMODEL_PATH


# -----------------------------------------------------------------------------
# UVC（同 cylinder_presence_detect.py，加固版）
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
    #print("摄像头支持的模式:")
    #for i, m in enumerate(modes):
    #    print("  %d: %s" % (i, m))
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


# -----------------------------------------------------------------------------
# 特征提取（KPU recognition.kmodel）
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
        if FEATURE_LOG:
            print("[feat] Ai2d configured: %dx%d -> %dx%d" %
                  (CROP_WINDOW_W, CROP_WINDOW_H, self.tw, self.th))
        self.ready = True

    def _crop_scale_to_input(self, img, cx, cy, cw, ch):
        """从固定源窗口提取特征，避免动态 Ai2d 尺寸导致板端不稳定。"""
        cx = max(0, cx)
        cy = max(0, cy)
        if cw != CROP_WINDOW_W or ch != CROP_WINDOW_H:
            return None
        if cx + cw > img.width() or cy + ch > img.height():
            return None
        patch = img.copy(roi=(cx, cy, cw, ch))
        try:
            rgb = patch.to_rgb888()
            np_rgb = rgb.to_numpy_ref()
        except Exception as exc:
            print("to_numpy_ref 失败: %s" % exc)
            return None
        h, w = np_rgb.shape[0], np_rgb.shape[1]
        if (w, h) != (CROP_WINDOW_W, CROP_WINDOW_H):
            return None
        tmp = np_rgb.reshape((h * w, 3))
        chw = tmp.transpose().reshape((3, h, w))
        inp = np.zeros((1, 3, CROP_WINDOW_H, CROP_WINDOW_W), dtype=np.uint8)
        inp[0, :, :h, :w] = chw
        try:
            if FEATURE_LOG:
                print("[feat] Ai2d.run input=%s" % str(inp.shape))
            return self.ai2d.run(inp)
        except BaseException as exc:
            raise RuntimeError("Ai2d 预处理失败: %s" % exc)

    def extract(self, img, cx, cy, cw, ch):
        """返回特征向量（ulab 1D float 数组）；失败返回 None。

        img 为 K230 图像对象（RGB565，来自 CSC 转换）。
        """
        inp = self._crop_scale_to_input(img, cx, cy, cw, ch)
        if inp is None:
            return None
        try:
            if FEATURE_LOG:
                print("[feat] KPU.run")
            self.kpu.set_input_tensor(0, inp)
            self.kpu.run()
            out = self.kpu.get_output_tensor(0).to_numpy()
            if FEATURE_LOG:
                print("[feat] KPU.done output=%s" % str(out.shape))
        except BaseException as exc:
            raise RuntimeError("KPU 推理失败: %s" % exc)
        return np.array(out.reshape(-1), dtype=np.float32)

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


# -----------------------------------------------------------------------------
# 特征库
# -----------------------------------------------------------------------------
def _crop_region(pic_w, pic_h, best_rect):
    """以颜色框中心定位固定窗口；靠近边缘时平移，保持固定尺寸。"""
    if best_rect is None:
        return None
    bx, by, bw, bh = [int(v) for v in best_rect]
    if pic_w < CROP_WINDOW_W or pic_h < CROP_WINDOW_H:
        return None
    center_x = bx + bw // 2
    center_y = by + bh // 2
    x = max(0, min(pic_w - CROP_WINDOW_W,
                   center_x - CROP_WINDOW_W // 2))
    y = max(0, min(pic_h - CROP_WINDOW_H,
                   center_y - CROP_WINDOW_H // 2))
    return (x, y, CROP_WINDOW_W, CROP_WINDOW_H)


def _db_files():
    try:
        names = os.listdir(DB_PATH)
    except OSError:
        return []
    return [n for n in names if n.endswith(".bin")]


def list_db():
    """按文件名排序打印特征库（带索引，供 del_db 使用）。"""
    files = sorted(_db_files())
    if not files:
        print("特征库为空")
        return
    pos_count = sum(1 for n in files if n.startswith("pos_"))
    neg_count = len(files) - pos_count
    print("特征库: pos=%d neg=%d" % (pos_count, neg_count))
    for i, name in enumerate(files):
        print("  [%d] %s" % (i, name))


def delete_db(spec):
    """删除特征：int=按 list_db 索引删单个；"pos"/"neg"=删该类别全部。"""
    files = sorted(_db_files())
    removed = 0
    if spec == "pos" or spec == "neg":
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
        else:
            print("索引超出范围 0~%d（先用 list_db 查看）" % (len(files) - 1))
            return
    else:
        print("用法: del_db N | del_db pos | del_db neg")
        return
    print("已删除 %d 个特征文件" % removed)


def _cosine(a, b):
    dot = float(np.sum(a * b))
    na = math.sqrt(max(0.0, float(np.sum(a * a))))
    nb = math.sqrt(max(0.0, float(np.sum(b * b))))
    if na < 1e-9 or nb < 1e-9:
        return 0.0
    return dot / (na * nb)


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
    print("已保存 %s（库内 %s 共 %d 个）" % (path, label, count + 1))


def match_feature(vec):
    """与特征库比对，返回 (正样本最高分, 反样本最高分, 库内样本总数)。"""
    pos_best = -1.0
    neg_best = -1.0
    total = 0
    for name in _db_files():
        path = DB_PATH + name
        try:
            with open(path, "rb") as stream:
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


# -----------------------------------------------------------------------------
# 终端命令线程
# -----------------------------------------------------------------------------
def input_loop():
    global _fmt_request, _cmd_cap_pos, _cmd_cap_neg
    global _cmd_list_db, _cmd_clear_db, _cmd_feat_toggle
    global _cmd_mode_toggle, _cmd_del_db
    print("终端命令:")
    print("  mode capture/detect  切换采集/识别模式")
    print("  cap_pos / cap_neg    采集模式下拍正/反样本")
    print("  list_db / del_db N / del_db pos|neg  特征库管理")
    print("  clear_db / feat on|off / fmt [N]")
    while True:
        try:
            line = input()
        except BaseException:
            break
        if line is None:
            continue
        text = str(line).strip().lower()
        if text == "cap_pos":
            _cmd_cap_pos = True
        elif text == "cap_neg":
            _cmd_cap_neg = True
        elif text == "list_db":
            _cmd_list_db = True
        elif text == "clear_db":
            _cmd_clear_db = True
        elif text.startswith("del_db"):
            parts = text.split()
            if len(parts) < 2:
                print("用法: del_db N | del_db pos | del_db neg")
                continue
            if parts[1] in ("pos", "neg"):
                _cmd_del_db = parts[1]
            else:
                try:
                    _cmd_del_db = int(parts[1])
                except ValueError:
                    print("用法: del_db N | del_db pos | del_db neg")
        elif text.startswith("mode"):
            parts = text.split()
            if len(parts) == 2 and parts[1] in ("capture", "detect"):
                _cmd_mode_toggle = parts[1]
            else:
                print("用法: mode capture 或 mode detect")
        elif text.startswith("feat"):
            parts = text.split()
            if len(parts) == 2:
                _cmd_feat_toggle = parts[1] in ("on", "1", "true")
        elif text.startswith("fmt"):
            parts = text.split()
            if len(parts) == 1:
                _print_format_list()
                continue
            try:
                _fmt_request = int(parts[1])
            except ValueError:
                print("用法: fmt N（N=0~%d）" % (len(UVC_FORMAT_LIST) - 1))
            continue
        else:
            print("未知命令 %r" % text)


# -----------------------------------------------------------------------------
# 主流程
# -----------------------------------------------------------------------------
def main():
    global _fmt_request, _cmd_cap_pos, _cmd_cap_neg
    global _cmd_list_db, _cmd_clear_db, _cmd_feat_toggle, FEATURE_ENABLE
    global _cmd_mode_toggle, _cmd_del_db, _mode
    csc = None
    engine = None
    try:
        print("[init] 1/7 MediaManager.init ...")
        MediaManager.init()
        print("[init] 2/7 open_uvc ...")
        pic_w, pic_h = open_uvc()
        print("[init] 3/7 摄像头就绪 %dx%d" % (pic_w, pic_h))

        # 采集模式需要看到裁剪框：START_MODE 为 capture 时强制开显示
        display_on = SHOW_DISPLAY or (START_MODE == "capture" and
                                      CAPTURE_SHOW_DISPLAY)
        if display_on:
            print("[init] 4/7 Display.init ...")
            Display.init(Display.VIRT, width=pic_w, height=pic_h,
                         to_ide=True, fps=60)
        print("[init] 5/7 CSC ...")
        csc = CSC(CSC.PIXEL_FORMAT_RGB_565, max_width=pic_w,
                  max_height=pic_h, buf_num=3)

        print("[init] 6/7 特征引擎 ...")
        if FEATURE_ENABLE and FEATURE_AVAILABLE:
            try:
                engine = FeatureEngine()
                print("特征引擎就绪: %s  输入 %dx%d"
                      % (KMODEL_PATH, MODEL_INPUT_SIZE[0],
                         MODEL_INPUT_SIZE[1]))
            except BaseException as exc:
                print("特征引擎初始化失败，退化为纯颜色级: %s" % exc)
                engine = None
        elif FEATURE_ENABLE:
            print("特征级不可用: %s -> 仅颜色级运行" % FEATURE_ERROR)

        thread.start_new_thread(input_loop, ())

        threshold = PROFILES[TARGET_COLOR][1]

        fps = time.clock()
        frame_count = 0
        present = False
        confirm_count = 0
        clear_count = 0
        print("[init] 7/7 进入主循环")
        print("== K230 黑色圆柱存在性检测（颜色 + 特征库两级）==")
        print("启动模式=%s  特征级=%s  特征库样本=%d  检测范围=全图"
              % (_mode,
                 "开" if (FEATURE_ENABLE and engine is not None) else "关",
                 len(_db_files())))
        print("mode capture 采集 / mode detect 识别；采集时画面显示裁剪框")

        while True:
            os.exitpoint()
            fps.tick()
            frame_count += 1

            # ---- 终端命令 ----
            if _cmd_mode_toggle is not None:
                new_mode = _cmd_mode_toggle
                _cmd_mode_toggle = None
                _mode = new_mode
                print("已切换到 %s 模式"
                      % ("采集" if _mode == "capture" else "识别"))
                if _mode == "capture":
                    print("采集模式: 画面显示色块框(绿)/裁剪框(红)，"
                          "cap_pos/cap_neg 拍样本")
            if _fmt_request is not None:
                request = _fmt_request
                _fmt_request = None
                result = do_format_switch(request, pic_w, pic_h)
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

            # ---- 第一级：颜色（全图黑色面积/密度/宽高比）----
            try:
                blobs = img.find_blobs([list(threshold)],
                                       area_threshold=200,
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

            # ---- 第二级：特征库（仅识别模式、颜色命中时才跑）----
            feat_ok = True          # 特征级禁用/无样本时放行
            feat_pos = -1.0
            feat_neg = -1.0
            crop = _crop_region(pic_w, pic_h, best_rect)
            if (FEATURE_ENABLE and _mode == "detect" and frame_ok and
                    engine is not None
                    and _db_files() and crop is not None):
                # Ai2d/KPU 失败必须退出主循环，避免继续调用已损坏的运行时。
                vec = engine.extract(img, crop[0], crop[1], crop[2], crop[3])
                if vec is not None:
                    feat_pos, feat_neg, total = match_feature(vec)
                    if total > 0:
                        # 有特征库时严格闭合：正、反样本都要存在，且推理失败拒绝。
                        feat_ok = (feat_pos >= FEATURE_THRESHOLD and
                                   feat_neg >= -0.99 and
                                   feat_pos - feat_neg >= FEATURE_MARGIN)
                else:
                    feat_ok = False

            # ---- 采集命令（仅采集模式）----
            # 裁剪方式与检测一致：动态颜色框+相对外扩。
            if engine is not None and (_cmd_cap_pos or _cmd_cap_neg):
                if _mode != "capture":
                    _cmd_cap_pos = _cmd_cap_neg = False
                    print("当前是识别模式：请先 mode capture 再采集")
                else:
                    want_pos = _cmd_cap_pos
                    _cmd_cap_pos = _cmd_cap_neg = False
                    if crop is None:
                        print("采集失败：当前没有命中色块，"
                              "请先把圆柱放入画面让颜色框出现")
                    else:
                        gc.collect()
                        # 采集失败同样升级为致命错误，由外层 finally 统一清理。
                        vec = engine.extract(img, crop[0], crop[1],
                                             crop[2], crop[3])
                        if vec is not None:
                            save_feature("pos" if want_pos else "neg", vec)
                            del vec
                        else:
                            print("特征提取失败")
                        gc.collect()

            # ---- 滞回状态机（仅识别模式）----
            if _mode == "detect":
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

                # ---- 单行输出：两级判定分开写明 ----
                # L1=颜色级(面积/密度/宽高比门控)；L2=特征级(正反样本比对)
                if not frame_ok:
                    l2_state = "--"        # 颜色没过，特征没跑
                elif engine is None or not _db_files():
                    l2_state = "SKIP"      # 特征级不可用/无样本，放行
                elif feat_ok:
                    l2_state = "OK"
                else:
                    l2_state = "FAIL"      # 颜色过、特征拒绝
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

            # ---- 显示 ----
            show_this_frame = (display_on and
                               frame_count % max(1, DISPLAY_INTERVAL_FRAMES)
                               == 0)
            if show_this_frame:
                try:
                    if _mode == "capture":
                        # 采集视图：色块框(绿) + 裁剪框(红粗线)
                        if best_rect is not None:
                            bx, by, bw, bh = best_rect
                            img.draw_rectangle(bx, by, bw, bh,
                                               color=(0, 255, 0), thickness=2)
                        if crop is not None:
                            cx, cy, cw, ch = crop
                            img.draw_rectangle(cx, cy, cw, ch,
                                               color=(255, 0, 0), thickness=3)
                            img.draw_string_advanced(
                                cx, max(0, cy - 24), 22, "CROP",
                                color=(255, 0, 0))
                        img.draw_string_advanced(
                            8, 8, 22,
                            "CAPTURE fixed320 pos=%d neg=%d"
                            % (sum(1 for n in _db_files()
                                   if n.startswith("pos_")),
                               sum(1 for n in _db_files()
                                   if n.startswith("neg_"))),
                            color=(255, 255, 0))
                        Display.show_image(img, 0, 0)
                    elif SHOW_DISPLAY:
                        color = (0, 255, 0) if present else (0, 0, 255)
                        if best_rect is not None:
                            bx, by, bw, bh = best_rect
                            img.draw_rectangle(bx, by, bw, bh, color=color,
                                               thickness=3)
                        img.draw_string_advanced(
                            8, 8, 24,
                            "P%d r=%.3f pos=%.2f" % (1 if present else 0,
                                                     ratio, feat_pos),
                            color=color)
                        Display.show_image(img, 0, 0)
                except Exception:
                    pass

            # 采集模式的心跳（识别模式心跳已在上面的单行输出里）
            if _mode == "capture" and frame_count % PRINT_EVERY_N == 0:
                print("CAP | r=%.3f blobs=%d pos=%d neg=%d | fps=%.1f"
                      % (ratio, len(blobs),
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
