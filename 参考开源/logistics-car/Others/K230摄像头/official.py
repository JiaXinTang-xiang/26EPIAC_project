'''
实验名称：物体自分类学习
实验平台：01Studio CanMV K230
教程：wiki.01studio.cc
说明：意外中断或重新采集需要将"/sdcard/examples/utils/"目录下的"features"文件夹删除。
说明：可以通过display="xxx"参数选择"hdmi"、"lcd3_5"(3.5寸mipi屏)或"lcd2_4"(2.4寸mipi屏)显示方式
'''

from libs.AI2D import Ai2d

# USB 版本不使用官方旧版 PipeLine；部分固件没有 imageline 模块。
# 下面的兼容占位仅供文件中保留的旧参考代码解析，USB 入口不会调用它们。
PipeLine = None
class AIBase(object):
    pass
class ScopedTiming(object):
    def __init__(self, *args, **kwargs):
        pass
    def __enter__(self):
        return self
    def __exit__(self, *args):
        return False
import os
import ujson
from media.media import *
from media.display import *
from media.uvc import UVC
from nonai2d import CSC
from machine import Pin, FPIOA
from time import *
import nncase_runtime as nn
import ulab.numpy as np
import time
import utime
import image
import random
import gc
import sys
import aicube


try:
    import _thread as thread
except ImportError:
    import thread

key_node = 0 # 终端命令触发：输入 cap 开始采集，stop 停止采集
cmd_queue = None

def command_loop():
    global key_node
    print("终端命令: cap=开始当前类别采集, stop=停止采集, next=下一类别")
    while True:
        try:
            cmd = str(input()).strip().lower()
        except BaseException:
            break
        if cmd in ("cap", "a", "start"):
            key_node = 1
            print("开始采集")
        elif cmd in ("stop", "s"):
            key_node = 0
            print("停止采集")
        elif cmd == "next":
            key_node = 0
            print("当前采集完成后可继续下一类别")
        else:
            print("用法: cap / stop / next")

# 自定义自学习类
class SelfLearningApp(AIBase):

    def __init__(self,kmodel_path,model_input_size,labels,top_k,threshold,database_path,rgb888p_size=[224,224],display_size=[1920,1080],debug_mode=0):
        super().__init__(kmodel_path,model_input_size,rgb888p_size,debug_mode)
        self.kmodel_path=kmodel_path
        # 模型输入分辨率
        self.model_input_size=model_input_size
        self.labels=labels
        self.database_path=database_path
        # sensor给到AI的图像分辨率
        self.rgb888p_size=[ALIGN_UP(rgb888p_size[0],16),rgb888p_size[1]]
        # 显示分辨率
        self.display_size=[ALIGN_UP(display_size[0],16),display_size[1]]
        self.debug_mode=debug_mode
        # 识别阈值
        self.threshold = threshold
        # 选择top_k个相似度大于阈值的结果类别
        self.top_k = top_k
        #对应类别注册特征数量
        self.features= [2 for i in range(len(labels))]

        #注册单个特征中途间隔帧数
        self.time_one=60
        self.time_all = 0
        self.time_now = 0
        # 类别索引
        self.category_index = 0
        # 特征化部分剪切宽高
        self.crop_w = 400
        self.crop_h = 400
        # crop的位置
        self.crop_x = self.rgb888p_size[0] / 2.0 - self.crop_w / 2.0
        self.crop_y = self.rgb888p_size[1] / 2.0 - self.crop_h / 2.0
        self.crop_x_osd=0
        self.crop_y_osd=0
        self.crop_w_osd=0
        self.crop_h_osd=0
        # Ai2d实例，用于实现模型预处理
        self.ai2d=Ai2d(debug_mode)
        # 设置Ai2d的输入输出格式和类型
        self.ai2d.set_ai2d_dtype(nn.ai2d_format.NCHW_FMT,nn.ai2d_format.NCHW_FMT,np.uint8, np.uint8)
        self.data_init()

    # 配置预处理操作，这里使用了crop和resize，Ai2d支持crop/shift/pad/resize/affine，具体代码请打开/sdcard/libs/AI2D.py查看
    def config_preprocess(self,input_image_size=None):
        with ScopedTiming("set preprocess config",self.debug_mode > 0):
            # 初始化ai2d预处理配置，默认为sensor给到AI的尺寸，您可以通过设置input_image_size自行修改输入尺寸
            ai2d_input_size=input_image_size if input_image_size else self.rgb888p_size
            self.ai2d.crop(int(self.crop_x),int(self.crop_y),int(self.crop_w),int(self.crop_h))
            self.ai2d.resize(nn.interp_method.tf_bilinear, nn.interp_mode.half_pixel)
            self.ai2d.build([1,3,ai2d_input_size[1],ai2d_input_size[0]],[1,3,self.model_input_size[1],self.model_input_size[0]])

    # 自定义当前任务的后处理
    def postprocess(self,results):
        with ScopedTiming("postprocess",self.debug_mode > 0):
            return results[0][0]

    # 绘制结果，绘制特征采集框和特征分类框
    def draw_result(self,pl,feature):
        global key_node
        pl.osd_img.clear()
        with ScopedTiming("display_draw",self.debug_mode >0):
            pl.osd_img.draw_rectangle(self.crop_x_osd,self.crop_y_osd, self.crop_w_osd, self.crop_h_osd, color=(255, 255, 0, 255), thickness = 4)
            if (self.category_index < len(self.labels)):
                if key_node == 0:
                    pl.osd_img.draw_string_advanced(50, self.crop_y_osd-50, 30,"请将物品["+self.labels[self.category_index]+"]放入框,按键开始特征采集：", color=(255,255,0,0))
                if key_node == 1:
                    self.time_now += 1
                    pl.osd_img.draw_string_advanced(50, self.crop_y_osd-50, 30,"物品特征采集中："+self.labels[self.category_index] + "_" + str(int(self.time_now-1) // self.time_one) + ".bin", color=(255,255,0,0))
                    with open(self.database_path + self.labels[self.category_index] + "_" + str(int(self.time_now-1) // self.time_one) + ".bin", 'wb') as f:
                        f.write(feature.tobytes())
                    if (self.time_now // self.time_one == self.features[self.category_index]):
                        self.category_index += 1
                        self.time_all -= self.time_now
                        self.time_now = 0
                        key_node = 0 #第一个物品识别完成，清空按键标志位
            else:
                results_learn = []
                list_features = os.listdir(self.database_path)
                for feature_name in list_features:
                    with open(self.database_path + feature_name, 'rb') as f:
                        data = f.read()
                    save_vec = np.frombuffer(data, dtype=np.float)
                    score = self.getSimilarity(feature, save_vec)
                    if (score > self.threshold):
                        res = feature_name.split("_")
                        is_same = False
                        for r in results_learn:
                            if (r["category"] ==  res[0]):
                                if (r["score"] < score):
                                    r["bin_file"] = feature_name
                                    r["score"] = score
                                is_same = True
                        if (not is_same):
                            if(len(results_learn) < self.top_k):
                                evec = {}
                                evec["category"] = res[0]
                                evec["score"] = score
                                evec["bin_file"] = feature_name
                                results_learn.append( evec )
                                results_learn = sorted(results_learn, key=lambda x: -x["score"])
                            else:
                                if( score <= results_learn[self.top_k-1]["score"] ):
                                    continue
                                else:
                                    evec = {}
                                    evec["category"] = res[0]
                                    evec["score"] = score
                                    evec["bin_file"] = feature_name
                                    results_learn.append( evec )
                                    results_learn = sorted(results_learn, key=lambda x: -x["score"])
                                    results_learn.pop()
                draw_y = 0
                for r in results_learn:
                    pl.osd_img.draw_string_advanced( 0 , draw_y,50,r["category"] + " : " + str(r["score"]), color=(255,255,0,0))
                    draw_y += 50

    #数据初始化
    def data_init(self):
        try:
            os.mkdir(self.database_path)
        except OSError:
            # 官方例程重复运行时目录通常已经存在，不能因此中止启动。
            pass
        self.crop_x_osd = int(self.crop_x / self.rgb888p_size[0] * self.display_size[0])
        self.crop_y_osd = int(self.crop_y / self.rgb888p_size[1] * self.display_size[1])
        self.crop_w_osd = int(self.crop_w / self.rgb888p_size[0] * self.display_size[0])
        self.crop_h_osd = int(self.crop_h / self.rgb888p_size[1] * self.display_size[1])
        for i in range(len(self.labels)):
            for j in range(self.features[i]):
                self.time_all += self.time_one

    # 获取两个特征向量的相似度
    def getSimilarity(self,output_vec,save_vec):
        tmp = sum(output_vec * save_vec)
        mold_out = np.sqrt(sum(output_vec * output_vec))
        mold_save = np.sqrt(sum(save_vec * save_vec))
        return tmp / (mold_out * mold_save)


if False and __name__=="__main__":

    print("WARNING: official.py uses the board Sensor, not a USB UVC camera.")
    print("For USB camera capture, use feature_capture.py.")

    # 显示模式，可以选择"hdmi"、"lcd3_5"(3.5寸mipi屏)和"lcd2_4"(2.4寸mipi屏)

    display="lcd3_5"

    if display=="hdmi":
        display_mode='hdmi'
        display_size=[1920,1080]
        rgb888p_size = [1920, 1080]

    elif display=="lcd3_5":
        display_mode= 'st7701'
        display_size=[800,480]
        rgb888p_size = [1920, 1080]

    elif display=="lcd2_4":
        display_mode= 'st7701'
        display_size=[640,480]
        rgb888p_size = [1280, 960] #2.4寸屏摄像头画面比例为4:3

    # 模型路径
    kmodel_path="/sdcard/examples/kmodel/recognition.kmodel"
    database_path="/sdcard/examples/utils/features/" #重复运行需要将这个文件夹删除
    # 其它参数设置

    model_input_size=[224,224]

    labels=["苹果","香蕉","葡萄"]

    top_k=3
    threshold=0.5

    # 初始化PipeLine
    pl=PipeLine(rgb888p_size=rgb888p_size,display_size=display_size,display_mode=display_mode)

    pl.create(Sensor(width=rgb888p_size[0], height=rgb888p_size[1]))  # 创建PipeLine实例

    # 初始化自学习实例
    sl=SelfLearningApp(kmodel_path,model_input_size=model_input_size,labels=labels,top_k=top_k,threshold=threshold,database_path=database_path,rgb888p_size=rgb888p_size,display_size=display_size,debug_mode=0)
    sl.config_preprocess()
    thread.start_new_thread(command_loop, ())
    print("已启动终端控制：输入 cap 开始采集，stop 停止采集")

    clock = time.clock()

    while True:
        clock.tick()

        # 采集由串口终端 command_loop 控制，不再依赖板载按键。

        img=pl.get_frame() # 获取当前帧数据
        res=sl.run(img) # 推理当前帧
        sl.draw_result(pl,res) # 绘制结果到PipeLine的osd图像
        print(res)  # 打印结果
        pl.show_image() # 显示当前的绘制结果
        gc.collect()

        print(clock.fps()) #打印帧率


# USB-UVC entry point. The original Sensor/PipeLine example is kept above for
# reference, but is disabled because this board is connected to a USB camera.
###############################################################################
# USB-UVC 版本的官方自学习例程
#
# 这里保留官方例程的类别采集、特征库和余弦相似度逻辑，但图像输入改为
# UVC + CSC。该入口是独立的官方自学习程序。
###############################################################################
USB_WIDTH = 640
USB_HEIGHT = 480
USB_FPS = 30
# 与官方 Sensor 例程一致的固定特征窗口。
USB_CROP_W = 400
USB_CROP_H = 400
USB_MODEL = "/sdcard/examples/kmodel/recognition.kmodel"
USB_DB = "/sdcard/examples/utils/features/"
USB_LABELS = ["苹果", "香蕉", "葡萄"]
USB_FEATURES_PER_LABEL = 2
USB_SAMPLE_INTERVAL = 60
USB_THRESHOLD = 0.5

# 官方例程原本使用 GPIO21 的 usr 用户键；USB 版本保持同一按键行为。
USR_KEY_GPIO = 21
_usb_capture = False
_usb_label = 0


def _init_usr_key():
    fpioa = FPIOA()
    fpioa.set_function(USR_KEY_GPIO, FPIOA.GPIO21)
    key = Pin(USR_KEY_GPIO, Pin.IN, Pin.PULL_UP)
    print("usr 按键就绪: GPIO%d（低电平触发）" % USR_KEY_GPIO)
    return key


def _usr_pressed(key):
    if key.value() != 0:
        return False
    time.sleep_ms(10)
    if key.value() != 0:
        return False
    while key.value() == 0:
        time.sleep_ms(10)
    return True


def _usb_open():
    plugin, devname = UVC.probe()
    wait_ms = 0
    while not plugin and wait_ms < 5000:
        time.sleep_ms(100)
        wait_ms += 100
        plugin, devname = UVC.probe()
    if not plugin:
        raise RuntimeError("未检测到 USB 摄像头（UVC）")
    print("USB 摄像头: %s" % devname)

    # 必须优先读取摄像头真实模式。很多 720P 摄像头不支持手动构造的
    # 640x480@30 模式，但支持列表中的 1280x720/MJPEG 等模式。
    try:
        modes = UVC.list_video_mode()
    except BaseException as exc:
        modes = []
        print("读取 USB 模式列表失败: %s" % exc)
    print("摄像头支持的模式:")
    for i, mode in enumerate(modes):
        print("  %d: %s" % (i, mode))

    selected = None
    formats = ("FORMAT_MJPEG", "FORMAT_YUY2", "FORMAT_UYVY", "FORMAT_NV12", "FORMAT_I420")
    for name in formats:
        fourcc = getattr(UVC, name, None)
        if fourcc is None:
            continue
        try:
            ok, mode = UVC.select_video_mode(
                UVC.video_mode(USB_WIDTH, USB_HEIGHT, fourcc, USB_FPS))
            if ok:
                selected = mode
                break
        except BaseException as exc:
            print("尝试 %s 失败: %s" % (name, exc))

    # 目标分辨率失败时，使用驱动列出的第一种真实模式。
    if selected is None and modes:
        try:
            ok, mode = UVC.select_video_mode(modes[0])
            if ok:
                selected = mode
        except BaseException as exc:
            print("选择摄像头默认模式失败: %s" % exc)
    if selected is None:
        raise RuntimeError("USB摄像头没有可用的视频模式（请查看上面的模式列表）")

    width = int(getattr(selected, "width", USB_WIDTH) or USB_WIDTH)
    height = int(getattr(selected, "height", USB_HEIGHT) or USB_HEIGHT)
    fourcc = getattr(selected, "fourcc", None)
    fps = getattr(selected, "fps", None)
    print("协商模式: %dx%d fourcc=%s fps=%s" % (width, height, fourcc, fps))
    if not UVC.start(cvt=True):
        raise RuntimeError("UVC.start 失败")
    return width, height


def _usb_snapshot(csc):
    for _ in range(20):
        try:
            frame = UVC.snapshot()
            if frame is not None:
                image_obj = csc.convert(frame)
                if image_obj is not None:
                    return image_obj
        except BaseException:
            pass
        time.sleep_ms(2)
    return None


class _USBFeatureEngine:
    def __init__(self):
        print("[official] 加载特征模型: %s" % USB_MODEL)
        self.kpu = nn.kpu()
        self.kpu.load_kmodel(USB_MODEL)
        self.ai2d = Ai2d(0)
        self.ai2d.set_ai2d_dtype(nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT,
                                 np.uint8, np.uint8)
        self.ai2d.resize(nn.interp_method.tf_bilinear, nn.interp_mode.half_pixel)
        # 新版固件 build() 只负责配置，返回 None；直接调用 run()。
        self.ai2d.build([1, 3, USB_CROP_H, USB_CROP_W], [1, 3, 224, 224])
        print("[official] Ai2d/KPU 就绪")

    def extract(self, image_obj, x, y):
        patch = image_obj.copy(roi=(int(x), int(y), USB_CROP_W, USB_CROP_H))
        rgb = patch.to_rgb888().to_numpy_ref()
        h, w = rgb.shape[0], rgb.shape[1]
        chw = rgb.reshape((h * w, 3)).transpose().reshape((3, h, w))
        inp = np.zeros((1, 3, USB_CROP_H, USB_CROP_W), dtype=np.uint8)
        inp[0, :, :h, :w] = chw
        print("[official] Ai2d.run")
        output = self.ai2d.run(inp)
        self.kpu.set_input_tensor(0, output)
        self.kpu.run()
        result = self.kpu.get_output_tensor(0).to_numpy()
        return np.array(result.reshape(-1), dtype=np.float32)

    def deinit(self):
        for obj in (self.ai2d, self.kpu):
            try:
                fn = getattr(obj, "deinit", None)
                if fn is not None:
                    fn()
            except BaseException:
                pass


def _usb_crop(width, height, rect):
    if width < USB_CROP_W or height < USB_CROP_H:
        return None
    # 官方例程使用固定中心窗口；USB 版本只替换图像输入，不增加颜色门控。
    x = (width - USB_CROP_W) // 2
    y = (height - USB_CROP_H) // 2
    return x, y


def _usb_save(label, vec):
    try:
        os.mkdir(USB_DB)
    except OSError:
        pass
    names = [n for n in os.listdir(USB_DB) if n.startswith(label + "_") and n.endswith(".bin")]
    path = USB_DB + label + "_" + str(len(names)) + ".bin"
    with open(path, "wb") as stream:
        stream.write(np.array(vec, dtype=np.float32).tobytes())
    print("[official] 已保存 %s" % path)


def _usb_similarity(a, b):
    dot = float(np.sum(a * b))
    na = float(np.sqrt(np.sum(a * a)))
    nb = float(np.sqrt(np.sum(b * b)))
    return 0.0 if na < 1e-9 or nb < 1e-9 else dot / (na * nb)


def _usb_classify(vec):
    best = ("未知", -1.0)
    try:
        names = os.listdir(USB_DB)
    except OSError:
        names = []
    for name in names:
        if not name.endswith(".bin"):
            continue
        try:
            with open(USB_DB + name, "rb") as stream:
                other = np.frombuffer(stream.read(), dtype=np.float32)
            score = _usb_similarity(vec, other)
            if score > best[1]:
                best = (name.rsplit("_", 1)[0], score)
        except BaseException:
            pass
    return best


def _run_usb_official():
    global _usb_capture, _usb_label
    engine = None
    csc = None
    try:
        # 与项目中已验证的 USB 示例保持相同初始化顺序。
        Display.init(Display.VIRT, width=USB_WIDTH, height=USB_HEIGHT,
                     to_ide=True, fps=60)
        MediaManager.init()
        width, height = _usb_open()
        if (width, height) != (USB_WIDTH, USB_HEIGHT):
            print("显示尺寸按实际 USB 帧调整为 %dx%d" % (width, height))
        csc = CSC(CSC.PIXEL_FORMAT_RGB_565, max_width=width, max_height=height, buf_num=3)
        engine = _USBFeatureEngine()
        try:
            os.mkdir(USB_DB)
        except OSError:
            pass
        key = _init_usr_key()
        frame_no = 0
        saved = [0 for _ in USB_LABELS]
        last_sample = -USB_SAMPLE_INTERVAL
        print("== 官方物体自分类学习（USB摄像头）==")
        print("按 usr 采集当前类别；每类%d个样本后自动进入下一类别。" % USB_FEATURES_PER_LABEL)
        while True:
            os.exitpoint()
            frame_no += 1
            image_obj = _usb_snapshot(csc)
            if image_obj is None:
                continue
            crop = _usb_crop(width, height, None)
            if _usr_pressed(key):
                if crop is None:
                    print("usr 按键触发，但固定采集窗口不可用")
                else:
                    _usb_capture = True
                    print("usr 按键触发：采集 %s" % USB_LABELS[_usb_label])
            if (_usb_capture and crop is not None and
                    frame_no - last_sample >= USB_SAMPLE_INTERVAL and
                    saved[_usb_label] < USB_FEATURES_PER_LABEL):
                print("[official] 采集 %s %d/%d" %
                      (USB_LABELS[_usb_label], saved[_usb_label] + 1, USB_FEATURES_PER_LABEL))
                vec = engine.extract(image_obj, crop[0], crop[1])
                _usb_save(USB_LABELS[_usb_label], vec)
                saved[_usb_label] += 1
                last_sample = frame_no
                _usb_capture = False
                if saved[_usb_label] >= USB_FEATURES_PER_LABEL:
                    if _usb_label < len(USB_LABELS) - 1:
                        _usb_label += 1
                    print("当前类别采集完成，下一类别: %s" % USB_LABELS[_usb_label])
            if not _usb_capture and all(v >= USB_FEATURES_PER_LABEL for v in saved):
                if crop is not None and frame_no % 10 == 0:
                    vec = engine.extract(image_obj, crop[0], crop[1])
                    label, score = _usb_classify(vec)
                    print("识别: %s score=%.3f" % (label, score))
            try:
                if crop is not None:
                    image_obj.draw_rectangle(crop[0], crop[1], USB_CROP_W, USB_CROP_H,
                                             color=(255, 0, 0), thickness=2)
                Display.show_image(image_obj, 0, 0)
            except BaseException:
                pass
            del image_obj
            if frame_no % 60 == 0:
                gc.collect()
    except BaseException as exc:
        print("official.py 异常: %s" % exc)
    finally:
        if engine is not None:
            engine.deinit()
        try:
            UVC.stop()
        except BaseException:
            pass
        try:
            Display.deinit()
        except BaseException:
            pass
        if csc is not None:
            try:
                csc.destroy()
            except BaseException:
                pass
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        try:
            MediaManager.deinit()
        except BaseException:
            pass


if __name__ == "__main__":
    _run_usb_official()
