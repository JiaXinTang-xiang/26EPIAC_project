"""数字 OCR 测试脚本（PP-OCR 路线，不参与竞赛主流程）。

用法：改下方 ======= 测试配置 ======= 常量，然后在 MaixCAM Pro 上运行：
    python test_digit_ocr.py

使用 MaixPy 内置 PP-OCR（PaddleOCR 移植，NPU 推理），要求固件 >= 4.6，
模型文件 /root/models/pp_ocr.mud（新版固件自带，或从 MaixHub 模型库下载）。

摄像头分辨率/格式跟随 OCR 模型输入要求（ocr.input_width/height/format）。
屏幕显示：文本框（黄色=全部检出，绿色=命中的 1/2/3）+ 识别字符串 + FPS。
退出：Ctrl+C。
"""
import time

from maix import camera, display, image, nn, app

# =============================================================================
# 测试配置（每次人工修改这里，改完直接运行）
# =============================================================================
MODEL_PATH = "/root/models/pp_ocr.mud"   # PP-OCR 模型
FILTER_123 = True        # True=只对 "1"/"2"/"3" 画绿框并显示；False=全部文本都显示
DRAW_ALL = True          # True=未命中的文本框也画（黄色细线），看误检用
SHOW_FPS = True          # 屏幕左上角显示 FPS
# =============================================================================


def main():
    try:
        ocr = nn.PP_OCR(MODEL_PATH)
    except Exception as exc:
        print("PP-OCR 模型加载失败: %s" % exc)
        print("请检查: 1) 固件版本 >= 4.6  2) %s 是否存在" % MODEL_PATH)
        return

    # 摄像头分辨率/格式跟随模型输入要求
    cam = camera.Camera(ocr.input_width(), ocr.input_height(),
                        ocr.input_format())
    cam.skip_frames(20)
    disp = display.Display()
    print("数字 OCR 测试(PP-OCR): 输入 %dx%d，FILTER_123=%s，Ctrl+C 退出..."
          % (ocr.input_width(), ocr.input_height(), FILTER_123))

    frames = 0
    loop_start = time.time()

    try:
        while not app.need_exit():
            img = cam.read()
            frames += 1

            objs = ocr.detect(img)

            hits = 0
            for obj in objs:
                text = obj.char_str()
                box = obj.box

                # 命中判定：整串是 1/2/3（允许首尾空白）；FILTER_123=False 时全部命中
                hit = (not FILTER_123 or
                       text.strip() in ("1", "2", "3"))
                if hit:
                    hits += 1
                    color = image.COLOR_GREEN
                    img.draw_keypoints(box.to_list(), color, 4, -1, 1)
                    img.draw_string(box.x4, box.y4, text, color)
                elif DRAW_ALL:
                    # 未命中：黄色细框，看 PP-OCR 都把什么当成了文本
                    img.draw_keypoints(box.to_list(), image.COLOR_YELLOW, 2, -1, 1)
                    img.draw_string(box.x4, box.y4, text, image.COLOR_YELLOW)

            # 顶部信息行
            info = "hits=%d" % hits
            if SHOW_FPS:
                elapsed = time.time() - loop_start
                fps = frames / elapsed if elapsed > 0 else 0.0
                info += "  FPS=%.1f" % fps
            img.draw_string(4, 4, info, image.COLOR_GREEN)

            disp.show(img)
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，停止")
    finally:
        del cam
        del disp


if __name__ == "__main__":
    main()
