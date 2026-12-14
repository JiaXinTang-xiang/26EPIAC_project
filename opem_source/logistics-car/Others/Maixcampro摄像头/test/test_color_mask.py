"""六色掩码单独测试脚本（TRACK 模式颜色检测，不参与竞赛主流程）。

用法：改下方 ======= 测试配置 ======= 常量，然后在 MaixCAM Pro 上运行：
    python test_color_mask.py

HSV 阈值已与 main.py 的日志调整值同步；这是人工同步快照，不会自动读取 main.py。
LAB 阈值由人工标定（用户提供，OpenCV 的 a/b 已 +128 偏移到 0~255）。
摄像头固定 MIPI（主项目 TRACK 即 MIPI）；检测在 160x120 半分辨率上进行
（与主项目一致），显示时放大回 320x240。

屏幕显示：
  A. 掩码可视化（可选）：命中的像素染成该颜色
  B. 外接框 + 色名（可选）：每个连通域画外接矩形
退出：Ctrl+C。
"""
import time

import cv2
import numpy as np

from maix import camera, display, image as maix_image

# =============================================================================
# 测试配置（每次人工修改这里，改完直接运行）
# =============================================================================
COLOR_SPACE = "hsv"       # 本次日志阈值默认测 HSV；改 "lab" 时使用独立旧 LAB 表
TARGET_COLOR = 0          # 0=六色全部启用；1红 2黄 3蓝 4绿 5黑 6浅蓝
SHOW_MASK = True          # A. 掩码可视化：命中像素染成该颜色
SHOW_BOXES = True         # B. 外接框 + 色名标签
MORPHOLOGY = True         # material_mask 的开/闭运算（True=与主项目一致；False=原始掩码）
MIN_AREA = 18             # 连通域最小面积(半分辨率像素)，小于此不画框（0=不过滤）
DRAW_COLOR = (0, 255, 0)  # 外接框/色名/信息行的统一颜色(BGR 亮绿色)
# ============================== 原料区：排除底部车轮视野 ==============================
RAW_MATERIAL_ROI_BOTTOM_Y_PX = 180  # 原图 px，2..240；180 屏蔽底部 1/4，192 屏蔽 1/5，240 不屏蔽
# =============================================================================

W, H, FPS = 320, 240, 30          # MIPI 采集分辨率（主项目同款）
DW, DH = 160, 120                 # 检测分辨率（半分辨率，主项目同款）

# 主项目 main.py PROFILES：颜色名 / HSV 多段范围 / 画框颜色(BGR)
HSV_PROFILES = {
    # 1 红色：覆盖日志 H=175.8..178.1；保留跨 H 首尾的两段，并为明暗变化留余量。
    1: ("RED", [
        ((0, 110, 55), (8, 255, 220)),
        ((170, 110, 55), (179, 255, 220))], (0, 0, 255)),
    # 2 黄色：日志 H=24..25、S=255、V=182..205，收窄色相并抑制低饱和背景。
    2: ("YELLOW", [((20, 220, 155), (30, 255, 230))], (0, 255, 255)),
    # 3 蓝色：保留 H≈106 与 H=138.4 的记录；与浅蓝交叉时仍依赖 LAB/跟踪判别。
    3: ("BLUE", [((105, 80, 25), (142, 255, 175))], (255, 0, 0)),
    # 4 绿色：覆盖 H=45.8 与 H=68.7..69.5 两组记录，收紧无采样支持的外围范围。
    4: ("GREEN", [((40, 85, 45), (75, 220, 120))], (0, 255, 0)),
    # 5 黑色：日志 S=19..61；S 上限由 190 收至 100，排除日志中的暗蓝/暗绿代表值。
    5: ("BLACK", [((0, 0, 0), (179, 100, 72))], (255, 255, 255)),
    # 6 浅蓝：阴影段按 H=103.4..105.5、S=168..216、V=94..182 留余量。
    6: ("LIGHT_BLUE", [
        ((100, 145, 75), (108, 255, 210)),  # 阴影/实色段；少量蓝色日志仍在此范围内
        ((78, 15, 125), (118, 145, 255))],  # 无低饱和高光样本，沿用原高光段
        (255, 255, 0)),
}


# LAB 阈值（用户标定）。OpenCV 输出 L:0~255, a/b: 0~255（理论值 -128~127 已 +128 偏移），
# 下方 a/b 已换算为 OpenCV 偏移坐标；L 已从理论 0~100 缩放到 0~255。
# 未标定的颜色（黄/黑/浅蓝）暂用宽估计值，待实测后替换。
LAB_PROFILES = {
    #                     L          a(+128)     b(+128)
    1: ("RED",   [((0, 168, 138), (204, 208, 208))], (0, 0, 255)),
    3: ("BLUE",  [((0, 128, 0), (153, 255, 93))], (255, 0, 0)),
    4: ("GREEN", [((0, 8, 128), (204, 118, 158))], (0, 255, 0)),
    2: ("YELLOW", [((140, 113, 153), (199, 133, 173))], (0, 255, 255)),
    5: ("BLACK", [((0, 118, 118), (38, 138, 138))], (255, 255, 255)),
    6: ("LIGHT_BLUE", [((89, 108, 93), (140, 128, 108))], (255, 255, 0)),
}

PROFILES = HSV_PROFILES if COLOR_SPACE == "hsv" else LAB_PROFILES


# -----------------------------------------------------------------------------
# 掩码生成（与主项目 material_mask 一致；MORPHOLOGY=False 时只做 inRange）
# -----------------------------------------------------------------------------
def material_mask(hsv, ranges):
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for low, high in ranges:
        mask |= cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))
    if not MORPHOLOGY:
        return mask
    # 保留刚进入画面的小块物料碎片，再连通其受光/阴影面
    open_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    close_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, open_k)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, close_k)


# -----------------------------------------------------------------------------
# 主流程
# -----------------------------------------------------------------------------
def raw_material_roi_end(image_height):
    """把原图排除车轮的 Y 边界换算为输入图行数，向下取整且不拉伸画面。"""
    bottom_y = int(RAW_MATERIAL_ROI_BOTTOM_Y_PX)
    end = int(image_height) * bottom_y // H
    if not 2 <= bottom_y <= H or end < 1:
        # 配置错误直接报错，避免预览悄悄退回全幅识别。
        raise ValueError("RAW_MATERIAL_ROI_BOTTOM_Y_PX 必须在 2..%d 内" % H)
    return end


def raw_material_detection_view(image):
    """仅返回原料区上方识别视图；底部车轮不进入 HSV、LAB 或运动检测。"""
    return image[:raw_material_roi_end(image.shape[0]), :]


def main():
    cam = camera.Camera(W, H, maix_image.Format.FMT_BGR888,
                        fps=FPS, buff_num=1)
    cam.skip_frames(15)
    disp = display.Display()
    print("六色掩码测试: COLOR_SPACE=%s TARGET_COLOR=%d SHOW_MASK=%s "
          "SHOW_BOXES=%s MORPHOLOGY=%s MIN_AREA=%d，Ctrl+C 退出..."
          % (COLOR_SPACE, TARGET_COLOR, SHOW_MASK, SHOW_BOXES,
             MORPHOLOGY, MIN_AREA))

    try:
        while True:
            frame = maix_image.image2cv(cam.read(), ensure_bgr=False, copy=False)
            small = cv2.resize(frame, (DW, DH), interpolation=cv2.INTER_AREA)
            detection = raw_material_detection_view(small)
            if COLOR_SPACE == "lab":
                channel = cv2.cvtColor(detection, cv2.COLOR_BGR2LAB)
            else:
                channel = cv2.cvtColor(detection, cv2.COLOR_BGR2HSV)

            canvas = small.copy()          # 掩码可视化画布
            report = []                    # 屏幕信息行

            for color_id, (name, ranges, draw_color) in PROFILES.items():
                if TARGET_COLOR and color_id != TARGET_COLOR:
                    continue
                # 先在上方 ROI 内分割和形态学，再补零显示，避免黑色填充成为候选。
                roi_mask = material_mask(channel, ranges)
                mask = np.zeros((DH, DW), np.uint8)
                mask[:roi_mask.shape[0], :] = roi_mask

                # A. 掩码可视化：命中像素染成该颜色
                if SHOW_MASK and mask.any():
                    hit = mask > 0
                    canvas[hit] = canvas[hit] * 0.3 + np.array(draw_color) * 0.7

                # B. 外接框 + 色名
                if SHOW_BOXES:
                    count, labels, stats, _ = cv2.connectedComponentsWithStats(
                        mask, 8)
                    found = 0
                    for label in range(1, count):
                        x, y, w, h, area = map(int, stats[label])
                        if MIN_AREA and area < MIN_AREA:
                            continue
                        found += 1
                        cv2.rectangle(small, (x, y), (x + w, y + h),
                                      DRAW_COLOR, 1)
                        cv2.putText(small, name, (x, max(10, y - 2)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.32,
                                    DRAW_COLOR, 1)
                    report.append("%s:%d" % (name, found))

            # 屏幕信息行
            cv2.putText(small, " ".join(report) if report else "NO COLOR",
                        (2, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                        DRAW_COLOR, 1)

            # 掩码可视化叠加到画面
            if SHOW_MASK:
                small = cv2.addWeighted(canvas, 0.85, small, 0.15, 0)

            end = raw_material_roi_end(DH)
            if end < DH:
                small[end:, :] //= 3
                cv2.rectangle(small, (0, end), (DW - 1, end), (0, 165, 255), 1)
                cv2.putText(small, "RAW Y<%d" % RAW_MATERIAL_ROI_BOTTOM_Y_PX,
                            (2, min(DH - 3, end + 12)), cv2.FONT_HERSHEY_SIMPLEX,
                            0.30, (0, 165, 255), 1)
            out = cv2.resize(small, (W, H), interpolation=cv2.INTER_NEAREST)
            disp.show(maix_image.cv2image(out, bgr=True, copy=False))
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，停止")
    finally:
        del cam
        del disp


if __name__ == "__main__":
    main()
