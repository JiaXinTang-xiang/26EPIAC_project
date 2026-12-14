"""六色 LAB 识别 + 单圆台顶面椭圆检测测试。

流程：
  MIPI 摄像头 320x240
  -> 160x120 LAB 掩膜（每帧计算六种颜色）
  -> 选择 TARGET_COLOR 的掩膜做最大连通域/椭圆拟合
  -> 屏幕左右并排显示：检测结果 + 颜色掩膜

这是一个标定测试程序，不依赖主项目。每次运行前修改 TARGET_COLOR，
并根据实测点修改 LAB_PROFILES 中对应颜色的 center。对于 3D 打印件，
通常让 L 的容差大一些，让 a/b 的容差相对小一些，可以吸收粗糙面和高光
带来的亮度变化，同时避免颜色串扰。
"""
import time

import cv2
import numpy as np

from maix import camera, display, image as maix_image


# =============================================================================
# 测试配置（每次人工修改这里，改完直接运行）
# =============================================================================
TARGET_COLOR = 1       # 1 红 2 黄 3 蓝 4 绿 5 黑 6 浅蓝
MORPHOLOGY = True      # 去除散点，并连接粗糙表面的明暗碎片
SHOW_ALL_COLOR_COUNT = True
DISPLAY_LAYOUT = "side_by_side"  # 当前屏幕上显示左：检测，右：掩膜
GUIDE_DEADZONE = 5       # 目标中心落在画面中心 +/- 此值时显示 CENTERED

# 椭圆候选过滤（单位是 160x120 检测图像像素）
MIN_AREA = 18
AXIS_MIN = 6
AXIS_MAX = 125
MIN_CIRCULARITY = 0.40
MIN_FILL_RATIO = 0.45
MIN_ASPECT_RATIO = 0.25

W, H, FPS = 320, 240, 30
DW, DH = 160, 120


# OpenCV LAB 范围：L/a/b 均为 0~255，a/b 已包含 +128 偏移。
# center 是一个实测点；tol 是该点周围允许的 +/- 范围。
# 以下值来自补光后的 color_calibration_lab.json；范围按 low/high 对称化为
# center/tol，以与主程序 make_lab_mask() 保持一致。
LAB_PROFILES = {
    1: {"name": "RED", "center": (98, 176, 152), "tol": (33, 18, 13),
        "draw": (0, 0, 255)},
    2: {"name": "YELLOW", "center": (167, 118, 178), "tol": (45, 8, 21),
        "draw": (0, 255, 255)},
    3: {"name": "BLUE", "center": (65, 153, 81), "tol": (25, 16, 22),
        "draw": (255, 0, 0)},
    4: {"name": "GREEN", "center": (125, 90, 159), "tol": (50, 16, 15),
        "draw": (0, 255, 0)},
    5: {"name": "BLACK", "center": (56, 129, 128), "tol": (29, 4, 5),
        "draw": (255, 255, 255)},
    6: {"name": "LIGHT_BLUE", "center": (121, 123, 102), "tol": (41, 6, 12),
        "draw": (255, 255, 0)},
}


def make_lab_mask(lab, profile):
    """使用中心值/容差生成 LAB 掩膜。"""
    center = np.asarray(profile["center"], dtype=np.int16)
    tol = np.asarray(profile["tol"], dtype=np.int16)
    low = np.clip(center - tol, 0, 255).astype(np.uint8)
    high = np.clip(center + tol, 0, 255).astype(np.uint8)
    mask = cv2.inRange(lab, low, high)

    if MORPHOLOGY:
        open_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        close_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, open_k)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, close_k)
    return mask


def _ellipse_edge_support(mask, cx, cy, axis_a, axis_b, angle_deg):
    """检查拟合椭圆周附近是否大部分落在颜色区域。"""
    angles = np.linspace(0.0, 2.0 * np.pi, 36, endpoint=False)
    h, w = mask.shape[:2]
    angle = np.deg2rad(angle_deg)
    cos_a, sin_a = np.cos(angle), np.sin(angle)
    hit = 0
    for theta in angles:
        ex = axis_a * np.cos(theta)
        ey = axis_b * np.sin(theta)
        px = cx + ex * cos_a - ey * sin_a
        py = cy + ex * sin_a + ey * cos_a
        found = False
        for delta in (-1, 0, 1):
            # 沿法向附近取样，容忍掩膜边缘有 1~2 像素缺口。
            x = int(round(px + delta * np.cos(theta)))
            y = int(round(py + delta * np.sin(theta)))
            if 0 <= x < w and 0 <= y < h and mask[y, x] > 0:
                found = True
                break
        hit += int(found)
    return hit / float(len(angles))


def find_single_circle(mask):
    """在颜色掩膜中找一个最可信的圆台顶面椭圆。

    返回：(cx, cy, axis_a, axis_b, angle, area, circularity, fill_ratio,
           aspect_ratio, support)，轴长为半轴。
    """
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    best = None
    best_score = -1.0

    for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:12]:
        area = float(cv2.contourArea(contour))
        if area < MIN_AREA or len(contour) < 5:
            continue
        perimeter = float(cv2.arcLength(contour, True))
        if perimeter <= 1e-6:
            continue
        circularity = 4.0 * np.pi * area / (perimeter * perimeter)

        try:
            (cx, cy), (diam_a, diam_b), angle = cv2.fitEllipse(contour)
        except cv2.error:
            continue
        axis_a, axis_b = 0.5 * float(diam_a), 0.5 * float(diam_b)
        if not AXIS_MIN <= min(axis_a, axis_b) <= AXIS_MAX:
            continue
        ellipse_area = np.pi * axis_a * axis_b
        fill_ratio = area / max(1.0, ellipse_area)
        if circularity < MIN_CIRCULARITY or fill_ratio < MIN_FILL_RATIO:
            continue

        aspect_ratio = min(axis_a, axis_b) / max(axis_a, axis_b)
        if aspect_ratio < MIN_ASPECT_RATIO:
            continue

        support = _ellipse_edge_support(mask, cx, cy, axis_a, axis_b, angle)
        score = (2.0 * circularity + 1.5 * fill_ratio +
                 0.8 * aspect_ratio + 0.7 * support +
                 0.002 * min(area, 300.0))
        if score > best_score:
            best_score = score
            best = (float(cx), float(cy), axis_a, axis_b, float(angle), area,
                    circularity, fill_ratio, aspect_ratio, support)
    return best


def draw_detection_view(small, mask, profile, circle, counts, fps):
    """绘制左侧检测结果面板。"""
    view = small.copy()
    draw = tuple(int(v) for v in profile["draw"])
    name = profile["name"]

    cv2.putText(view, "%s  FPS %.1f" % (name, fps), (2, 11),
                cv2.FONT_HERSHEY_SIMPLEX, 0.34, draw, 1)
    if SHOW_ALL_COLOR_COUNT:
        text = " ".join("%s:%d" % (LAB_PROFILES[i]["name"][:2], counts[i])
                        for i in sorted(LAB_PROFILES))
        cv2.putText(view, text, (2, 22), cv2.FONT_HERSHEY_SIMPLEX,
                    0.28, (255, 255, 255), 1)

    # 参考点固定在画面中心；目标椭圆中心偏离它时给出移动方向。
    frame_center = (DW // 2, DH // 2)
    cv2.drawMarker(view, frame_center, (255, 255, 255), cv2.MARKER_CROSS, 11, 1)
    if circle is None:
        cv2.putText(view, "NO ELLIPSE", (2, DH - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, draw, 1)
        return view

    cx, cy, axis_a, axis_b, angle, area, circularity, fill_ratio, aspect_ratio, support = circle
    center = (int(round(cx)), int(round(cy)))
    cv2.ellipse(view, center, (int(round(axis_a)), int(round(axis_b))),
                angle, 0, 360, draw, 2)
    cv2.drawMarker(view, center, draw, cv2.MARKER_CROSS, 9, 2)
    dx, dy = center[0] - frame_center[0], center[1] - frame_center[1]
    if abs(dx) <= GUIDE_DEADZONE and abs(dy) <= GUIDE_DEADZONE:
        guide = "CENTERED"
    else:
        # 目标在图像右侧时，相机应向左移，反之亦然；上下同理。
        horizontal = "CAM LEFT" if dx > GUIDE_DEADZONE else ("CAM RIGHT" if dx < -GUIDE_DEADZONE else "")
        vertical = "CAM UP" if dy > GUIDE_DEADZONE else ("CAM DOWN" if dy < -GUIDE_DEADZONE else "")
        guide = "MOVE %s%s" % (horizontal, ("+" + vertical) if horizontal and vertical else vertical)
    cv2.line(view, frame_center, center, (255, 255, 255), 1)
    cv2.putText(view, guide, (2, DH - 35), cv2.FONT_HERSHEY_SIMPLEX, 0.34,
                (255, 255, 255), 1)
    cv2.putText(view, "C %d,%d a %.1f/%.1f" % (center[0], center[1], axis_a, axis_b),
                (2, DH - 24), cv2.FONT_HERSHEY_SIMPLEX, 0.27, draw, 1)
    cv2.putText(view, "circ %.2f fill %.2f" % (circularity, fill_ratio),
                (2, DH - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.28, draw, 1)
    return view


def draw_mask_view(mask, profile, circle):
    """绘制右侧颜色掩膜面板。命中区域使用目标颜色显示。"""
    draw = np.asarray(profile["draw"], dtype=np.uint8)
    view = np.zeros((DH, DW, 3), np.uint8)
    view[mask > 0] = draw
    cv2.putText(view, "%s MASK" % profile["name"], (2, 11),
                cv2.FONT_HERSHEY_SIMPLEX, 0.34, (255, 255, 255), 1)
    if circle is not None:
        cx, cy, axis_a, axis_b, angle = circle[:5]
        center = (int(round(cx)), int(round(cy)))
        cv2.ellipse(view, center, (int(round(axis_a)), int(round(axis_b))),
                    angle, 0, 360, (255, 255, 255), 1)
    return view


def fit_display(canvas):
    """按比例放入 320x240 屏幕，空余区域填黑，避免圆被拉伸。"""
    ch, cw = canvas.shape[:2]
    scale = min(float(W) / cw, float(H) / ch)
    out_w = max(1, int(round(cw * scale)))
    out_h = max(1, int(round(ch * scale)))
    resized = cv2.resize(canvas, (out_w, out_h), interpolation=cv2.INTER_NEAREST)
    out = np.zeros((H, W, 3), np.uint8)
    x0 = (W - out_w) // 2
    y0 = (H - out_h) // 2
    out[y0:y0 + out_h, x0:x0 + out_w] = resized
    return out


def main():
    if TARGET_COLOR not in LAB_PROFILES:
        raise ValueError("TARGET_COLOR 必须是 1~6")

    cam = camera.Camera(W, H, maix_image.Format.FMT_BGR888,
                        fps=FPS, buff_num=1)
    cam.skip_frames(15)
    disp = display.Display()
    profile = LAB_PROFILES[TARGET_COLOR]
    print("LAB 六色+单圆测试: TARGET_COLOR=%d (%s), Ctrl+C 退出..."
          % (TARGET_COLOR, profile["name"]))
    print("center=%s tol=%s" % (profile["center"], profile["tol"]))

    frames = 0
    start = time.time()
    try:
        while True:
            frame = maix_image.image2cv(cam.read(), ensure_bgr=False,
                                        copy=False)
            small = cv2.resize(frame, (DW, DH), interpolation=cv2.INTER_AREA)
            lab = cv2.cvtColor(small, cv2.COLOR_BGR2LAB)

            masks = {}
            counts = {}
            for color_id, color_profile in LAB_PROFILES.items():
                color_mask = make_lab_mask(lab, color_profile)
                masks[color_id] = color_mask
                counts[color_id] = int(cv2.countNonZero(color_mask))

            target_mask = masks[TARGET_COLOR]
            circle = find_single_circle(target_mask)
            frames += 1
            elapsed = max(1e-6, time.time() - start)
            fps = frames / elapsed

            detect_view = draw_detection_view(
                small, target_mask, profile, circle, counts, fps)
            mask_view = draw_mask_view(target_mask, profile, circle)
            if DISPLAY_LAYOUT == "side_by_side":
                combined = np.hstack((detect_view, mask_view))
                out = fit_display(combined)
            else:
                out = fit_display(detect_view)
            disp.show(maix_image.cv2image(out, bgr=True, copy=False))
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，停止")
    finally:
        del cam
        del disp


if __name__ == "__main__":
    main()
