"""六色物块阈值与拟合中心预览，支持 MaixVision 单文件运行。

使用方法：
1. 在下方 LAB_PROFILES 一次粘贴六色 center/tol；初始值沿用正式 main.py。
2. TARGET_COLOR=0 同时测六色，设为 1..6 则只测指定颜色。
3. 停止正式相机程序，在 MaixCamPro 上运行本文件。
4. 上方左侧显示轮廓、拟合椭圆和中心，右侧白色表示命中的颜色掩膜。
   下方 C 是原始 320x240 图像中心坐标，E 是相对夹爪标定点的像素误差。
5. 验证后将整张 LAB_PROFILES 复制回正式 main.py，再同步并重启正式程序。

每种颜色每帧显示一个最可信的椭圆；不使用历史中心填补漏检。
仅验证 LAB 阈值与完整顶面拟合，不模拟 TRACK 跟踪、HSV 回退或 STACK 补充。
本文件内嵌正式程序的 LAB 掩膜/椭圆算法，避免单文件运行依赖其他脚本。
"""
import time

import cv2
import numpy as np


# ============================== 测试入口：选颜色与显示 ==============================
TARGET_COLOR      = 0             # 0 同时测六色；1红、2黄、3蓝、4绿、5黑、6浅蓝
SHOW_MASK         = True          # True 左右并排看识别/白色掩膜；False 放大识别画面
PRINT_INTERVAL_S  = 0.5           # 终端输出中心与误差的最小间隔，单位 s
ALIGN_CENTER      = (153, 125)    # 原始图像中的夹爪标定点，单位 px，与 main.py 一致
W, H, FPS         = 320, 240, 30  # MIPI 采集宽/高（px）与帧率；保持 4:3 几何
DW, DH            = 160, 120      # LAB 分割/椭圆拟合分辨率，单位 px，与正式程序一致
WARMUP_FRAMES     = 15            # 相机启动后丢弃的预热帧数，待曝光稳定再观察

# ============================== 原料区：排除底部车轮视野 ==============================
RAW_MATERIAL_ROI_BOTTOM_Y_PX = 180  # 原图 px，2..240；180 屏蔽底部 1/4，192 屏蔽 1/5，240 不屏蔽

# ============================== 六色阈值：只需在这里整块粘贴 ==============================
# center=(L中心,a中心,b中心)，tol=(L容差,a容差,b容差)，均为 OpenCV 0..255 数值。
# 三通道同时在 center-tol..center+tol 内才命中；draw 仅控制轮廓显示颜色。
# 当前是正式程序的初始参数，不使用对话中尚未确认的示例测量值。
LAB_PROFILES = {
    1: {"name": "RED",        "center": (98, 176, 152),  "tol": (33, 18, 13),
        "draw": (0, 0, 255)},
    2: {"name": "YELLOW",     "center": (167, 118, 178), "tol": (45, 8, 21),
        "draw": (0, 255, 255)},
    3: {"name": "BLUE",       "center": (65, 153, 81),   "tol": (25, 16, 22),
        "draw": (255, 0, 0)},
    4: {"name": "GREEN",      "center": (125, 90, 159),  "tol": (50, 16, 15),
        "draw": (0, 255, 0)},
    5: {"name": "BLACK",      "center": (56, 129, 128),  "tol": (29, 4, 5),
        "draw": (255, 255, 255)},
    6: {"name": "LIGHT_BLUE", "center": (121, 123, 102), "tol": (41, 6, 12),
        "draw": (255, 255, 0)},
}


def make_lab_mask(lab, profile):
    """按正式程序的三通道范围和形态学生成颜色掩膜。"""
    center = np.asarray(profile["center"], dtype=np.int16)
    tolerance = np.asarray(profile["tol"], dtype=np.int16)
    low = np.clip(center - tolerance, 0, 255).astype(np.uint8)
    high = np.clip(center + tolerance, 0, 255).astype(np.uint8)
    mask = cv2.inRange(lab, low, high)
    open_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    close_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, open_k)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, close_k)


def ellipse_edge_support(mask, cx, cy, axis_a, axis_b, angle_deg):
    """计算拟合椭圆周围的颜色支持比例，与正式程序的评分方法一致。"""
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
            x = int(round(px + delta * np.cos(theta)))
            y = int(round(py + delta * np.sin(theta)))
            if 0 <= x < w and 0 <= y < h and mask[y, x] > 0:
                found = True
                break
        hit += int(found)
    return hit / float(len(angles))


def fit_material_ellipse(mask):
    """选择最可信的完整顶面；返回中心/半轴/角度，单位为检测图像素。

    筛选和评分沿用 main.py 的 find_single_lab_circle(expected=None)。
    颜色存在但形状不满足时返回 None，不把色块重心冒充拟合中心。
    """
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    best_score = -1.0
    for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:12]:
        area = float(cv2.contourArea(contour))
        if area < 18 or len(contour) < 5:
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
        if not 6 <= min(axis_a, axis_b) <= 125:
            continue
        fill_ratio = area / max(1.0, np.pi * axis_a * axis_b)
        if circularity < 0.40 or fill_ratio < 0.45:
            continue
        aspect_ratio = min(axis_a, axis_b) / max(axis_a, axis_b)
        if aspect_ratio < 0.25:
            continue
        support = ellipse_edge_support(mask, cx, cy, axis_a, axis_b, angle)
        score = (2.0 * circularity + 1.5 * fill_ratio +
                 0.8 * aspect_ratio + 0.7 * support +
                 0.002 * min(area, 300.0))
        if score > best_score:
            best_score = score
            best = (float(cx), float(cy), axis_a, axis_b, float(angle))
    return best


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


def detect_materials(frame, target_color):
    """处理一帧 BGR 图像；中心和半轴还原到原图坐标，漏检不保留旧结果。"""
    if target_color != 0 and target_color not in LAB_PROFILES:
        raise ValueError("TARGET_COLOR 必须是 0..6")
    if frame.shape[:2] != (H, W):
        raise ValueError("输入图像必须为 320x240，以保持中心坐标和像素比例一致")
    small = cv2.resize(frame, (DW, DH), interpolation=cv2.INTER_AREA)
    lab = cv2.cvtColor(raw_material_detection_view(small), cv2.COLOR_BGR2LAB)
    ids = sorted(LAB_PROFILES) if target_color == 0 else (target_color,)
    result = {}
    for color_id in ids:
        mask = make_lab_mask(lab, LAB_PROFILES[color_id])
        ellipse = fit_material_ellipse(mask)
        if ellipse is not None:
            cx, cy, axis_a, axis_b, angle = ellipse
            ellipse = (cx * W / DW, cy * H / DH,
                       axis_a * W / DW, axis_b * H / DH, angle)
        # 拟合只使用上方 ROI；补零恢复 160x120 掩膜便于显示，底部不会被填黑后再检测。
        full_mask = np.zeros((DH, DW), np.uint8)
        full_mask[:mask.shape[0], :] = mask
        result[color_id] = {"mask": full_mask, "pixels": int(cv2.countNonZero(mask)),
                            "ellipse": ellipse}
    return result


def result_text(color_id, row):
    """生成屏幕/终端共用的一行结果；C 为中心，E 为相对标定点的像素误差。"""
    name = LAB_PROFILES[color_id]["name"]
    name = "L_BLUE" if name == "LIGHT_BLUE" else name
    if row["ellipse"] is None:
        state = "NO COLOR" if row["pixels"] == 0 else "NO FIT"
        return "%d %s %s pix=%d" % (color_id, name, state, row["pixels"])
    cx, cy = (int(round(v)) for v in row["ellipse"][:2])
    return "%d %s C(%d,%d) E(%+d,%+d)" % (
        color_id, name, cx, cy, cx - ALIGN_CENTER[0], cy - ALIGN_CENTER[1])


def draw_preview(frame, result, fps, show_mask=True):
    """绘制中心十字及椭圆；并排模式下保持坐标读数为原图坐标。"""
    view = frame.copy()
    end = raw_material_roi_end(H)
    if end < H:
        view[end:, :] //= 3
        cv2.rectangle(view, (0, end), (W - 1, end), (0, 165, 255), 1)
        cv2.putText(view, "RAW ROI Y<%d" % RAW_MATERIAL_ROI_BOTTOM_Y_PX,
                    (4, min(H - 5, end + 16)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.38, (0, 165, 255), 1)
    mask_view = np.zeros((DH, DW), np.uint8)
    cv2.drawMarker(view, ALIGN_CENTER, (255, 255, 255), cv2.MARKER_CROSS, 13, 1)
    for color_id, row in result.items():
        color = tuple(int(v) for v in LAB_PROFILES[color_id]["draw"])
        contours, _ = cv2.findContours(row["mask"], cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
        scaled = [(c.astype(np.float32) * (W / DW)).astype(np.int32) for c in contours]
        cv2.drawContours(view, scaled, -1, color, 1)
        mask_view = cv2.bitwise_or(mask_view, row["mask"])
        if row["ellipse"] is None:
            continue
        cx, cy, axis_a, axis_b, angle = row["ellipse"]
        center = (int(round(cx)), int(round(cy)))
        axes = (int(round(axis_a)), int(round(axis_b)))
        cv2.ellipse(view, center, axes, angle, 0, 360, (0, 255, 0), 2)
        cv2.drawMarker(view, center, (0, 0, 0), cv2.MARKER_CROSS, 13, 3)
        cv2.drawMarker(view, center, (0, 255, 255), cv2.MARKER_CROSS, 13, 1)
        label = "%d C(%d,%d)" % (color_id, center[0], center[1])
        pos = (max(0, min(W - 110, center[0] - 45)), max(14, center[1] - 12))
        cv2.putText(view, label, pos, cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 0, 0), 3)
        cv2.putText(view, label, pos, cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1)
    if not show_mask:
        cv2.putText(view, "FIT %.1ffps  C/E:320x240 px" % fps, (3, 13),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 0, 0), 3)
        cv2.putText(view, "FIT %.1ffps  C/E:320x240 px" % fps, (3, 13),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, (255, 255, 255), 1)
        if not any(row["ellipse"] is not None for row in result.values()):
            cv2.putText(view, "NO FIT", (3, H - 10), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (0, 255, 255), 2)
        return view
    canvas = np.zeros((H, W, 3), np.uint8)
    canvas[20:20 + DH, :DW] = cv2.resize(view, (DW, DH), interpolation=cv2.INTER_AREA)
    canvas[20:20 + DH, DW:] = cv2.cvtColor(mask_view, cv2.COLOR_GRAY2BGR)
    cv2.putText(canvas, "FIT %.1ffps" % fps, (3, 13), cv2.FONT_HERSHEY_SIMPLEX,
                0.38, (255, 255, 255), 1)
    cv2.putText(canvas, "MASK  C/E:320x240 px", (DW + 2, 13),
                cv2.FONT_HERSHEY_SIMPLEX, 0.33, (255, 255, 255), 1)
    for i, color_id in enumerate(sorted(result)):
        cv2.putText(canvas, result_text(color_id, result[color_id]), (3, 154 + 16 * i),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1)
    return canvas


def fit_display(view, width, height):
    """按比例适配屏幕并补黑边，避免拉伸拟合轮廓。"""
    vh, vw = view.shape[:2]
    scale = min(float(width) / vw, float(height) / vh)
    out_w, out_h = max(1, int(round(vw * scale))), max(1, int(round(vh * scale)))
    out = np.zeros((height, width, 3), np.uint8)
    x0, y0 = (width - out_w) // 2, (height - out_h) // 2
    out[y0:y0 + out_h, x0:x0 + out_w] = cv2.resize(view, (out_w, out_h))
    return out


def main():
    """独立打开 MIPI 与屏幕做预览，退出时释放相机；无需运行正式 main.py。"""
    from maix import app, camera, display, image as maix_image

    if TARGET_COLOR != 0 and TARGET_COLOR not in LAB_PROFILES:
        raise ValueError("TARGET_COLOR 必须是 0..6")
    cam = disp = sensor_frame = frame = preview = None
    try:
        cam = camera.Camera(W, H, maix_image.Format.FMT_BGR888, fps=FPS, buff_num=1)
        cam.skip_frames(WARMUP_FRAMES)
        disp = display.Display()
        print("物块中心测试：TARGET_COLOR=%d；C 为原图中心，E 为像素误差" % TARGET_COLOR)
        print("原料区仅识别 Y<%d，底部暗区不参与拟合" % RAW_MATERIAL_ROI_BOTTOM_Y_PX)
        print("黄色十字=拟合中心，绿色椭圆=顶面，白色细十字=夹爪标定点")
        print("NO COLOR=未命中颜色，NO FIT=有颜色但未拟合出完整顶面；Ctrl+C 退出")
        for color_id in sorted(LAB_PROFILES):
            profile = LAB_PROFILES[color_id]
            print("%d %s center=%s tol=%s" % (color_id, profile["name"],
                                               profile["center"], profile["tol"]))
        last_print = time.monotonic()
        previous_started = None  # 上一帧起点，用完整读帧/识别/显示周期估算 FPS
        while not app.need_exit():
            started = time.monotonic()
            fps = (0.0 if previous_started is None else
                   1.0 / max(1e-6, started - previous_started))
            previous_started = started
            sensor_frame = cam.read()
            if sensor_frame is None:
                raise RuntimeError("MIPI 读取图像失败，请停止测试并检查相机连接")
            frame = maix_image.image2cv(sensor_frame, ensure_bgr=False, copy=False)
            result = detect_materials(frame, TARGET_COLOR)
            view = draw_preview(frame, result, fps, SHOW_MASK)
            out = fit_display(view, disp.width(), disp.height())
            preview = maix_image.cv2image(out, bgr=True, copy=False)
            disp.show(preview)
            now = time.monotonic()
            if now - last_print >= PRINT_INTERVAL_S:
                for color_id in sorted(result):
                    print(result_text(color_id, result[color_id]))
                last_print = now
            sensor_frame = frame = preview = None
    except KeyboardInterrupt:
        print("停止物块中心测试")
    finally:
        sensor_frame = frame = preview = None
        if cam is not None:
            for name in ("close", "deinit", "stop"):
                close = getattr(cam, name, None)
                if close is not None:
                    close()
                    break
        cam = disp = None


if __name__ == "__main__":
    main()
