"""数字+圆环融合测试脚本（先 OCR 检数字，检测到 2 后在 ROI 内检圆环）。

流程：
  摄像头（分辨率/格式跟随 PP-OCR 模型输入，固件 >= 4.6，
        模型 /root/models/pp_ocr.mud）
  → PP-OCR 检测全部文本，只保留 "1"/"2"/"3"，其余丢弃
  → 命中 "2" 时：以 2 的矩形框中心点为基准，上下左右 60 像素为 ROI
  → ROI 内做同心圆环检测（灰度+CLAHE → Canny → fitEllipse
    → 几何过滤 → 圆心聚类 → 内外配对 → 边缘支撑率打分）

注意：圆环检测完全复刻 test_ring_detect.py 的整帧流程（灰度+CLAHE
→ 0.625 缩放 → Canny → fitEllipse → 几何过滤 → 聚类 → 配对 → 支撑率），
仅增加"圆心必须落在数字 2 的 ±60px ROI 内"的候选过滤，保证与单独
圆环测试的检测行为一致。
所有绘制（数字框/文字/ROI 框）都在圆环检测之后进行，画出的内容不会
进入检测帧；数字"2"本体边缘可在 Canny 后抹掉（MASK_DIGIT）。

屏幕显示：绿框=命中数字，白框=ROI，绿圆+十字=圆环拟合结果。Ctrl+C 退出。
"""
import time

import cv2
import numpy as np

from maix import app, camera, display, image as maix_image, nn

# =============================================================================
# 测试配置（每次人工修改这里，改完直接运行）
# =============================================================================
MODEL_PATH = "/root/models/pp_ocr.mud"   # PP-OCR 模型
DIGITS_KEEP = ("1", "2", "3")            # 只保留这些数字，其余丢弃
RING_TRIGGER = "2"                       # 检测到该数字才做圆环检测
ROI_HALF = 60                            # 数字框中心上下左右 60 像素为 ROI
DRAW_ALL = False                         # True=被丢弃的文本框也画（黄色细线）
SHOW_FPS = True                          # 屏幕左上角显示 FPS
MASK_DIGIT = False                       # True=抹掉数字本体边缘。单独测试时数字一直在环心且稳定，默认关闭；True 会连带抹掉穿过数字框的内圆边缘，可能压低支撑率
HOLD_FRAMES = 3                          # 本帧未检出时保留上一帧结果的帧数（防闪烁，0=关闭）
DEBUG_ALWAYS_DETECT = False              # True=不依赖数字2、每帧整帧检圆环，用于和单独测试对比、定位不稳定来源

# 圆环检测参数（与 test_ring_detect.py 完全一致：整帧 0.625 缩放后检测）
DETECT_SCALE = 0.625                     # 检测缩放比（同主项目 RING_DETECT_SCALE）
RADIUS_MIN_PX = 14                       # 半径范围（全分辨率像素）
RADIUS_MAX_PX = 125
CENTER_TOLERANCE = 9.0                   # 聚类圆心容差
PAIR_CENTER_TOLERANCE = 6.0              # 内外配对圆心容差
RATIO_MIN, RATIO_MAX = 0.42, 0.72        # 内外半径比
CANNY_LOW, CANNY_HIGH = 38, 115
DRAW_COLOR = (0, 255, 0)                 # 圆环拟合结果颜色(BGR 亮绿色)
# =============================================================================

SAMPLE_ANGLES = np.linspace(0.0, 2.0 * np.pi, 36, endpoint=False)
SAMPLE_COS = np.cos(SAMPLE_ANGLES)
SAMPLE_SIN = np.sin(SAMPLE_ANGLES)


def edge_support(edges, cx, cy, radius):
    """沿圆周 36 点采样（±1px 三圈取最大），返回 Canny 命中率 0~1。"""
    eh, ew = edges.shape
    support = np.zeros(SAMPLE_ANGLES.shape, np.uint8)
    for delta in (-1, 0, 1):
        rr = max(1.0, radius + delta)
        xs = np.clip(np.rint(cx + rr * SAMPLE_COS).astype(np.int32), 0, ew - 1)
        ys = np.clip(np.rint(cy + rr * SAMPLE_SIN).astype(np.int32), 0, eh - 1)
        support = np.maximum(support, (edges[ys, xs] > 0).astype(np.uint8))
    return float(np.mean(support))


def find_ring_pair(gray, roi=None, digit_poly=None):
    """与 test_ring_detect.py 完全一致的整帧检测流程（0.625 缩放）。

    gray: 全图 CLAHE 后的灰度图（原分辨率）
    roi: (x0, y0, x1, y1) 全分辨率矩形，只保留圆心落在其中的候选
    digit_poly: 全分辨率数字四边形（4x2），给定则抹掉其内部边缘
    返回 (cx, cy, r_inner, r_outer, support_inner, support_outer) 全分辨率坐标，
    或 None。
    """
    h, w = gray.shape
    small = cv2.resize(gray, (int(w * DETECT_SCALE), int(h * DETECT_SCALE)),
                       interpolation=cv2.INTER_AREA)
    edges = cv2.Canny(cv2.GaussianBlur(small, (3, 3), .8), CANNY_LOW, CANNY_HIGH)
    if digit_poly is not None:
        poly = np.round(np.asarray(digit_poly, np.float32)
                        * DETECT_SCALE).astype(np.int32)
        mask = np.zeros(edges.shape, np.uint8)
        cv2.fillPoly(mask, [poly], 255)
        edges[mask > 0] = 0
    if roi is not None:
        rx0, ry0, rx1, ry1 = [v * DETECT_SCALE for v in roi]
    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    raw = []
    for contour in sorted(contours, key=len, reverse=True)[:90]:
        if len(contour) < 8:
            continue
        bx, by, bw, bh = cv2.boundingRect(contour)
        if min(bw, bh) < 10 or max(bw, bh) > 145:
            continue
        touches_edge = (bx <= 2 or by <= 2 or
                        bx + bw >= small.shape[1] - 2 or
                        by + bh >= small.shape[0] - 2)
        try:
            (cx, cy), (a, b), _ = cv2.fitEllipse(contour)
        except Exception:
            continue
        radius = .25 * (float(a) + float(b))
        ratio = min(a, b) / max(a, b)
        if radius < RADIUS_MIN_PX * DETECT_SCALE or radius > RADIUS_MAX_PX * DETECT_SCALE:
            continue
        if ratio < (.38 if touches_edge else .58):
            continue
        minimum_arc = .12 if touches_edge else .22
        if cv2.arcLength(contour, True) < minimum_arc * 2.0 * np.pi * radius:
            continue
        # ROI 限制：只保留圆心落在数字 ROI 内的候选（唯一与单独测试的区别）
        if roi is not None and not (rx0 <= cx <= rx1 and ry0 <= cy <= ry1):
            continue
        raw.append((float(cx), float(cy), radius))

    # 按圆心聚类
    groups = []
    for circle in raw:
        for group in groups:
            if np.hypot(circle[0] - np.median([v[0] for v in group]),
                        circle[1] - np.median([v[1] for v in group])) <= CENTER_TOLERANCE * DETECT_SCALE:
                group.append(circle)
                break
        else:
            groups.append([circle])

    # 组内按半径配对 + 支撑率打分
    best = None
    best_score = -1.0
    for group in groups:
        ordered = sorted(group, key=lambda v: v[2])
        for i in range(len(ordered)):
            ix, iy, inner = ordered[i]
            for j in range(i + 1, len(ordered)):
                ox, oy, outer = ordered[j]
                ratio = inner / max(1.0, outer)
                offset = float(np.hypot(ix - ox, iy - oy))
                if not RATIO_MIN <= ratio <= RATIO_MAX:
                    continue
                if outer - inner < 4.0 or offset > PAIR_CENTER_TOLERANCE * DETECT_SCALE:
                    continue
                si = edge_support(edges, ix, iy, inner)
                so = edge_support(edges, ox, oy, outer)
                if si < .19 or so < .19:
                    continue
                score = (3.0 * (si + so) +
                         1.2 * max(0.0, 1.0 - abs(ratio - .55) / .17) -
                         .25 * offset)
                if score > best_score:
                    best_score = score
                    best = (ix / DETECT_SCALE, iy / DETECT_SCALE,
                            inner / DETECT_SCALE, outer / DETECT_SCALE,
                            si, so)
    return best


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
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
    print("数字+圆环融合测试: 输入 %dx%d，保留 %s，检测到 %s 后在 ±%dpx ROI 内检圆环，"
          "Ctrl+C 退出..."
          % (ocr.input_width(), ocr.input_height(), DIGITS_KEEP, RING_TRIGGER,
             ROI_HALF))

    frames = 0
    loop_start = time.time()
    held_ring = None    # 上一帧检出的圆环结果（用于短暂保持防闪烁）
    hold_left = 0

    try:
        while not app.need_exit():
            img = cam.read()
            frames += 1

            # ---------- 第一步：PP-OCR 检测数字（只识别，先不绘制） ----------
            objs = ocr.detect(img)

            # 在任何绘制之前取干净帧，画框/文字不会进入 ROI 干扰圆环检测
            frame = maix_image.image2cv(img, ensure_bgr=True, copy=False)

            hits = 0
            trigger_pts = None   # 数字 RING_TRIGGER 的四角坐标
            marks = []           # (text, pts, is_hit)，延迟到检测后再画
            for obj in objs:
                text = obj.char_str()
                pts = obj.box.to_list()  # [x1,y1,x2,y2,x3,y3,x4,y4]

                # 命中判定：整串是 1/2/3（允许首尾空白）；其余丢弃
                stripped = text.strip()
                if stripped in DIGITS_KEEP:
                    hits += 1
                    marks.append((stripped, pts, True))
                    if stripped == RING_TRIGGER and trigger_pts is None:
                        trigger_pts = pts
                else:
                    marks.append((text, pts, False))

            # ---------- 第二步：检测到 2 后，整帧缩放检测圆环 ----------
            # 复刻 test_ring_detect.py 的整帧 0.625 缩放流程（不裁 ROI），
            # 仅要求候选圆心落在数字 2 的 ±60px ROI 内
            ring = None      # (cx, cy, r_in, r_out, si, so) 全图坐标
            ring_held = False
            roi_rect = None
            detect = trigger_pts is not None or DEBUG_ALWAYS_DETECT
            if detect:
                if trigger_pts is not None:
                    # 矩形框中心点
                    cx = (trigger_pts[0] + trigger_pts[2] +
                          trigger_pts[4] + trigger_pts[6]) / 4.0
                    cy = (trigger_pts[1] + trigger_pts[3] +
                          trigger_pts[5] + trigger_pts[7]) / 4.0

                    h, w = frame.shape[:2]
                    x0 = int(max(0, min(w - 1, round(cx - ROI_HALF))))
                    y0 = int(max(0, min(h - 1, round(cy - ROI_HALF))))
                    x1 = int(max(0, min(w, round(cx + ROI_HALF))))
                    y1 = int(max(0, min(h, round(cy + ROI_HALF))))
                    roi_rect = (x0, y0, x1, y1)

                    digit_poly = ([[trigger_pts[0], trigger_pts[1]],
                                  [trigger_pts[2], trigger_pts[3]],
                                  [trigger_pts[4], trigger_pts[5]],
                                  [trigger_pts[6], trigger_pts[7]]]
                                 if MASK_DIGIT else None)
                else:
                    digit_poly = None

                gray = clahe.apply(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
                result = find_ring_pair(gray, roi_rect, digit_poly)
                if result is not None:
                    ring = result
                    held_ring = result
                    hold_left = HOLD_FRAMES

            # 本帧未检出（检测失败或 OCR 偶尔丢"2"），短暂保留上一帧结果防闪烁
            if (ring is None and HOLD_FRAMES > 0
                    and held_ring is not None and hold_left > 0):
                hold_left -= 1
                ring = held_ring
                ring_held = True

            # ---------- 第三步：统一绘制（此时检测已完成，画什么都行） ----------
            for text, pts, is_hit in marks:
                poly = np.array([[pts[0], pts[1]], [pts[2], pts[3]],
                                 [pts[4], pts[5]], [pts[6], pts[7]]], np.int32)
                if is_hit:
                    cv2.polylines(frame, [poly], True, (0, 255, 0), 2)
                    cv2.putText(frame, text, (pts[6], pts[7] + 12),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
                elif DRAW_ALL:
                    # 被丢弃的文本：黄色细框，看误检用
                    cv2.polylines(frame, [poly], True, (0, 255, 255), 1)
                    cv2.putText(frame, text, (pts[6], pts[7] + 12),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

            # 顶部信息行
            info = "hits=%d" % hits
            if SHOW_FPS:
                elapsed = time.time() - loop_start
                fps = frames / elapsed if elapsed > 0 else 0.0
                info += "  FPS=%.1f" % fps
            cv2.putText(frame, info, (4, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 255, 0), 1)

            if roi_rect is not None:
                cv2.rectangle(frame, roi_rect[:2], roi_rect[2:],
                              (255, 255, 255), 1)

            if ring is not None:
                cx, cy, r_in, r_out, si, so = ring
                center = (int(round(cx)), int(round(cy)))
                # 本帧新检出的画绿色，短暂保留的旧结果画橙色，便于分辨闪烁来源
                color = (0, 165, 255) if ring_held else DRAW_COLOR
                cv2.circle(frame, center, int(round(r_in)), color, 2)
                cv2.circle(frame, center, int(round(r_out)), color, 2)
                cv2.drawMarker(frame, center, color, cv2.MARKER_CROSS, 10, 2)
                cv2.putText(frame,
                            "RING%s C %d,%d  r %d/%d  ratio %.2f  sup %.2f/%.2f"
                            % ("(hold)" if ring_held else "",
                               center[0], center[1], r_in, r_out,
                               r_in / max(1.0, r_out), si, so),
                            (4, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1)
            elif roi_rect is not None:
                cv2.putText(frame, "NO RING IN ROI", (4, 28),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, DRAW_COLOR, 1)

            disp.show(maix_image.cv2image(frame, bgr=True, copy=False))
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，停止")
    finally:
        del cam
        del disp


if __name__ == "__main__":
    main()
