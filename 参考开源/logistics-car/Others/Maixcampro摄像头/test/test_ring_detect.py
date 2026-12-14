"""同心圆环检测测试脚本（RING 模式边缘拟合方案，不参与竞赛主流程）。

方案（复刻主项目 find_ring_pair，去掉数字识别/滤波/通信）：
  灰度+CLAHE → 高斯模糊 → Canny → findContours → fitEllipse
  → 几何过滤（尺寸/椭圆率/弧长占比）
  → 按圆心聚类分组 → 组内按半径配对（内外半径比 0.42~0.72 + 圆心重合）
  → 边缘支撑率验证（沿圆周采样 Canny 命中率）+ 打分取最优

摄像头 MIPI 320x240，检测在 0.625 缩放（200x150）上进行，与主项目一致。
屏幕显示：内外圆拟合结果 + 中心十字 + 数值信息。退出：Ctrl+C。
"""
import cv2
import numpy as np

from maix import camera, display, image as maix_image

# =============================================================================
# 测试配置（每次人工修改这里，改完直接运行）
# =============================================================================
SHOW_EDGES = False        # True=在画面上叠加 Canny 边缘（调 Canny 阈值用）
SHOW_ALL_CANDIDATES = False  # True=画出所有通过几何过滤的椭圆候选（红色细线）
DRAW_COLOR = (0, 255, 0)  # 拟合结果颜色(BGR 亮绿色)
# =============================================================================

W, H, FPS = 320, 240, 30
DETECT_SCALE = 0.625                 # 主项目 RING_DETECT_SCALE

# 主项目 RING_* 参数
RADIUS_MIN_PX = 14                   # 全分辨率半径范围
RADIUS_MAX_PX = 125
CENTER_TOLERANCE = 9.0               # 聚类圆心容差
PAIR_CENTER_TOLERANCE = 6.0          # 内外配对圆心容差
RATIO_MIN, RATIO_MAX = 0.42, 0.72    # 内外半径比
CANNY_LOW, CANNY_HIGH = 38, 115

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


def find_ring_pair(gray):
    """返回 (cx, cy, r_inner, r_outer, support_inner, support_outer) 全分辨率坐标，或 None。"""
    small = cv2.resize(gray, (int(W * DETECT_SCALE), int(H * DETECT_SCALE)),
                       interpolation=cv2.INTER_AREA)
    edges = cv2.Canny(cv2.GaussianBlur(small, (3, 3), .8), CANNY_LOW, CANNY_HIGH)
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
    return best, small, edges, raw


def main():
    cam = camera.Camera(W, H, maix_image.Format.FMT_BGR888, fps=FPS, buff_num=1)
    cam.skip_frames(20)
    disp = display.Display()
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
    print("同心圆环检测测试（边缘拟合方案），Ctrl+C 退出...")

    try:
        while True:
            frame = maix_image.image2cv(cam.read(), ensure_bgr=False, copy=False)
            gray = clahe.apply(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
            result, small, edges, raw = find_ring_pair(gray)

            # 候选椭圆（红色细线，全分辨率坐标）
            if SHOW_ALL_CANDIDATES:
                for cx, cy, radius in raw:
                    cv2.ellipse(frame, (int(cx / DETECT_SCALE), int(cy / DETECT_SCALE)),
                                (int(radius / DETECT_SCALE), int(radius / DETECT_SCALE)),
                                0, 0, 360, (0, 0, 255), 1)

            if result is not None:
                cx, cy, r_in, r_out, si, so = result
                center = (int(round(cx)), int(round(cy)))
                cv2.circle(frame, center, int(round(r_in)), DRAW_COLOR, 2)
                cv2.circle(frame, center, int(round(r_out)), DRAW_COLOR, 2)
                cv2.drawMarker(frame, center, DRAW_COLOR, cv2.MARKER_CROSS, 10, 2)
                cv2.putText(frame, "C %d,%d  r %d/%d  ratio %.2f  sup %.2f/%.2f"
                            % (center[0], center[1], r_in, r_out,
                               r_in / max(1.0, r_out), si, so),
                            (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                            DRAW_COLOR, 1)
            else:
                cv2.putText(frame, "NO RING", (4, 16),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, DRAW_COLOR, 1)

            # 叠加 Canny 边缘（左上角小窗，调阈值用）
            if SHOW_EDGES:
                eh, ew = edges.shape
                frame[0:eh, 0:ew] = cv2.cvtColor(edges, cv2.COLOR_GRAY2BGR)

            disp.show(maix_image.cv2image(frame, bgr=True, copy=False))
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，停止")
    finally:
        del cam
        del disp


if __name__ == "__main__":
    main()
