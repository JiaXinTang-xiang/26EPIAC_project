"""Standalone ring target calibration test for MaixVision.

The detector and alignment classes below are copied from the current production
ring3 implementation. This file intentionally does not import main.py because
MaixVision uploads the selected file as /tmp/maixpy_run/main.py.
"""
import csv
import gc
import math
import os
import time
import time as ring3_time
from collections import deque
from itertools import combinations

import cv2
import numpy as np
RING3_W, RING3_H, RING3_FPS = 320, 240, 30
RING3_CAPTURE_W, RING3_CAPTURE_H = 640, 360    # 鍏抽敭锛氫繚鎸佷紶鎰熷櫒 16:9锛岄伩鍏?4:3 妯悜瑁佸壀
RING3_DETECT_WIDTH = 320                # 鏁村箙绛夋瘮渚嬬缉灏忥紱鎻愰珮鍒?480 鍙繚鐣欑粏绾夸絾澧炲姞璁＄畻閲?
RING3_RING1_SIDE = "left"               # 鍦嗙幆1鍦ㄥ乏銆佸渾鐜?灞呬腑銆佸渾鐜?鍦ㄥ彸
RING3_USE_CLAHE = False                 # 榛樿鍚屽弬鑰冩祦绋嬶紝鍏夌収涓嶅潎鏃跺彲灏濊瘯 True
RING3_CANNY_LOW, RING3_CANNY_HIGH = 60, 160
RING3_BLUR_SIZE, RING3_BLUR_SIGMA = 3, 0.8     # 浣庡垎杈ㄧ巼鐢?3x3锛屽噺灏戠粏鐜竟缂樿鎶规帀
RING3_MIN_CONTOUR_POINTS = 12
RING3_MIN_MINOR_AXIS_PX = 8.0           # 妞渾鐩村緞锛屼笉鏄崐寰?
RING3_MAX_MAJOR_AXIS_PX = 140.0
RING3_MIN_ELLIPSE_ASPECT = 0.25
RING3_CENTER_CLUSTER_RADIUS_PX = 5.5    # 鍙傝€?22px / 4锛涘お澶т細鍚堝苟閭昏繎鐗╀綋
RING3_DIAMETER_BAND_GAP_PX = 1.25       # 鍙傝€?5px / 4锛涘尯鍒嗕笉鍚岀洿寰勫眰
RING3_MIN_CLUSTER_SUPPORT = 5          # 涓夌幆娴嬮噺鏃朵竴涓幆鑷冲皯鏈夎繖涔堝鏉℃き鍦嗚疆寤?
RING3_MIN_DIAMETER_BANDS = 4            # 涓夌幆娴嬮噺闇€瑕佸鏉″悓蹇冪嚎
RING3_R2_MIN_CLUSTER_SUPPORT = 4        # 鍗曠嫭閫艰繎R2鏃跺厑璁搁儴鍒嗚疆寤?瑁佸垏
RING3_R2_MIN_DIAMETER_BANDS = 3
RING3_R2_MIN_CONFIDENCE = 0.80            # Match the STM32 paired-motion minimum.
RING3_R2_MAX_CENTER_STEP_PX = 24.0
RING3_R2_MAX_INNER_STEP_PX = 10.0
RING3_R2_MAX_OUTER_STEP_PX = 14.0
RING3_R2_FALLBACK_CONFIRM_FRAMES = 2       # 鏁板瓧2鏆傛椂涓嶅彲璇绘椂锛屽嚑浣曞€欓€夐渶杩炵画绋冲畾涓ゅ抚
RING3_R2_MISS_HOLD_FRAMES = 20          # Stop on misses; re-identify digit 2 after this many frames.
RING3_MIN_STATION_SPAN_RATIO = 0.14     # 涓ょ鍦嗗績璺ㄥ害 / 鍏ㄥ抚瀹藉害
RING3_MAX_COLLINEARITY_ERROR_RATIO = 0.07
RING3_SPACING_RATIO_RANGE = (0.85, 1.15)  # R1-R2 闂磋窛 / R2-R3 闂磋窛
RING3_MIN_CONFIDENCE = 0.65             # 5鏉¤疆寤?4灞傜洿寰勬椂浠嶅厑璁告按骞充笁鐜畬鎴愮‘璁?
RING3_MIN_YAW_CONFIDENCE = 0.80         # 浣庤川閲忎笁鐜笉鍏佽鐩茬洰鏃嬭浆
RING3_STABLE_FRAMES = 2                 # 涓や釜瀹為檯妫€娴嬪抚绋冲畾鍚庡啀纭
RING3_MISS_HOLD_FRAMES = 2              # 鐭紡妫€浠呬繚鐣欏巻鍙诧紝褰撳抚涓嶅緱鎺堟潈
RING3_MISS_HOLD_SECONDS = 0.400
RING3_R2_STABLE_FRAMES = 1              # R2棰勯€艰繎涓嶇瓑寰呬笁甯?
RING3_R2_CENTER_CONFIRM_FRAMES = 1      # R2杩涘叆瀵逛腑绐楀彛鍗充氦缁欎笁鐜井璋?
RING3_MAX_CENTER_JITTER_PX = 1.5        # 鎵€鏈変笁鐜?鎵€鏈夌獥鍙ｅ抚鐩稿涓€肩殑鏈€澶ц窛绂?
RING3_ROI_MARGIN_PX = 25
RING3_ROI_FALLBACK_AFTER_FAILURES = 2
RING3_MAX_OBSERVATIONS = 120            # 闄愬埗宓屽叆寮忚仛绫?缁勫悎鐨勫紑閿€
RING3_MAX_CONTOURS = 96                # 蹇欎贡鑳屾櫙涓嬮檺鍒舵嫙鍚堟鏁?
RING3_MAX_RING_CANDIDATES = 12
RING3_REFERENCE_MIN_LENGTH_RATIO = 0.18  # 鍦哄湴涓婁笅杈圭晫绾胯嚦灏戣鐩栨娴嬪搴︾殑姣斾緥
RING3_REFERENCE_MAX_ANGLE_DEG = 25.0      # 鍏佽璇嗗埆涓烘í鍚戝弬鑰冪嚎鐨勬渶澶у€捐
RING3_REFERENCE_TOP_RATIO = 0.30          # 涓婅竟鐣屾悳绱㈠尯鍩熷崰妫€娴嬪浘楂樺害姣斾緥
RING3_REFERENCE_BOTTOM_RATIO = 0.58       # 涓嬭竟鐣屾悳绱㈠尯鍩熻捣濮嬮珮搴︽瘮渚?
RING3_REFERENCE_HOUGH_THRESHOLD = 18
RING3_REFERENCE_HOUGH_MIN_LINE_LENGTH = 35
RING3_REFERENCE_HOUGH_MAX_LINE_GAP = 24
RING3_GRAY_EDGE_BOTTOM_MIN_RATIO = 0.68
RING3_GRAY_EDGE_BOTTOM_MAX_RATIO = 0.92
RING3_GRAY_EDGE_MIN_SUPPORT_RATIO = 0.50
RING3_GRAY_EDGE_MIN_PROMINENCE = 1.0
RING3_GRAY_EDGE_BOTTOM_SUPPORT_RATIO = 0.30
RING3_GRAY_EDGE_MAX_RESIDUAL_PX = 5.0
RING3_GRAY_EDGE_PROFILE_PERCENTILE = 50
RING3_REFERENCE_MAX_LINE_RESIDUAL_PX = 2.0
RING3_BOUNDARY_SEARCH_HALF_WIDTH_RATIO = 0.18
RING3_BOUNDARY_DETECT_EVERY_N_FRAMES = 3
RING3_DETECT_EVERY_N_FRAMES = 2
RING3_BLACK_EDGE_TOP_MIN_RATIO = 0.08
RING3_BLACK_EDGE_TOP_MAX_RATIO = 0.30
RING3_BLACK_EDGE_MIN_SUPPORT_RATIO = 0.60
RING3_REFERENCE_PARALLEL_TOLERANCE_DEG = 3.0  # 涓?涓?涓嬩笁鏉＄嚎鍏佽鐨勬渶澶ф柟鍚戝樊
RING3_SHOW_EDGES = False                # True: 鐢ㄥ叏甯?Canny 浣滆儗鏅紝鍙犲姞缁撴灉
RING3_SHOW_ALL_CANDIDATES = False        # 闇€瑕佽瘖鏂椂鎵撳紑锛屽钩鏃跺噺灏戠粯鍒跺紑閿€
RING3_PRINT_EVERY_N_FRAMES = 30
RING3_FRAME_TIMEOUT_MS = 1500
# 瀵瑰噯鐩爣鍧囦互妫€娴嬪浘鍧愭爣涓哄崟浣嶏紝涓嶅惈搴曢儴 60px 淇℃伅鍖恒€?
# 褰撳墠浠呰瘑鍒?鏄剧ず瀵瑰噯鐘舵€侊紱搴曠洏鑷姩绾犲亸灏嗗湪閲嶆柊鏍囧畾鍚庢帴鍏ャ€?
RING3_ALIGN_TARGET_CENTER = None        # None=妫€娴嬪浘涓績锛涙爣瀹氬悗鍙啓 (x, y)锛屼緥濡?(160, 90)
RING3_ALIGN_TARGET_YAW_DEG = 0.0         # 0=姘村钩锛涘畨瑁呭瓨鍦ㄥ浐瀹氬亸瑙掓椂鍙爣瀹氭鍊?
RING3_ALIGN_YAW_TOLERANCE_DEG = 0.5
RING3_ALIGN_X_TOLERANCE_PX = 2.0
RING3_ALIGN_Y_TOLERANCE_PX = 2.0
RING3_ALIGN_CONFIRM_FRAMES = 2          # 涓や釜瀹為檯绋冲畾妫€娴嬪抚鍚屾椂婊¤冻瑙掑害/浣嶇疆
# Staged R2 approach. Scales start from the old 4:3 calibration, adjusted
# for 320x180 full-field pixels; calibrate on the installed camera.
RING3_MM_PER_PIXEL_X = (150.0 / 83.0) * (4.0 / 3.0)
RING3_MM_PER_PIXEL_Y = (100.0 / 51.0) * (4.0 / 3.0)
RING3_R2_ASSOCIATION_GATE_PX = 38.0
# 棣栨鑾峰彇鍦嗙幆2鏃剁殑鐢婚潰鍏堥獙涓績锛屽崟浣嶄负妫€娴嬪浘鍍忓儚绱狅紱鏁板瓧2涓嶅彲璇绘椂
# 浠嶅彧鍏佽鍦ㄨ涓績闄勮繎瀵绘壘鍊欓€夛紝閬垮厤鎶婂渾鐜?/3閿佹垚鍦嗙幆2銆?
RING3_R2_INITIAL_CENTER_PX = None
RING3_CENTER_REACQUIRE_PX = 6.0
RING3_TRANSLATION_KP = 0.8
RING3_MAX_SPEED_MM_S = 35
RING3_MIN_SPEED_MM_S = 8
RING3_YAW_SIGN = -1.0             # 瀹炴満鑻ヨ秺璋冭秺鏂滐紝灏?-1.0 鏀逛负 +1.0 鍙嶈浆鏃嬭浆鏂瑰悜銆?
RING3_YAW_KP_MRAD_S_PER_DEG = 18.0
RING3_MAX_YAW_MRAD_S = 100
RING3_MIN_YAW_MRAD_S = 15
RING3_POSITION_FLAG_STAGED = 0x02 # Paired 0x22 then 0x24; STM32 also updated.
# =============================================================================


def ring3_prepare_detection_frame(frame):
    """鏁村箙绛夋瘮渚嬬缉灏忥紝涓嶈杈癸紱杩斿洖鐙珛鍍忕礌瀛樺偍锛屼緵閲婃斁鐩告満缂撳啿鍚庝娇鐢ㄣ€?"""
    height, width = frame.shape[:2]
    target_w = min(RING3_DETECT_WIDTH, width)
    target_h = max(1, int(round(height * target_w / float(width))))
    if (target_w, target_h) == (width, height):
        return frame.copy()
    return cv2.resize(frame, (target_w, target_h), interpolation=cv2.INTER_AREA)


def ring3_extract_observations(frame, clahe=None):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    if clahe is not None:
        gray = clahe.apply(gray)
    blur = cv2.GaussianBlur(gray, (RING3_BLUR_SIZE, RING3_BLUR_SIZE), RING3_BLUR_SIGMA)
    edges = cv2.Canny(blur, RING3_CANNY_LOW, RING3_CANNY_HIGH)
    # SIMPLE 淇濈暀杞粨杞姌鐐癸紝閬垮厤瀵圭洿绾夸笂鐨勫ぇ閲忛噸澶嶇偣鍋氭き鍦嗘嫙鍚堛€?
    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    observations = []
    for contour in sorted(contours, key=len, reverse=True)[:RING3_MAX_CONTOURS]:
        if len(contour) < max(5, RING3_MIN_CONTOUR_POINTS):
            continue
        _, _, box_w, box_h = cv2.boundingRect(contour)
        if min(box_w, box_h) < 4:
            continue
        try:
            center, axes, angle = cv2.fitEllipse(contour)
        except cv2.error:
            continue
        values = np.asarray((*center, *axes, angle), dtype=np.float64)
        if not np.all(np.isfinite(values)):
            continue
        major, minor = max(axes), min(axes)
        if minor < RING3_MIN_MINOR_AXIS_PX or major > RING3_MAX_MAJOR_AXIS_PX:
            continue
        if minor / major < RING3_MIN_ELLIPSE_ASPECT:
            continue
        observations.append({"center": np.asarray(center, dtype=np.float64),
                             "axes": axes, "angle": float(angle), "major": major})
        if len(observations) >= RING3_MAX_OBSERVATIONS:
            break
    return observations, edges


def ring3_cluster_observations(observations,
                               min_support=RING3_MIN_CLUSTER_SUPPORT,
                               min_bands=RING3_MIN_DIAMETER_BANDS):
    """鍙傝€冨伐绋嬬殑骞舵煡闆嗚仛绫伙紝鍚屼竴鐜殑澶氭潯鍚屽績杞粨鍚堝苟鎴愪竴涓€欓€夈€?"""
    parent = list(range(len(observations)))

    def root(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    if observations:
        centers = np.asarray([item["center"] for item in observations])
        dx = centers[:, 0, None] - centers[None, :, 0]
        dy = centers[:, 1, None] - centers[None, :, 1]
        nearby = np.tril(dx * dx + dy * dy <= RING3_CENTER_CLUSTER_RADIUS_PX ** 2, -1)
        firsts, seconds = np.nonzero(nearby)
        # 淇濈暀鍙傝€冪畻娉曠殑骞舵煡闆嗗悎骞惰涔夛紝鍙瀹為檯杩戦偦鎵ц Python 寰幆銆?
        for first, second in zip(firsts.tolist(), seconds.tolist()):
            parent[root(second)] = root(first)
    groups = {}
    for index, observation in enumerate(observations):
        groups.setdefault(root(index), []).append(observation)
    candidates = []
    for group in groups.values():
        diameters = sorted(item["major"] for item in group)
        bands = []
        for diameter in diameters:
            if not bands or diameter - bands[-1] > RING3_DIAMETER_BAND_GAP_PX:
                bands.append(diameter)
        if len(group) < min_support or len(bands) < min_bands:
            continue
        center = np.median(np.asarray([item["center"] for item in group]), axis=0)
        effective = float(np.median(diameters[-min(4, len(diameters)):]))
        centered = [item for item in group
                    if math.hypot(float(item["center"][0] - center[0]),
                                  float(item["center"][1] - center[1])) <= max(1.5, effective * .08)]
        outer = max(centered or group, key=lambda item: item["major"])
        candidates.append({"center": center, "axes": outer["axes"],
                           "angle": outer["angle"], "diameter": effective,
                           "support": len(group), "bands": len(bands)})
    return sorted(candidates, key=lambda item: (item["support"], item["bands"]),
                  reverse=True)[:RING3_MAX_RING_CANDIDATES]


def ring3_select_boundary_lines(segments, full_width, full_height):
    """浠庣嚎娈典腑閫夋嫨鍥惧儚涓娿€佷笅涓ゆ潯闀挎í绾垮苟璁＄畻鍏卞悓鏂瑰悜銆?

    鍥句腑涓夋潯闇€瑕佸钩琛岀殑绾垮垎鍒槸涓婅竟鐣屻€佷笁鍦嗙幆涓績绾垮拰涓嬭竟鐣屻€?
    杩欓噷鍏堝彧閫夋嫨涓婁笅杈圭晫锛涗腑蹇冪嚎鐢变笁鍦嗙幆涓績鍙﹁璁＄畻銆傜煭绾裤€佺珫绾?
    鍜屼綅浜庡渾鐜腑闂村尯鍩熺殑杞粨涓嶄細鍙備笌鍙傝€冩柟鍚戙€?
    """
    max_angle = float(RING3_REFERENCE_MAX_ANGLE_DEG)
    min_length = max(float(RING3_REFERENCE_HOUGH_MIN_LINE_LENGTH),
                     float(full_width) * RING3_REFERENCE_MIN_LENGTH_RATIO)
    top_limit = float(full_height) * RING3_REFERENCE_TOP_RATIO
    bottom_limit = float(full_height) * RING3_REFERENCE_BOTTOM_RATIO
    selected = {"top": None, "bottom": None}
    for segment in segments or ():
        if len(segment) < 4:
            continue
        x1, y1, x2, y2 = (float(value) for value in segment[:4])
        dx, dy = x2 - x1, y2 - y1
        length = math.hypot(dx, dy)
        if not math.isfinite(length) or length < min_length:
            continue
        angle = (math.degrees(math.atan2(dy, dx)) + 90.0) % 180.0 - 90.0
        if abs(angle) > max_angle:
            continue
        mid_y = (y1 + y2) * 0.5
        band = "top" if mid_y <= top_limit else "bottom" if mid_y >= bottom_limit else None
        if band is None:
            continue
        score = length * max(0.0, 1.0 - abs(angle) / max_angle)
        current = selected[band]
        if current is None or score > current["score"]:
            selected[band] = {"segment": (int(round(x1)), int(round(y1)),
                                           int(round(x2)), int(round(y2))),
                              "angle_deg": angle, "length_px": length,
                              "score": score}
    angles = [item["angle_deg"] for item in selected.values() if item is not None]
    parallel_angle = float(np.median(np.asarray(angles))) if angles else 0.0
    spread = max((abs(angle - parallel_angle) for angle in angles), default=180.0)
    return {"top": selected["top"], "bottom": selected["bottom"],
            "count": len(angles),
            "top_angle_deg": (selected["top"]["angle_deg"]
                              if selected["top"] is not None else None),
            "bottom_angle_deg": (selected["bottom"]["angle_deg"]
                                 if selected["bottom"] is not None else None),
            "parallel_angle_deg": parallel_angle,
            "spread_deg": float(spread)}


def ring3_detect_gray_boundary(frame, clahe=None, min_ratio=None,
                               max_ratio=None, edge_type="GRAY_EDGE",
                               min_support_ratio=None):
    """Detect a broad horizontal intensity transition and fit a reference line."""
    try:
        height, width = frame.shape[:2]
        if height < 20 or width < 20:
            return None
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if clahe is not None:
            gray = clahe.apply(gray)
        smooth = cv2.GaussianBlur(gray, (9, 9), 1.2)
        gradient = np.abs(cv2.Sobel(smooth, cv2.CV_32F, 0, 1, ksize=3))
        min_ratio = (RING3_GRAY_EDGE_BOTTOM_MIN_RATIO if min_ratio is None
                     else float(min_ratio))
        max_ratio = (RING3_GRAY_EDGE_BOTTOM_MAX_RATIO if max_ratio is None
                     else float(max_ratio))
        is_gray_boundary = edge_type == "GRAY_EDGE"
        min_support_ratio = (RING3_GRAY_EDGE_BOTTOM_SUPPORT_RATIO
                             if min_support_ratio is None and is_gray_boundary else
                             RING3_GRAY_EDGE_MIN_SUPPORT_RATIO
                             if min_support_ratio is None else float(min_support_ratio))
        y0 = max(1, int(round(height * min_ratio)))
        y1 = min(height - 2, int(round(height * max_ratio)))
        x0, x1 = 2, width - 2
        if y1 <= y0:
            return None
        if is_gray_boundary:
            # The lower boundary is a broad gray/white transition. Its
            # median brightness step is more stable than a Sobel percentile
            # dominated by the ring rims.
            profile = np.median(smooth[y0:y1, x0:x1], axis=1)
            row_scores = np.abs(np.gradient(profile))
        else:
            row_scores = np.percentile(gradient[y0:y1, x0:x1], 60, axis=1)
        peak_offset = int(np.argmax(row_scores))
        peak_score = float(row_scores[peak_offset])
        baseline = float(np.median(row_scores))
        if not math.isfinite(peak_score) or not math.isfinite(baseline):
            return None
        min_prominence = (0.25 if is_gray_boundary
                          else RING3_GRAY_EDGE_MIN_PROMINENCE)
        if peak_score - baseline < min_prominence:
            return None
        center_y = y0 + peak_offset
        # With an oblique camera the same boundary crosses many rows from
        # left to right. A width-based window keeps enough support to fit it.
        search_half = max(6, int(round(height * 0.08)),
                          int(round((y1 - y0) * 0.50)) if is_gray_boundary else 0,
                          int(round(width * RING3_BOUNDARY_SEARCH_HALF_WIDTH_RATIO)))
        points = []
        threshold = max(baseline + 0.10 * (peak_score - baseline), peak_score * 0.20)
        for x in range(x0, x1, 3):
            lo = max(y0, center_y - search_half)
            hi = min(y1, center_y + search_half + 1)
            column = gradient[lo:hi, x]
            if column.size == 0:
                continue
            offset = int(np.argmax(column))
            score = float(column[offset])
            if score >= threshold:
                points.append((float(x), float(lo + offset), score))
        support_ratio = len(points) / float(max(1, (x1 - x0) // 3))
        def gray_profile_fallback():
            if not is_gray_boundary or not row_scores.size:
                return None
            profile_peak = float(np.max(row_scores))
            profile_base = float(np.median(row_scores))
            if (not math.isfinite(profile_peak) or
                    profile_peak - profile_base < 0.20):
                return None
            profile_y = int(y0 + np.argmax(row_scores))
            return {
                "segment": (int(x0), profile_y, int(x1 - 1), profile_y),
                "angle_deg": 0.0,
                "length_px": float(x1 - x0),
                "score": profile_peak,
                "support_ratio": 1.0,
                "type": "GRAY_PROFILE",
            }
        if support_ratio < min_support_ratio:
            return gray_profile_fallback()
        xs = np.asarray([point[0] for point in points], dtype=np.float64)
        ys = np.asarray([point[1] for point in points], dtype=np.float64)
        slope, intercept = np.polyfit(xs, ys, 1)
        residual = np.abs(ys - (slope * xs + intercept))
        limit = max(2.5, float(np.median(residual)) * 2.5)
        keep = residual <= limit
        if int(np.count_nonzero(keep)) < max(8, int(len(points) * 0.30)):
            return gray_profile_fallback()
        slope, intercept = np.polyfit(xs[keep], ys[keep], 1)
        fitted_residual = np.abs(ys[keep] - (slope * xs[keep] + intercept))
        # A ring rim can cover many columns but remains curved. Require the
        # retained edge points to form an actually straight scene boundary.
        if (not fitted_residual.size or
                float(np.median(fitted_residual)) >
                (RING3_GRAY_EDGE_MAX_RESIDUAL_PX if is_gray_boundary else
                 RING3_REFERENCE_MAX_LINE_RESIDUAL_PX) or
                float(np.percentile(fitted_residual, 90)) >
                (RING3_GRAY_EDGE_MAX_RESIDUAL_PX if is_gray_boundary else
                 RING3_REFERENCE_MAX_LINE_RESIDUAL_PX) * 2.0):
            return gray_profile_fallback()
        y_start = float(slope * x0 + intercept)
        y_end = float(slope * (x1 - 1) + intercept)
        angle = math.degrees(math.atan2(slope, 1.0))
        if not math.isfinite(angle) or abs(angle) > RING3_REFERENCE_MAX_ANGLE_DEG:
            return gray_profile_fallback()
        return {
            "segment": (int(x0), int(round(y_start)), int(x1 - 1), int(round(y_end))),
            "angle_deg": float(angle),
            "length_px": float(math.hypot(x1 - x0, y_end - y_start)),
            "score": peak_score,
            "support_ratio": float(support_ratio),
            "type": edge_type,
        }
    except (cv2.error, ValueError, TypeError, np.linalg.LinAlgError):
        return None


def ring3_detect_black_boundary(frame, clahe=None):
    """Fallback for the thin upper black line when Hough has too few votes."""
    return ring3_detect_gray_boundary(
        frame, clahe, RING3_BLACK_EDGE_TOP_MIN_RATIO,
        RING3_BLACK_EDGE_TOP_MAX_RATIO, "BLACK_EDGE",
        RING3_BLACK_EDGE_MIN_SUPPORT_RATIO)


def ring3_detect_boundary_lines(frame, clahe=None):
    """妫€娴嬪満鍦颁笂涓嬮暱杈圭晫绾匡紝渚涗笁鍦嗙幆骞宠搴﹁绠椾娇鐢ㄣ€?"""
    try:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if clahe is not None:
            gray = clahe.apply(gray)
        blur = cv2.GaussianBlur(gray, (RING3_BLUR_SIZE, RING3_BLUR_SIZE), RING3_BLUR_SIGMA)
        edges = cv2.Canny(blur, RING3_CANNY_LOW, RING3_CANNY_HIGH)
        detected = cv2.HoughLinesP(edges, 1.0, np.pi / 180.0,
                                   threshold=RING3_REFERENCE_HOUGH_THRESHOLD,
                                   minLineLength=RING3_REFERENCE_HOUGH_MIN_LINE_LENGTH,
                                   maxLineGap=RING3_REFERENCE_HOUGH_MAX_LINE_GAP)
        segments = [] if detected is None else [tuple(int(v) for v in line[0])
                                                  for line in detected]
        result = ring3_select_boundary_lines(segments, frame.shape[1], frame.shape[0])
        hough_top = result.get("top")
        edge_top = ring3_detect_black_boundary(frame, clahe)
        # The column-fit candidate spans the complete image and has explicit
        # support/residual checks. Prefer it over a short Hough segment, which
        # can be a curved ring rim; Hough remains the fallback for very faint
        # lines that do not produce enough gradient support.
        result["top"] = edge_top if edge_top is not None else hough_top
        gray_bottom = ring3_detect_gray_boundary(frame, clahe)
        # The lower scene boundary is a gray-white transition, so a black-line
        # Hough candidate is never accepted as the bottom reference.
        result["bottom"] = gray_bottom
        result["top_type"] = ("BLACK_EDGE" if edge_top is not None else
                               "BLACK_HOUGH" if hough_top is not None else "NONE")
        result["bottom_type"] = "GRAY_EDGE" if gray_bottom is not None else "NONE"
        angles = [item["angle_deg"] for item in (result.get("top"), gray_bottom)
                  if item is not None]
        result["count"] = len(angles)
        result["spread_deg"] = (max(angles) - min(angles)) if len(angles) >= 2 else 180.0
        result["parallel_angle_deg"] = float(np.median(np.asarray(angles))) if angles else 0.0
        result["bottom_angle_deg"] = None if gray_bottom is None else gray_bottom["angle_deg"]
        result["available"] = True
        return result
    except Exception:
        # 瑙嗚鍙傝€冪嚎涓㈠け鏃剁敱涓婂眰鍙戝竷鏃犳晥绾跨姸鎬侊紝绂佹璇姤宸插榻愩€?
        result = ring3_select_boundary_lines((), frame.shape[1], frame.shape[0])
        result["available"] = False
        return result


def ring3_select_triple(candidates, full_width, r2_anchor=None):
    """涓夌幆璺ㄥ害銆佸叡绾挎€у拰灏哄/闂磋窛鎵撳垎锛涗笁鐜潎瀹炴祴锛屼笉鐢?P2 澶栨帹銆?"""
    best = None
    points = [(float(item["center"][0]), float(item["center"][1])) for item in candidates]
    pair_distances = {}
    for a in range(len(points)):
        for b in range(a):
            pair_distances[a, b] = math.hypot(points[a][0] - points[b][0], points[a][1] - points[b][1])
    for indices in combinations(range(len(candidates)), 3):
        triple = tuple(candidates[i] for i in indices)
        span, first, third = max((pair_distances[indices[a], indices[b]], a, b)
                                for a in range(3) for b in range(a))
        if span < full_width * RING3_MIN_STATION_SPAN_RATIO or span < 1e-6:
            continue
        middle = 3 - first - third
        p0, p1, p2 = (points[indices[i]] for i in (first, middle, third))
        dx, dy = p2[0] - p0[0], p2[1] - p0[1]
        ox, oy = p1[0] - p0[0], p1[1] - p0[1]
        fraction = (ox * dx + oy * dy) / (span * span)
        collinearity = abs(dx * oy - dy * ox) / (span * span)
        if not .2 < fraction < .8 or collinearity > RING3_MAX_COLLINEARITY_ERROR_RATIO:
            continue
        end1, end3 = sorted((triple[first], triple[third]), key=lambda item: item["center"][0],
                            reverse=RING3_RING1_SIDE == "right")
        ordered = (end1, triple[middle], end3)
        spacing12 = math.hypot(float(ordered[1]["center"][0] - end1["center"][0]),
                               float(ordered[1]["center"][1] - end1["center"][1]))
        spacing23 = math.hypot(float(end3["center"][0] - ordered[1]["center"][0]),
                               float(end3["center"][1] - ordered[1]["center"][1]))
        ratio = spacing12 / spacing23
        if not RING3_SPACING_RATIO_RANGE[0] <= ratio <= RING3_SPACING_RATIO_RANGE[1]:
            continue
        if (r2_anchor is not None and
                float(np.linalg.norm(ordered[1]["center"] - np.asarray(r2_anchor))) >
                RING3_R2_ASSOCIATION_GATE_PX):
            continue
        balance = abs(math.log(ratio))
        geometry = math.exp(-10 * collinearity - .5 * balance)
        confidence = (.55 * geometry + .25 * min(1.0, min(i["support"] for i in ordered) / 10.0)
                      + .20 * min(1.0, min(i["bands"] for i in ordered) / 6.0))
        if confidence < RING3_MIN_CONFIDENCE:
            continue
        penalty = 0.0
        for item, spacing in zip(ordered, (spacing12, (spacing12 + spacing23) / 2, spacing23)):
            size = item["diameter"] / spacing
            penalty += max(0.0, .25 - size) + max(0.0, size - 1.10)
        score = (8 * collinearity + .35 * balance + 2 * penalty
                 - .015 * sum(item["support"] for item in ordered))
        if best is None or score < best[0]:
            best = (score, ordered, ratio, confidence, collinearity)
    return best


class ThreeRingDetector:
    def __init__(self):
        self.samples = deque(maxlen=RING3_STABLE_FRAMES)
        self.roi = None
        self.roi_failures = 0
        self.r2_anchor = None
        self.last_measured = None
        self.misses = 0
        self.boundary_cache = None
        self.boundary_frame_index = -RING3_BOUNDARY_DETECT_EVERY_N_FRAMES
        self.frame_index = 0
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)) if RING3_USE_CLAHE else None

    def _search(self, frame, roi=None):
        x0, y0, x1, y1 = roi if roi is not None else (0, 0, frame.shape[1], frame.shape[0])
        started = ring3_time.perf_counter()
        observations, local_edges = ring3_extract_observations(frame[y0:y1, x0:x1], self.clahe)
        extracted = ring3_time.perf_counter()
        candidates = ring3_cluster_observations(observations)
        clustered = ring3_time.perf_counter()
        for candidate in candidates:
            candidate["center"] += np.asarray((x0, y0))
        edges = None
        if RING3_SHOW_EDGES:
            edges = np.zeros(frame.shape[:2], np.uint8)
            edges[y0:y1, x0:x1] = local_edges
        selection = ring3_select_triple(candidates, frame.shape[1], self.r2_anchor)
        if selection is None:
            # Re-test actual measured relaxed rings with the same geometry,
            # confidence and locked-R2 gates; never extrapolate missing rings.
            relaxed = ring3_cluster_observations(
                observations, RING3_R2_MIN_CLUSTER_SUPPORT,
                RING3_R2_MIN_DIAMETER_BANDS)
            for candidate in relaxed:
                candidate["center"] += np.asarray((x0, y0))
            candidates = relaxed
            selection = ring3_select_triple(candidates, frame.shape[1], self.r2_anchor)
        timings = {"extract": (extracted - started) * 1000,
                   "cluster": (clustered - extracted) * 1000,
                   "triple": (ring3_time.perf_counter() - clustered) * 1000}
        return selection, candidates, edges, len(observations), timings

    def detect(self, frame):
        started = ring3_time.perf_counter()
        now = ring3_time.monotonic()
        if self.last_measured is not None and now - self.last_measured > RING3_MISS_HOLD_SECONDS:
            self.samples.clear()
            self.last_measured = None
        selection, candidates, edges, count, timings = self._search(frame, self.roi)
        # Reference boundaries change slowly compared with ring motion. Reuse
        # the last valid result for a few frames to keep the preview responsive.
        if (self.boundary_cache is None or
                self.frame_index - self.boundary_frame_index >= RING3_BOUNDARY_DETECT_EVERY_N_FRAMES):
            self.boundary_cache = ring3_detect_boundary_lines(frame, self.clahe)
            self.boundary_frame_index = self.frame_index
        boundary_lines = self.boundary_cache
        self.frame_index += 1
        scope = "ROI" if self.roi is not None else "FULL"
        if self.roi is not None and selection is None:
            self.roi_failures += 1
            if self.roi_failures >= RING3_ROI_FALLBACK_AFTER_FAILURES:
                self.roi = None
                self.roi_failures = 0
                selection, candidates, edges, count, fallback_times = self._search(frame)
                timings = {key: value + fallback_times[key] for key, value in timings.items()}
                scope = "FULL"
        elif selection is not None:
            self.roi_failures = 0
        result = {"detected": False, "stable": False, "centers": (), "ellipses": (),
                  "raw_centers": (), "raw_yaw_deg": 0.0,
                  "confidence": 0.0, "yaw_deg": 0.0, "spacing_ratio": 0.0,
                  "jitter": 0.0, "samples": 0, "scope": scope, "roi": self.roi,
                  "candidates": candidates, "edges": edges, "observations": count,
                  "processing_ms": 0.0, "stage_ms": timings, "reason": "NO VALID TRIPLE",
                  "history_hold": False, "triple_stage": True,
                  "boundary_lines": boundary_lines}
        if selection is None:
            self.misses += 1
            missing_only = count == 0 or len(candidates) < 3
            result["history_hold"] = bool(missing_only and self.last_measured is not None and
                self.misses <= RING3_MISS_HOLD_FRAMES and
                now - self.last_measured <= RING3_MISS_HOLD_SECONDS)
            if not result["history_hold"]:
                self.samples.clear()
                self.last_measured = None
            if count == 0:
                result["reason"] = "NO ELLIPSES"
            elif len(candidates) < 3:
                result["reason"] = "NEED 3 RINGS"
        else:
            _, ordered, ratio, confidence, _ = selection
            raw_centers = np.asarray([item["center"] for item in ordered])
            raw_delta = raw_centers[2] - raw_centers[0]
            raw_yaw = (math.degrees(math.atan2(raw_delta[1], raw_delta[0])) + 90) % 180 - 90
            result.update(detected=True, centers=tuple(tuple(p) for p in raw_centers),
                          raw_centers=tuple(tuple(p) for p in raw_centers), raw_yaw_deg=raw_yaw,
                          ellipses=ordered, spacing_ratio=ratio, confidence=confidence)
            if confidence < RING3_MIN_CONFIDENCE or not RING3_SPACING_RATIO_RANGE[0] <= ratio <= RING3_SPACING_RATIO_RANGE[1]:
                self.samples.clear()
                self.last_measured = None
                result["reason"] = "LOW CONF" if confidence < RING3_MIN_CONFIDENCE else "UNBALANCED"
                # Low-quality candidates must not trap subsequent searches in their ROI.
                self.roi = None
            else:
                self.last_measured = now
                self.misses = 0
                margin = RING3_ROI_MARGIN_PX + max(max(i["axes"]) for i in ordered) / 2.0
                self.roi = (max(0, int(math.floor(raw_centers[:, 0].min() - margin))),
                            max(0, int(math.floor(raw_centers[:, 1].min() - margin))),
                            min(frame.shape[1], int(math.ceil(raw_centers[:, 0].max() + margin))),
                            min(frame.shape[0], int(math.ceil(raw_centers[:, 1].max() + margin))))
                self.samples.append(raw_centers.copy())
                stack = np.asarray(self.samples)
                centers = np.median(stack, axis=0)
                jitter = float(np.max(np.linalg.norm(stack - centers, axis=2)))
                stable = len(self.samples) == RING3_STABLE_FRAMES and jitter <= RING3_MAX_CENTER_JITTER_PX
                result.update(centers=tuple(tuple(p) for p in centers), stable=stable,
                              jitter=jitter, samples=len(self.samples))
                result["reason"] = ("STABLE" if stable else "COLLECTING" if len(self.samples) < RING3_STABLE_FRAMES else "JITTER")
            centers = np.asarray(result["centers"])
            delta = centers[2] - centers[0]
            # Direction of the actual line, independent of left/right numbering.
            result["yaw_deg"] = (math.degrees(math.atan2(delta[1], delta[0])) + 90) % 180 - 90
        result["roi"] = self.roi
        result["processing_ms"] = (ring3_time.perf_counter() - started) * 1000.0
        return result


class RingAlignmentTracker:
    """Center R2 first; only a current reliable triple can finish alignment.

    Production acquires single R2 with the legacy digit-2/pair detector.
    Current triple quality enables yaw; temporal stability gates completion.
    """

    def __init__(self, target_center=RING3_ALIGN_TARGET_CENTER, target_yaw_deg=RING3_ALIGN_TARGET_YAW_DEG):
        self.target_center = target_center
        self.target_yaw_deg = float(target_yaw_deg)
        if (not math.isfinite(self.target_yaw_deg) or RING3_ALIGN_CONFIRM_FRAMES < 1 or
                not all(math.isfinite(v) and v >= 0 for v in
                        (RING3_ALIGN_YAW_TOLERANCE_DEG, RING3_ALIGN_X_TOLERANCE_PX, RING3_ALIGN_Y_TOLERANCE_PX))):
            raise ValueError("Check ALIGN target angle, tolerances and confirmation frames")
        self.count = 0
        self.center_count = 0
        self.centered = False
        self.frame_size = None
        self.last_r2 = None
        self.r2_samples = deque(maxlen=RING3_R2_STABLE_FRAMES)
        self.last_confirmed = None

    def update(self, result, frame_shape):
        now = ring3_time.monotonic()
        if self.last_confirmed is not None and now - self.last_confirmed > RING3_MISS_HOLD_SECONDS:
            self.count = 0
            self.last_confirmed = None
        height, width = frame_shape[:2]
        target = ((width / 2.0, height / 2.0) if self.target_center is None
                  else tuple(float(v) for v in self.target_center))
        if (len(target) != 2 or not all(math.isfinite(v) for v in target) or
                not (0 <= target[0] < width and 0 <= target[1] < height)):
            raise ValueError("ALIGN_TARGET_CENTER must be inside the detection image")
        if self.frame_size != (width, height):
            self.count = self.center_count = 0
            self.centered = False
            self.last_r2 = None
            self.last_confirmed = None
            self.r2_samples.clear()
            self.frame_size = (width, height)
        alignment = {"target": target, "target_yaw_deg": self.target_yaw_deg,
                     "error_x": None, "error_y": None, "error_yaw_deg": None,
                     "angle_ok": False, "center_ok": False, "valid": False,
                     "yaw_valid": False,
                     "position_valid": False, "position_confidence": 0.0,
                     "r2": None, "r2_candidate": None, "aligned": False,
                     "boundary_parallel_ok": False, "line_angle_error_deg": None,
                     "state": "WAIT_R2", "count": 0, "required": RING3_ALIGN_CONFIRM_FRAMES}
        centers = np.asarray(result.get("raw_centers", result["centers"]), dtype=np.float64)
        yaw = result.get("raw_yaw_deg", result["yaw_deg"])
        geometry_ok = (result["detected"] and centers.shape == (3, 2) and
                       np.all(np.isfinite(centers)) and math.isfinite(yaw))
        quality_ok = (geometry_ok and math.isfinite(result["confidence"]) and
                      result["confidence"] >= RING3_MIN_CONFIDENCE and
                      RING3_SPACING_RATIO_RANGE[0] <= result["spacing_ratio"] <= RING3_SPACING_RATIO_RANGE[1])
        triple_valid = quality_ok and result["stable"]
        alignment["yaw_valid"] = bool(quality_ok and
                                        result["confidence"] >= RING3_MIN_YAW_CONFIDENCE)
        r2 = None
        confidence = 0.0
        if quality_ok:
            r2 = centers[1]
            # A new three-ring solution is allowed to finish the current
            # alignment only when its middle ring is still the R2 anchor that
            # was acquired first.  Without this gate, a neighbouring triple
            # can silently replace the locked ring after the chassis moves.
            if (self.centered and self.last_r2 is not None and
                    float(np.linalg.norm(r2 - np.asarray(self.last_r2))) >
                    RING3_R2_ASSOCIATION_GATE_PX):
                quality_ok = False
                triple_valid = False
                r2 = None
            if not quality_ok:
                alignment["yaw_valid"] = False
            else:
                confidence = result["confidence"]
                boundary = result.get("boundary_lines")
                if boundary is None:
                    # Legacy host observations omit line data; production
                    # detector results always include it.
                    boundary_parallel_ok = True
                    line_angle = yaw
                else:
                    line_angles = [boundary.get("top_angle_deg"),
                                   boundary.get("bottom_angle_deg"), yaw]
                    line_angles = [float(value) for value in line_angles
                                   if value is not None and math.isfinite(float(value))]
                    # Rotation must follow the measured ring centre line. The
                    # two scene boundaries validate parallelism, but must not
                    # average away a real ring-line tilt.
                    line_angle = yaw
                    boundary_parallel_ok = bool(
                        boundary.get("count", 0) >= 2 and
                        boundary.get("spread_deg", 180.0) <= RING3_REFERENCE_PARALLEL_TOLERANCE_DEG and
                        len(line_angles) == 3 and
                        max(abs(value - line_angle) for value in line_angles) <=
                            RING3_REFERENCE_PARALLEL_TOLERANCE_DEG)
                alignment["boundary_parallel_ok"] = boundary_parallel_ok
                alignment["line_angle_error_deg"] = (line_angle - self.target_yaw_deg + 90.) % 180. - 90.
                alignment["error_yaw_deg"] = alignment["line_angle_error_deg"]
                alignment["angle_ok"] = abs(alignment["error_yaw_deg"]) <= RING3_ALIGN_YAW_TOLERANCE_DEG
        elif not geometry_ok:
            reference = np.asarray(self.last_r2 if self.last_r2 is not None else target)
            ranked = []
            for item in result.get("candidates", ()):
                point = np.asarray(item["center"], dtype=np.float64)
                if (point.shape != (2,) or not np.all(np.isfinite(point)) or
                        item["support"] < RING3_R2_MIN_CLUSTER_SUPPORT or
                        item["bands"] < RING3_R2_MIN_DIAMETER_BANDS):
                    continue
                distance = float(np.linalg.norm(point - reference))
                if self.last_r2 is not None and distance > RING3_R2_ASSOCIATION_GATE_PX:
                    continue
                ranked.append((distance, item))
            ranked.sort(key=lambda entry: entry[0])
            # Ambiguous initial acquisition must wait instead of picking a neighbour.
            if ranked and (len(ranked) == 1 or ranked[1][0] - ranked[0][0] >= 8.0):
                item = ranked[0][1]
                r2 = np.asarray(item["center"], dtype=np.float64)
                confidence = item.get("confidence", .55 + .25 * min(1., item["support"] / 10.) + .20 * min(1., item["bands"] / 6.))
                alignment["r2_candidate"] = item
        minimum_confidence = (RING3_MIN_CONFIDENCE if quality_ok
                              else RING3_R2_MIN_CONFIDENCE)
        hold_confirmation = bool(result.get("history_hold", False) and not geometry_ok and
            self.last_confirmed is not None and now - self.last_confirmed <= RING3_MISS_HOLD_SECONDS)
        if r2 is None or confidence < minimum_confidence:
            if not hold_confirmation:
                self.count = 0
            self.center_count = 0
            self.r2_samples.clear()
            # Losing three-ring geometry is not evidence that R2 moved.
            # Keep searching for the triple, but publish invalid motion until
            # a current measurement returns. A measured >6px drift below
            # explicitly re-enters R2 approach.
            alignment["state"] = "WAIT_TRIPLE" if self.centered else "WAIT_R2"
            alignment["count"] = self.count
            return alignment
        self.last_r2 = tuple(r2)
        self.r2_samples.append(r2.copy())
        stack = np.asarray(self.r2_samples)
        jitter = float(np.max(np.linalg.norm(stack - np.median(stack, axis=0), axis=1)))
        position_valid = (len(self.r2_samples) >= RING3_R2_STABLE_FRAMES and
                          jitter <= RING3_MAX_CENTER_JITTER_PX)
        ex, ey = float(r2[0] - target[0]), float(r2[1] - target[1])
        center_ok = abs(ex) <= RING3_ALIGN_X_TOLERANCE_PX and abs(ey) <= RING3_ALIGN_Y_TOLERANCE_PX
        alignment.update(r2=tuple(r2), error_x=ex, error_y=ey, center_ok=center_ok,
                         position_valid=position_valid, position_confidence=confidence,
                         valid=bool(triple_valid))
        if not position_valid:
            self.count = self.center_count = 0
            alignment["state"] = "COLLECT_R2"
            return alignment
        if abs(ex) > RING3_CENTER_REACQUIRE_PX or abs(ey) > RING3_CENTER_REACQUIRE_PX:
            self.centered = False
        self.center_count = min(self.center_count + 1, RING3_R2_CENTER_CONFIRM_FRAMES) if center_ok else 0
        if self.center_count >= RING3_R2_CENTER_CONFIRM_FRAMES:
            self.centered = True
        if not self.centered:
            self.count = 0
            alignment["state"] = "APPROACH_R2"
        elif not quality_ok:
            if not hold_confirmation or not center_ok:
                self.count = 0
            alignment["state"] = "WAIT_TRIPLE"
        elif not alignment["boundary_parallel_ok"]:
            self.count = 0
            alignment["state"] = "LINE_CHECK"
        elif not alignment["angle_ok"] or not center_ok:
            self.count = 0
            alignment["state"] = "PARALLEL_ALIGN"
        elif not triple_valid:
            self.count = 0
            alignment["state"] = "COLLECT_TRIPLE"
        else:
            self.count = min(self.count + 1, RING3_ALIGN_CONFIRM_FRAMES)
            self.last_confirmed = now
            alignment["aligned"] = self.count >= RING3_ALIGN_CONFIRM_FRAMES
            alignment["state"] = "ALIGNED" if alignment["aligned"] else "HOLD"
        alignment["count"] = self.count
        if result.get("triple_stage", False) and not geometry_ok:
            # A current single-ring observation may detect drift/re-enter
            # acquisition, but cannot move the chassis in the triple stage.
            alignment["position_valid"] = False
        return alignment


# Calibration-only settings. These do not send motion commands.
CSV_PATH = os.path.join(os.path.dirname(__file__), "ring_target_calibration.csv")
AUTO_LOG_INTERVAL_S = 0.50
MAX_COMMAND_QUEUE = 8
FEATURE_NAMES = ("bias", "r1_x", "r1_y", "r2_x", "r2_y", "r3_x", "r3_y", "yaw_deg")
CSV_FIELDS = ("timestamp", "frame", "r1_x", "r1_y", "r2_x", "r2_y", "r3_x", "r3_y",
              "yaw_deg", "confidence", "jitter", "stable", "alignment_state", "aligned",
              "error_x", "error_y", "error_yaw_deg", "dm_target", "extend_target", "note")


class CalibrationLog:
    def __init__(self, path):
        self.path = path
        if not os.path.exists(path) or os.path.getsize(path) == 0:
            with open(path, "w", newline="") as stream:
                csv.DictWriter(stream, fieldnames=CSV_FIELDS).writeheader()

    def append(self, sample, dm_target="", extend_target="", note=""):
        row = dict(sample)
        row.update(dm_target=dm_target, extend_target=extend_target, note=note)
        with open(self.path, "a", newline="") as stream:
            csv.DictWriter(stream, fieldnames=CSV_FIELDS).writerow(row)

    def fit(self):
        rows = []
        with open(self.path, "r", newline="") as stream:
            for row in csv.DictReader(stream):
                try:
                    dm = float(row["dm_target"])
                    extend = float(row["extend_target"])
                    values = [float(row[name]) for name in FEATURE_NAMES[1:]]
                except (KeyError, TypeError, ValueError):
                    continue
                if all(math.isfinite(value) for value in (dm, extend, *values)):
                    rows.append((np.asarray([1.0, *values], dtype=np.float64), dm, extend))
        if len(rows) < len(FEATURE_NAMES):
            return None, "need at least %d labeled rows, got %d" % (len(FEATURE_NAMES), len(rows))
        design = np.asarray([item[0] for item in rows])
        dm_values = np.asarray([item[1] for item in rows])
        extend_values = np.asarray([item[2] for item in rows])
        dm_coef, _, _, _ = np.linalg.lstsq(design, dm_values, rcond=None)
        extend_coef, _, _, _ = np.linalg.lstsq(design, extend_values, rcond=None)
        return (dm_coef, extend_coef, len(rows)), None


def _format_formula(name, coefficients):
    terms = ["%.8g" % coefficients[0]]
    for coefficient, feature in zip(coefficients[1:], FEATURE_NAMES[1:]):
        terms.append("%+.8g*%s" % (coefficient, feature))
    return "%s = %s" % (name, " ".join(terms))


def make_sample(result, alignment, frame_index):
    centers = np.asarray(result.get("raw_centers", ()), dtype=np.float64)
    if centers.shape != (3, 2) or not np.all(np.isfinite(centers)):
        return None
    return {
        "timestamp": "%.3f" % time.time(), "frame": frame_index,
        "r1_x": "%.4f" % centers[0, 0], "r1_y": "%.4f" % centers[0, 1],
        "r2_x": "%.4f" % centers[1, 0], "r2_y": "%.4f" % centers[1, 1],
        "r3_x": "%.4f" % centers[2, 0], "r3_y": "%.4f" % centers[2, 1],
        "yaw_deg": "%.6f" % float(result.get("raw_yaw_deg", result.get("yaw_deg", 0.0))),
        "confidence": "%.6f" % float(result.get("confidence", 0.0)),
        "jitter": "%.6f" % float(result.get("jitter", 0.0)),
        "stable": int(bool(result.get("stable", False))),
        "alignment_state": alignment.get("state", ""),
        "aligned": int(bool(alignment.get("aligned", False))),
        "error_x": "" if alignment.get("error_x") is None else alignment["error_x"],
        "error_y": "" if alignment.get("error_y") is None else alignment["error_y"],
        "error_yaw_deg": "" if alignment.get("error_yaw_deg") is None else alignment["error_yaw_deg"],
        "dm_target": "", "extend_target": "", "note": "",
    }


def _draw_ellipse(frame, item, color, thickness=1):
    center = tuple(int(round(value)) for value in item["center"])
    radii = tuple(max(1, int(round(value / 2.0))) for value in item["axes"])
    cv2.ellipse(frame, center, radii, item["angle"], 0, 360, color, thickness)


def ring3_draw_boundary_lines(view, boundary_lines):
    """Draw the black upper line and gray-white lower transition separately."""
    if not boundary_lines:
        return
    for name, color, label in (("top", (255, 0, 255), "TOP"),
                               ("bottom", (0, 255, 255), "BOTTOM")):
        item = boundary_lines.get(name)
        if item is None:
            continue
        x1, y1, x2, y2 = item["segment"]
        cv2.line(view, (x1, y1), (x2, y2), color, 2)
        cv2.putText(view, label, (max(0, x1 + 3), max(12, y1 - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, .36, color, 1)


def draw_calibration_view(frame, result, alignment, fps):
    view = frame.copy()
    if result.get("detected"):
        centers = result.get("raw_centers", result.get("centers", ()))
        points = [tuple(int(round(value)) for value in center) for center in centers]
        if len(points) == 3:
            cv2.polylines(view, [np.asarray(points, np.int32)], False, (255, 0, 255), 1)
        colors = ((0, 180, 255), (0, 255, 0), (255, 160, 0))
        for index, (point, item, color) in enumerate(zip(points, result.get("ellipses", ()), colors), 1):
            _draw_ellipse(view, item, color, 2)
            cv2.drawMarker(view, point, color, cv2.MARKER_CROSS, 10, 1)
            cv2.putText(view, "R%d=(%d,%d)" % (index, point[0], point[1]),
                        (max(0, point[0] + 5), max(12, point[1] - 7)),
                        cv2.FONT_HERSHEY_SIMPLEX, .38, color, 1)
    ring3_draw_boundary_lines(view, result.get("boundary_lines"))
    target = alignment.get("target")
    if target is not None:
        target_point = tuple(int(round(value)) for value in target)
        color = (0, 255, 0) if alignment.get("aligned") else (255, 255, 0)
        cv2.drawMarker(view, target_point, color, cv2.MARKER_CROSS, 14, 1)
    canvas = np.zeros((RING3_H, RING3_W, 3), np.uint8)
    viewport_h = RING3_H - 60
    scale = min(RING3_W / float(view.shape[1]), viewport_h / float(view.shape[0]))
    width = int(round(view.shape[1] * scale)); height = int(round(view.shape[0] * scale))
    if (width, height) != (view.shape[1], view.shape[0]):
        view = cv2.resize(view, (width, height), interpolation=cv2.INTER_AREA)
    x0, y0 = (RING3_W - width) // 2, (viewport_h - height) // 2
    canvas[y0:y0 + height, x0:x0 + width] = view
    state_color = (0, 255, 0) if alignment.get("aligned") else (0, 220, 255)
    status = "ALIGNED" if alignment.get("aligned") else alignment.get("state", "WAIT")
    ex = alignment.get("error_x"); ey = alignment.get("error_y"); yaw = alignment.get("error_yaw_deg")
    boundary = result.get("boundary_lines") or {}
    lines = ("%s %d/%d %s" % (status, alignment.get("count", 0), alignment.get("required", 0), result.get("reason", "")),
             "YAW=%s EX=%s EY=%s" % ("---" if yaw is None else "%+.2f" % yaw,
                                      "---" if ex is None else "%+.1f" % ex,
                                      "---" if ey is None else "%+.1f" % ey),
             "CONF=%.3f JITTER=%.2f FPS=%.1f" % (float(result.get("confidence", 0.0)), float(result.get("jitter", 0.0)), fps),
             "TOP=%s %.2f BOT=%s %.2f D=%.2f" %
             (boundary.get("top_type", "NONE"), float(boundary.get("top_angle_deg") or 0.0),
              boundary.get("bottom_type", "NONE"), float(boundary.get("bottom_angle_deg") or 0.0),
              float(boundary.get("spread_deg", 180.0))),
             "s <dm> <extend> [note] | f=fit | r=auto | q=quit")
    for index, text in enumerate(lines):
        cv2.putText(canvas, text, (3, viewport_h + 11 + index * 12), cv2.FONT_HERSHEY_SIMPLEX, .31, state_color, 1)
    return canvas


def start_console_reader(commands):
    # MaixVision's device runner does not provide a normal stdin stream.
    # Starting an input thread there can race multimedia teardown, so only
    # enable it when stdin explicitly reports a usable interactive console.
    try:
        import sys
        if not getattr(sys.stdin, "isatty", lambda: False)():
            return False
    except Exception:
        return False
    try:
        import _thread
        def reader():
            while True:
                try:
                    line = input().strip()
                except (EOFError, KeyboardInterrupt):
                    return
                if len(commands) < MAX_COMMAND_QUEUE:
                    commands.append(line)
        _thread.start_new_thread(reader, ())
        return True
    except Exception:
        return False


def main():
    from maix import app, camera, display, image as maix_image
    logger = CalibrationLog(CSV_PATH)
    commands = deque(maxlen=MAX_COMMAND_QUEUE)
    start_console_reader(commands)
    detector = ThreeRingDetector(); aligner = RingAlignmentTracker()
    cam = None; disp = None; sensor_frame = None; borrowed = None
    frame = None; view = None; preview = None
    last_sample = None; frame_index = 0; last_log = 0.0
    cached_result = None; cached_alignment = None
    previous = time.monotonic(); measured_fps = 0.0; auto_log = True
    try:
        disp = display.Display()
        cam = camera.Camera(RING3_CAPTURE_W, RING3_CAPTURE_H, maix_image.Format.FMT_BGR888, fps=30, buff_num=1)
        cam.skip_frames(15)
        print("ring calibration started: camera preview enabled; use console output and CSV")
        while not app.need_exit():
            sensor_frame = cam.read()
            if sensor_frame is None:
                time.sleep(.005); continue
            borrowed = maix_image.image2cv(sensor_frame, ensure_bgr=False, copy=False)
            frame = ring3_prepare_detection_frame(borrowed)
            # buff_num=1: return the borrowed camera buffer before detection/display.
            borrowed = None
            sensor_frame = None
            if (cached_result is None or
                    frame_index % RING3_DETECT_EVERY_N_FRAMES == 0):
                cached_result = detector.detect(frame)
                cached_alignment = aligner.update(cached_result, frame.shape)
            result = cached_result
            alignment = cached_alignment
            sample = make_sample(result, alignment, frame_index)
            if sample is not None:
                last_sample = sample
                now = time.monotonic()
                if auto_log and now - last_log >= AUTO_LOG_INTERVAL_S:
                    logger.append(sample); last_log = now
            now = time.monotonic(); instant_fps = 1.0 / max(1e-6, now - previous); previous = now
            measured_fps = instant_fps if frame_index == 0 else .2 * instant_fps + .8 * measured_fps
            view = draw_calibration_view(frame, result, alignment, measured_fps)
            preview = maix_image.cv2image(view, bgr=True, copy=False)
            disp.show(preview)
            preview = None
            if frame_index % 10 == 0 or alignment.get("aligned"):
                centers = result.get("raw_centers", ())
                print("RINGS state=%s aligned=%s yaw=%s centers=%s conf=%.3f jitter=%.2f fps=%.1f" %
                      (alignment.get("state", "WAIT"), alignment.get("aligned", False),
                       result.get("raw_yaw_deg", "---"), centers,
                       float(result.get("confidence", 0.0)), float(result.get("jitter", 0.0)),
                       measured_fps))
                boundary = result.get("boundary_lines") or {}
                print("LINES top=%s angle=%s bottom=%s angle=%s spread=%s" %
                      (boundary.get("top_type", "NONE"), boundary.get("top_angle_deg", "---"),
                       boundary.get("bottom_type", "NONE"), boundary.get("bottom_angle_deg", "---"),
                       boundary.get("spread_deg", "---")))
            frame_index += 1
            while commands:
                command = commands.popleft().split()
                if not command: continue
                if command[0].lower() == "q": return
                if command[0].lower() == "r": auto_log = not auto_log
                elif command[0].lower() == "f":
                    fitted, error = logger.fit()
                    print(error if error else _format_formula("dm_target", fitted[0]) + "\\n" + _format_formula("extend_target", fitted[1]))
                elif command[0].lower() == "s" and last_sample is not None and len(command) >= 3:
                    logger.append(last_sample, float(command[1]), float(command[2]), " ".join(command[3:]))
    finally:
        sensor_frame = borrowed = frame = view = preview = None
        if cam is not None:
            for name in ("close", "deinit", "stop"):
                close = getattr(cam, name, None)
                if close is not None:
                    try:
                        close()
                    except Exception:
                        pass
                    break
        cam = disp = None
        gc.collect()


if __name__ == "__main__":
    main()

