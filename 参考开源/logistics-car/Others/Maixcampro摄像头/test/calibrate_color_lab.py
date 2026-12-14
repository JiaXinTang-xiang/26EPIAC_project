"""补光后 LAB 色块标定工具。

用法：
  1. 修改下方 COLOR_ID（1 红、2 黄、3 蓝、4 绿、5 黑、6 浅蓝）。
  2. 把对应色块放到镜头中央，让它完全填满绿色采样框。
  3. 运行本程序；预热后自动采样，结束时把结果保存为 JSON。
  4. 依次修改 COLOR_ID 重复运行。相同颜色再次运行会覆盖该颜色的旧记录。

程序保存的是每帧统计值和一个保守的 LAB center/tol 建议，后续可据此融合到
主程序 main.py。主程序实际使用 OpenCV LAB（L/a/b 均为 0~255）。
"""
import os
import time

try:
    import json
except ImportError:  # pragma: no cover - MaixPy 通常使用 ujson
    import ujson as json

import cv2
import numpy as np

from maix import camera, display, image as maix_image


# ============================== 标定配置 =====================================
COLOR_ID = 2                 # 1 红 2 黄 3 蓝 4 绿 5 黑 6 浅蓝
ROI_SIZE = 40                # 全分辨率采样框边长（320x240 画面）
W, H, FPS = 320, 240, 30
WARMUP_SECONDS = 2.0         # 等待补光/自动曝光稳定
CAPTURE_SECONDS = 6.0        # 实际采样时长
MARGIN_LAB = (5, 3, 3)       # 推荐阈值额外安全边界，不是最终固定值
OUTPUT_NAME = "color_calibration_lab.json"

COLOR_NAMES = {1: "RED", 2: "YELLOW", 3: "BLUE", 4: "GREEN",
               5: "BLACK", 6: "LIGHT_BLUE"}


def _choose_output_path():
    """选择板端可写位置，优先 TF 卡，避免依赖固定挂载点。"""
    candidates = [
        "/sdcard/" + OUTPUT_NAME,
        "/data/" + OUTPUT_NAME,
        "/root/" + OUTPUT_NAME,
        "./" + OUTPUT_NAME,
    ]
    for path in candidates:
        try:
            parent = os.path.dirname(path)
            if parent and not os.path.isdir(parent):
                continue
            # 只测试打开，不清空已有文件。
            with open(path, "a"):
                pass
            return path
        except Exception:
            continue
    return None


def _percentile(values, q):
    if not values:
        return 0
    return int(round(float(np.percentile(np.asarray(values), q))))


def _channel_summary(frame_stats, prefix, margin):
    """从逐帧 median/p05/p95 汇总为建议 center/tol。"""
    meds = [row[prefix + "_med"] for row in frame_stats]
    lows = [row[prefix + "_lo"] for row in frame_stats]
    highs = [row[prefix + "_hi"] for row in frame_stats]
    center = _percentile(meds, 50)
    # 跨帧取 10%/90% 分位，避免极少数自动曝光瞬态把范围拉得过宽。
    observed_low = _percentile(lows, 10)
    observed_high = _percentile(highs, 90)
    low = max(0, observed_low - margin)
    high = min(255, observed_high + margin)
    tol = (max(0, center - low), max(0, high - center))
    return {
        "center": center,
        "observed": [observed_low, observed_high],
        "range": [low, high],
        "tol": max(tol),
    }


def summarize(frame_stats):
    margins = MARGIN_LAB
    channels = {}
    for i, name in enumerate(("L", "a", "b")):
        channels[name] = _channel_summary(
            frame_stats, "lab" + name, int(margins[i]))
    center = tuple(channels[name]["center"] for name in ("L", "a", "b"))
    low = tuple(channels[name]["range"][0] for name in ("L", "a", "b"))
    high = tuple(channels[name]["range"][1] for name in ("L", "a", "b"))
    tol = tuple(max(center[i] - low[i], high[i] - center[i])
                for i in range(3))
    return {
        "center": list(center),
        "tol": list(tol),
        "low": list(low),
        "high": list(high),
        "channels": channels,
    }


def save_report(path, color_id, frame_stats, elapsed):
    report = {"version": 1, "colors": {}}
    try:
        with open(path, "r") as stream:
            old = json.load(stream)
            if isinstance(old, dict) and isinstance(old.get("colors"), dict):
                report = old
    except Exception:
        pass

    summary = summarize(frame_stats)
    name = COLOR_NAMES[color_id]
    report["colors"][str(color_id)] = {
        "name": name,
        "captured_seconds": round(float(elapsed), 2),
        "sample_count": len(frame_stats),
        "lab": summary,
        "frames": frame_stats,
    }
    with open(path, "w") as stream:
        json.dump(report, stream)
    return summary


def _stat(channel_img, axis):
    values = channel_img[:, :, axis].astype(np.int16).reshape(-1)
    return (int(np.median(values)),
            int(np.percentile(values, 5)),
            int(np.percentile(values, 95)))


def main():
    if COLOR_ID not in COLOR_NAMES:
        raise ValueError("COLOR_ID 必须是 1~6")

    name = COLOR_NAMES[COLOR_ID]
    half = ROI_SIZE // 2
    cx, cy = W // 2, H // 2
    x1, y1, x2, y2 = cx - half, cy - half, cx + half, cy + half
    output_path = _choose_output_path()
    print("补光后 LAB 标定: %d=%s" % (COLOR_ID, name))
    print("让 %s 色块完全填满绿色采样框，预热 %.1fs，采样 %.1fs。" %
          (name, WARMUP_SECONDS, CAPTURE_SECONDS))
    print("输出文件: %s" % (output_path or "(无法写入，结束时看终端输出)"))

    cam = camera.Camera(W, H, maix_image.Format.FMT_BGR888,
                        fps=FPS, buff_num=1)
    cam.skip_frames(15)
    disp = display.Display()
    started = time.time()
    frame_stats = []
    try:
        while True:
            frame = maix_image.image2cv(cam.read(), ensure_bgr=False,
                                        copy=False)
            elapsed = time.time() - started
            roi = frame[y1:y2, x1:x2]
            hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
            lab = cv2.cvtColor(roi, cv2.COLOR_BGR2LAB)
            values = {}
            for prefix, image in (("hsv", hsv), ("lab", lab)):
                for axis, channel in enumerate(("L", "a", "b") if prefix == "lab"
                                                else ("H", "S", "V")):
                    med, lo, hi = _stat(image, axis)
                    values["%s%s_med" % (prefix, channel)] = med
                    values["%s%s_lo" % (prefix, channel)] = lo
                    values["%s%s_hi" % (prefix, channel)] = hi
            if WARMUP_SECONDS <= elapsed <= WARMUP_SECONDS + CAPTURE_SECONDS:
                frame_stats.append(values)

            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 1)
            cv2.drawMarker(frame, (cx, cy), (0, 255, 0), cv2.MARKER_CROSS, 10, 1)
            phase = "WARMUP" if elapsed < WARMUP_SECONDS else "CAPTURE"
            if elapsed > WARMUP_SECONDS + CAPTURE_SECONDS:
                phase = "DONE"
            cv2.putText(frame, "%s %s %.1fs N=%d" %
                        (name, phase, elapsed, len(frame_stats)),
                        (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        (0, 255, 255), 1)
            cv2.putText(frame, "LAB MED %d %d %d" % tuple(values["lab%s_med" % c]
                        for c in ("L", "a", "b")),
                        (4, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                        (0, 255, 0), 1)
            cv2.putText(frame, "place material fully inside box",
                        (4, H - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.38,
                        (255, 255, 255), 1)
            disp.show(maix_image.cv2image(frame, bgr=True, copy=False))
            if elapsed > WARMUP_SECONDS + CAPTURE_SECONDS:
                break

        if not frame_stats:
            raise RuntimeError("没有采到有效帧")
        summary = summarize(frame_stats)
        print("完成: %s, samples=%d" % (name, len(frame_stats)))
        print("LAB center=%s tol=%s range=%s~%s" %
              (summary["center"], summary["tol"],
               summary["low"], summary["high"]))
        if output_path:
            save_report(output_path, COLOR_ID, frame_stats, CAPTURE_SECONDS)
            print("已保存 %s；换 COLOR_ID 后再次运行即可累积六种颜色。" % output_path)
    except KeyboardInterrupt:
        print("\n手动停止，已采样 %d 帧；未自动写入不完整记录。" % len(frame_stats))
    finally:
        del cam
        del disp


if __name__ == "__main__":
    main()
