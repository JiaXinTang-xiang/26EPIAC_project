"""HSV 取值脚本：读取画面中心小方块的颜色，实时显示其 HSV 数值。

用法：把目标颜色的物料放在镜头正前方，使其充满画面中心的采样框，
屏幕上实时显示该区域的 H/S/V 中值与范围，用来逐个标定六色阈值。

操作：改下方配置选颜色编号，运行后把物料对准中心框。
每次稳定后（手动判断）按需记录屏幕数值，Ctrl+C 退出。

建议配合 test_color_mask.py：先用本脚本取 HSV，再改 color_mask 的阈值验证。
"""
import time

import cv2
import numpy as np

from maix import camera, display, image as maix_image

# =============================================================================
# 测试配置（每次人工修改这里，改完直接运行）
# =============================================================================
COLOR_ID = 1              # 当前正在标定的颜色：1红 2黄 3蓝 4绿 5黑 6浅蓝
COLOR_SPACE = "both"      # 显示哪些读数："hsv" / "lab" / "both"
ROI_SIZE = 20             # 中心采样框边长(像素，全分辨率)
W, H, FPS = 320, 240, 30  # MIPI 采集分辨率（主项目同款）
# =============================================================================

COLOR_NAMES = {1: "RED", 2: "YELLOW", 3: "BLUE",
               4: "GREEN", 5: "BLACK", 6: "LIGHT_BLUE"}


def main():
    cam = camera.Camera(W, H, maix_image.Format.FMT_BGR888,
                        fps=FPS, buff_num=1)
    cam.skip_frames(15)
    disp = display.Display()
    name = COLOR_NAMES.get(COLOR_ID, "?")
    print("HSV 取值: %s，把物料对准中心框，Ctrl+C 退出" % name)

    half = ROI_SIZE // 2
    cx, cy = W // 2, H // 2
    x1, y1 = cx - half, cy - half
    x2, y2 = cx + half, cy + half

    try:
        while True:
            frame = maix_image.image2cv(cam.read(), ensure_bgr=False, copy=False)
            roi = frame[y1:y2, x1:x2]

            # BGR→HSV / BGR→LAB，统计采样框内的中值与 5%~95% 分位
            def stat(channel_img, axis_i):
                d = channel_img[:, :, axis_i].astype(np.int16)
                return (int(np.median(d)), int(np.percentile(d, 5)),
                        int(np.percentile(d, 95)))

            hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
            lab = cv2.cvtColor(roi, cv2.COLOR_BGR2LAB)

            h_med, h_lo, h_hi = stat(hsv, 0)
            s_med, s_lo, s_hi = stat(hsv, 1)
            v_med, v_lo, v_hi = stat(hsv, 2)
            l_med, l_lo, l_hi = stat(lab, 0)
            a_med, a_lo, a_hi = stat(lab, 1)
            b_med, b_lo, b_hi = stat(lab, 2)

            # 画采样框 + 十字
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 1)
            cv2.drawMarker(frame, (cx, cy), (0, 255, 0),
                           cv2.MARKER_CROSS, 10, 1)

            # 屏幕显示：中值 + 5%~95% 范围（写阈值的参考），按 COLOR_SPACE 过滤
            line_y = 18
            if COLOR_SPACE in ("hsv", "both"):
                cv2.putText(frame, "%s HSV MED %d %d %d"
                            % (name, h_med, s_med, v_med),
                            (4, line_y), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                            (0, 255, 255), 1)
                line_y += 20
                cv2.putText(frame, "HSV LO %d %d %d  HI %d %d %d"
                            % (h_lo, s_lo, v_lo, h_hi, s_hi, v_hi),
                            (4, line_y), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                            (255, 255, 255), 1)
                line_y += 20
            if COLOR_SPACE in ("lab", "both"):
                # LAB（OpenCV 偏移坐标：L 0~255，a/b 0~255 = 理论值+128）
                cv2.putText(frame, "LAB MED %d %d %d" % (l_med, a_med, b_med),
                            (4, line_y), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                            (0, 255, 0), 1)
                line_y += 20
                cv2.putText(frame, "LAB LO %d %d %d  HI %d %d %d"
                            % (l_lo, a_lo, b_lo, l_hi, a_hi, b_hi),
                            (4, line_y), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                            (255, 255, 255), 1)
                line_y += 20
            cv2.putText(frame, "BGR MED %d %d %d"
                        % tuple(int(v) for v in np.median(roi.reshape(-1, 3), axis=0)),
                        (4, line_y), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                        (200, 200, 200), 1)

            disp.show(maix_image.cv2image(frame, bgr=True, copy=False))
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，停止")
    finally:
        del cam
        del disp


if __name__ == "__main__":
    main()
