#!/usr/bin/env python3
"""键盘三模式视觉入口：1 Generic 扫码，2 HJ 物料，3 HJ 编号靶。"""

import argparse
import json
import os
from pathlib import Path
import time

import cv2
import numpy as np

from Vison.vision.camera import CameraStream
from Vison.vision.image_correction import ImageCorrection
from Vison.vision.material_hsv import (
    DEFAULT_PROFILE, HsvMaterialDetector, HsvProfile, MaterialConfirmation, best_material_candidate,
    draw_material_shape,
)
from Vison.vision.recognition import QrDetector, YoloDetector
from Vison.vision.serial_link import SerialLink, VisionSession
from Vison.vision.serial_debug import HexTrace
from Vison.vision.uart_protocol import choose_track_target


MODES = {"1": "qr", "2": "material", "3": "ring"}
MODE_LABELS = {None: "WAITING", "qr": "1 QR / Generic", "material": "2 MATERIAL / HJ",
               "ring": "3 RING / HJ", "track": "XY TRACK / HJ"}
MODE_NAMES = {None: "待机", "qr": "二维码识别（Generic）", "material": "原料区物料识别（HJ）",
              "ring": "空靶定位（HJ）", "track": "红色物料 XY 跟随（HJ）"}
WINDOW = "Vision - 1 QR | 2 Material | 3 Ring | Esc Exit"


def load_config(path, *, material_hsv=False):
    """读取并校验统一配置；权重路径相对于配置文件，而非终端工作目录。"""
    path = Path(path).resolve()
    config = json.loads(path.read_text(encoding="utf-8"))
    capture = config["capture"]
    for name in ("width", "height", "fps"):
        if type(capture[name]) is not int or capture[name] <= 0:
            raise ValueError(f"capture.{name} 必须为正整数")
    exposure = capture.get("work_exposure_ms")
    if exposure is not None and (type(exposure) not in (int, float) or not 0.1 <= exposure < float("inf")):
        raise ValueError("capture.work_exposure_ms 必须为至少 0.1 的有限数值，或 null")
    if not 0 < capture["max_frame_age_s"] < float("inf"):
        raise ValueError("max_frame_age_s 必须为有限正数")
    for name in ("work", "qr"):
        if not isinstance(config["cameras"][name], str) or not config["cameras"][name]:
            raise ValueError("相机必须指定设备路径")
    if config["cameras"]["work"] == config["cameras"]["qr"]:
        raise ValueError("作业和扫码相机不能使用同一路径")
    for mode, model in config["models"].items():
        if material_hsv and mode == "material":
            continue
        model["weights"] = (path.parent / model["weights"]).resolve()
        if not model["weights"].is_file():
            raise ValueError(f"权重不存在: {model['weights']}")
        if not 0 < model["confidence"] <= 1:
            raise ValueError("模型 confidence 应在 (0,1] 内")
    config["correction"] = {
        name: (path.parent / value).resolve()
        for name, value in config.get("correction", {}).items()
    }
    inference = config["inference"]
    if type(inference["image_size"]) is not int or inference["image_size"] <= 0:
        raise ValueError("image_size 必须为正整数")
    if not 0 < inference["iou"] <= 1:
        raise ValueError("iou 应在 (0,1] 内")
    qr = config["qr"]
    if type(qr["confirmation_frames"]) is not int or qr["confirmation_frames"] < 1:
        raise ValueError("confirmation_frames 必须为正整数")
    if not 0 < qr["max_gap_s"] < float("inf"):
        raise ValueError("max_gap_s 必须为有限正数")
    return config


def add_material_options(parser):
    options = parser.add_mutually_exclusive_group()
    options.add_argument("--material-hsv", type=Path, help="指定物料和红块跟随使用的 HSV 阈值 JSON")
    options.add_argument("--yolo-material", action="store_true", help="切回 YOLO 物料识别")


def material_profile_path(args):
    if getattr(args, "yolo_material", False):
        return None
    supplied = getattr(args, "material_hsv", None)
    if supplied is not None:
        return supplied.resolve()
    return DEFAULT_PROFILE if DEFAULT_PROFILE.exists() else Path(__file__).with_name("material_hsv_default.json")


def load_hsv_detector(path, capture, coordinate_space):
    profile = HsvProfile.load(path)
    if not profile.colors:
        raise ValueError("HSV 阈值配置没有已标定颜色")
    if (profile.width, profile.height, profile.coordinate_space) != (
        capture["width"], capture["height"], coordinate_space,
    ):
        raise ValueError(f"HSV 阈值配置 {path} 的分辨率或原图／矫正图类型不匹配，请用 --material-hsv 指定对应配置")
    return HsvMaterialDetector(profile)


def empty_result(mode, status, detail="", coordinate_space="raw_image_px"):
    """构造不携带旧位置/任务的无效结果；每次错误或模式切换重新构造。"""
    return {
        "mode": mode, "status": status, "valid": False,
        "coordinate_space": coordinate_space, "detections": [],
        "frame_id": None, "read_time_monotonic_s": None,
        "data_age_ms": None, "processing_ms": None, "detail": detail,
    }


def expire_result(result, now, max_age_s):
    """在推理后和每次显示前检查年龄，旧画面不继续作为有效位置/扫码结果。"""
    timestamp = result.get("read_time_monotonic_s")
    if timestamp is None:
        return result
    age = now - timestamp
    if age > max_age_s:
        expired = empty_result(result["mode"], "stale", "画面或推理结果已过期",
                               result["coordinate_space"])
        expired.update(frame_id=result["frame_id"], read_time_monotonic_s=timestamp,
                       data_age_ms=round(age * 1000, 1),
                       processing_ms=result.get("processing_ms"))
        return expired
    result["data_age_ms"] = round(age * 1000, 1)
    return result


def process_frame(packet, mode, yolo, qr, hsv=None, material_confirmation=None, *,
                  target_color=None, selected_colors=None, one_per_color=False):
    """根据模式处理一帧，输出 JSON 兼容结果；此函数没有通信或动作副作用。"""
    started = time.monotonic()
    result = empty_result(mode, "not_found", coordinate_space=packet.coordinate_space)
    result.update(frame_id=packet.sequence, read_time_monotonic_s=packet.timestamp)
    if mode == "qr":
        qr_result = qr.detect(packet.image, packet.timestamp)
        result.update(qr_result)
        # 格式合法但未达到多帧确认，也不能当作已确认任务使用。
        result["valid"] = qr_result["confirmed"]
    elif hsv is not None and mode in ("material", "track"):
        detections, _, conflicts = hsv.detect(packet.image, packet.coordinate_space, packet.valid_mask,
                                              target_color=target_color, selected_colors=selected_colors)
        ambiguous = bool(conflicts)
        if selected_colors is not None or one_per_color:
            by_color = {}
            for item in detections:
                by_color.setdefault(item.competition_id, []).append(item)
            detections = []
            for candidates in by_color.values():
                target = (best_material_candidate(candidates) if one_per_color else
                          choose_track_target(candidates, lambda item: item.shape_score))
                if target is None:
                    ambiguous = True
                else:
                    detections.append(target)
        elif target_color is not None:
            target = choose_track_target(detections, lambda item: item.shape_score)
            ambiguous |= target is None and bool(detections)
            detections = [] if target is None else [target]
        if material_confirmation is not None:
            detections = material_confirmation.update(detections, packet.sequence, packet.timestamp)
        result.update(
            detections=[item.to_dict() for item in detections],
            status="detected_coarse" if detections else "ambiguous" if ambiguous else "not_found",
            valid=bool(detections), point_method="hsv_ellipse_center",
            detail=f"排除 {conflicts} 个颜色冲突候选" if conflicts else "",
        )
    else:
        detections = yolo.detect(packet.image, "material" if mode == "track" else mode)
        if target_color is not None and mode in ("material", "track"):
            detections = [item for item in detections if item.competition_id == target_color]
        if packet.valid_mask is not None:
            # 保守丢弃触及重映射无效边缘的框，不把黑边作为物料/靶定位。
            detections = [item for item in detections if valid_detection(item, packet.valid_mask)]
        ambiguous = False
        if target_color is not None and mode in ("material", "track"):
            target = choose_track_target(detections, lambda item: item.confidence)
            ambiguous = target is None and bool(detections)
            detections = [] if target is None else [target]
            if material_confirmation is not None:
                detections = material_confirmation.update(detections, packet.sequence, packet.timestamp)
        result.update(
            detections=[item.to_dict() for item in detections],
            status="detected_coarse" if detections else "ambiguous" if ambiguous else "not_found",
            valid=bool(detections), point_method="bbox_center_coarse",
        )
    result["processing_ms"] = round((time.monotonic() - started) * 1000, 1)
    return result


def valid_detection(item, mask):
    """检测框覆盖区域必须完整来自原图有效采样，含框边界像素。"""
    x1, y1, x2, y2 = item.bbox
    left, top = max(0, int(np.floor(x1))), max(0, int(np.floor(y1)))
    right = min(mask.shape[1], int(np.ceil(x2)) + 1)
    bottom = min(mask.shape[0], int(np.ceil(y2)) + 1)
    return right > left and bottom > top and bool(mask[top:bottom, left:right].all())


def report_camera_problem(result, previous_problem):
    """终端仅提示实际相机故障，同一故障不重复刷屏；识别结果只在窗口显示。"""
    problem = None
    if result["status"] == "camera_error" and result["detail"] != "等待相机":
        problem = result["detail"]
    if problem and problem != previous_problem:
        print(f"相机异常：{problem}；正在重试连接。", flush=True)
    return problem


def annotate_frame(image, result, *, show_contour=True):
    """在识别图的像素坐标上标出二维码与检测结果，保留原帧。"""
    frame = image.copy()
    for item in result.get("detections", []):
        x1, y1, x2, y2 = (int(round(value)) for value in item["bbox"])
        u, v = (int(round(value)) for value in item["center"])
        color = (0, 220, 255) if item["competition_id"] is None else (80, 240, 80)
        if "ellipse" in item:
            draw_material_shape(frame, item["contour"], item["ellipse"], color, show_contour=show_contour)
        else:
            cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
        cv2.drawMarker(frame, (u, v), color, cv2.MARKER_CROSS, 14, 2)
        score = f" {item['confidence']:.2f}" if "confidence" in item else ""
        label = f"{item['name']}{score} ({u},{v})"
        cv2.putText(frame, label, (x1, max(17, y1 - 7)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, color, 1, cv2.LINE_AA)
    for polygon in result.get("polygons", []):
        cv2.polylines(frame, [np.asarray(polygon, dtype=np.int32)], True, (0, 220, 255), 2)
    return frame


def draw_view(image, result, fps, size):
    """识别使用的图像等尺寸显示，右侧单独显示状态。"""
    width, height = size
    if image is None:
        image = np.zeros((height, width, 3), dtype=np.uint8)
    frame = annotate_frame(image, result)
    panel = np.zeros((height, 460, 3), dtype=np.uint8)
    lines = [
        MODE_LABELS[result["mode"]],
        "1 QR | 2 Material | 3 Ring | Esc Exit",
        f"Status: {result['status']}  Valid: {result['valid']}",
        f"Processing FPS: {fps:.1f}",
        f"Age: {result.get('data_age_ms')} ms  Infer: {result.get('processing_ms')} ms",
        f"{'UNDISTORTED' if result['coordinate_space'] == 'undistorted_image_px' else 'RAW'} pixels: u right, v down",
        "HSV ELLIPSE CENTER" if result.get("point_method") == "hsv_ellipse_center"
        else "BBOX CENTER = COARSE, NOT calibrated grasp",
        "Coarse pixels only / No motion control",
    ]
    if result["mode"] == "qr":
        lines.extend([
            f"Task: {str(result.get('text') or '-')[:40]}",
            f"Confirmation frames: {result.get('confirmation_count', 0)}",
        ])
        for name, values in (result.get("task") or {}).items():
            lines.append(f"{name}: {values}")
    else:
        lines.append(f"Objects: {len(result['detections'])}")
        for item in result["detections"]:
            identity = "TEST/UNKNOWN" if item["competition_id"] is None else f"ID={item['competition_id']}"
            u, v = item["center"]
            lines.append(f"{item['name']} {identity} ({u:.1f},{v:.1f})")
    max_lines = (height - 15) // 24
    if len(lines) > max_lines:
        lines = lines[:max_lines - 1] + ["... more objects marked in image"]
    for index, line in enumerate(lines):
        cv2.putText(panel, line, (10, 22 + index * 24), cv2.FONT_HERSHEY_SIMPLEX,
                    0.48, (220, 220, 220), 1, cv2.LINE_AA)
    return np.hstack((frame, panel))


def parse_args():
    """命令行只提供调参和有界诊断；默认进入等待按键界面。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).with_name("config.json"))
    parser.add_argument("--ring-weights", type=Path, help="覆盖编号靶模型，例如 Jetson 本机导出的 .engine")
    parser.add_argument("--mode", choices=("qr", "material", "ring"), help="启动时直接进入指定模式")
    parser.add_argument("--device", help="覆盖推理设备，如 cpu 或 0；默认自动选择")
    add_material_options(parser)
    parser.add_argument("--serial-port", help="启用115200串口，例如 /dev/serial/by-id/...；不指定则不开串口")
    parser.add_argument("--serial-debug", action="store_true", help="手动开启串口HEX抓包；默认不输出收发数据")
    parser.add_argument("--arm-link", action="store_true", help="主动向机械臂 STM32 查询状态，启用整车视觉链路")
    parser.add_argument("--course", action="store_true", help="等串口屏启动正式六站作业")
    parser.add_argument("--work-config-dir", type=Path, default=DEFAULT_PROFILE.parent,
                        help="已保存的原料、编号靶和 BUF2 参数目录")
    parser.add_argument("--raw", action="store_true", help="显式关闭两台相机畸变矫正，仅用于原图对照/旧协议")
    parser.add_argument("--serial-coordinate-space", choices=("raw_image_px", "undistorted_image_px"),
                        help="启用串口时确认接收端坐标约定；矫正图必须显式选择undistorted_image_px")
    parser.add_argument("--headless", action="store_true", help="不显示窗口；配合 --arm-link 可持续运行")
    parser.add_argument("--max-frames", type=int, default=0, help="处理指定帧数后退出，0 为不限")
    parser.add_argument("--duration", type=float, default=0, help="运行指定秒数后退出，0 为不限")
    args = parser.parse_args()
    if args.serial_debug and not args.serial_port:
        parser.error("--serial-debug 需要同时指定 --serial-port")
    if args.arm_link and (not args.serial_port or args.raw):
        parser.error("--arm-link 需要 --serial-port 并使用畸变矫正坐标")
    if args.course and (not args.arm_link or args.mode is not None):
        parser.error("--course 需要 --arm-link，由串口屏启动和切换作业")
    space = "raw_image_px" if args.raw else "undistorted_image_px"
    if args.serial_coordinate_space and args.serial_coordinate_space != space:
        parser.error("串口坐标约定与 --raw/畸变矫正状态不一致")
    if args.serial_port and not args.raw and args.serial_coordinate_space != space:
        parser.error("矫正图串口请显式指定 --serial-coordinate-space undistorted_image_px（v0.3坐标约定）")
    if args.headless and ((args.mode is None and not args.serial_port)
                          or (not args.arm_link and args.max_frames <= 0 and args.duration <= 0)):
        parser.error("headless 诊断须指定 --mode 或 --serial-port，并设置时长或帧数；--arm-link 可持续运行")
    if args.max_frames < 0 or args.duration < 0 or not np.isfinite(args.duration):
        parser.error("诊断帧数/时长不能为负数，时长须为有限数")
    return args


def run(args):
    """当前模式独占采集和识别；模式切换清历史。"""
    hsv_path = material_profile_path(args)
    config = load_config(args.config, material_hsv=hsv_path is not None)
    if args.ring_weights is not None:
        weights = args.ring_weights.resolve()
        if not weights.is_file():
            raise ValueError(f"编号靶模型不存在: {weights}")
        config["models"]["ring"]["weights"] = weights
    if args.device is not None:
        config["inference"]["device"] = args.device
    capture = config["capture"]
    coordinate_space = "raw_image_px" if args.raw else "undistorted_image_px"
    hsv = load_hsv_detector(hsv_path, capture, coordinate_space) if hsv_path is not None else None
    material_confirmation = MaterialConfirmation(capture["max_frame_age_s"])
    yolo = YoloDetector(config["models"], config["inference"])
    qr = QrDetector(config["qr"])
    arm_link = getattr(args, "arm_link", False)
    session = VisionSession(send_hz=10, max_age_s=capture["max_frame_age_s"],
                            poll_arm=arm_link, formal=arm_link, course=args.course,
                            track_send_hz=60 if args.course else 30)
    course = None
    if args.course:
        from Vison.vision.course_run import CourseRun

        course = CourseRun(session, config, load_hsv_detector, args.work_config_dir)
    trace = HexTrace() if args.serial_debug else None
    link = SerialLink(args.serial_port, session, trace=trace) if args.serial_port else None
    generation = session.keyboard_mode(args.mode).generation if args.mode is not None else 0
    mode = args.mode
    result = empty_result(mode, "waiting")
    view_image = None
    last_sequence = None
    last_problem, last_processed = None, None
    arm_online = False
    work_online = False
    fps, processed = 0.0, 0
    camera = correction = None
    started = time.monotonic()
    mode_started = started
    view_key = None
    active_view = None
    if not args.headless:
        print("按图像窗口中的 1 扫码 / 2 物料 / 3 空靶 / Esc 退出。", flush=True)
    if course is not None:
        print("正式点位和阈值已载入，等待串口屏发车。", flush=True)
    else:
        print("图像：原图对照，未去畸变。" if args.raw else "图像：两台相机独立畸变矫正，坐标为矫正图像素。", flush=True)
    if mode is not None:
        print(f"当前模式：{MODE_NAMES[mode]}。", flush=True)
    try:
        if not args.headless:
            # pip OpenCV 导入时会覆盖 QT_QPA_FONTDIR，需在导入后修正缺失目录。
            font_dir = os.environ.get("QT_QPA_FONTDIR")
            system_fonts = Path("/usr/share/fonts/truetype/dejavu")
            if font_dir and not Path(font_dir).is_dir() and system_fonts.is_dir():
                os.environ["QT_QPA_FONTDIR"] = str(system_fonts)
            cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
        if link is not None:
            link.start()
        while True:
            now = time.monotonic()
            if arm_link:
                snapshot, _ = session.status_snapshot()
                online = snapshot is not None and now - snapshot[0] < 0.8
                if online != arm_online:
                    print("机械臂 STM32 已应答。" if online else "机械臂 STM32 状态超时。", flush=True)
                    arm_online = online
                if course is not None:
                    report = session.work_snapshot()
                    ready = report is not None and now - report[0] < .8
                    if ready != work_online:
                        print("正式工位握手已应答。" if ready else "正式工位状态超时。", flush=True)
                        work_online = ready
            if args.duration and now - started >= args.duration:
                break
            request = session.take_request()
            if course is not None:
                course.tick(now)
            if request is not None:
                generation = request.generation
            serial_mode = session.status_snapshot()[1].mode
            course_view = bool(course and course.owns_camera())
            selected_mode = course.mode if course_view else serial_mode
            if course_view and selected_mode == "track" and serial_mode != "track":
                selected_mode = "material"
            raw = course.raw if course_view else args.raw
            selected_hsv = course.hsv if course_view else hsv
            coordinate_space = "raw_image_px" if raw else "undistorted_image_px"
            view = ("qr" if selected_mode == "qr" else "work", raw) if selected_mode else None
            next_view_key = (generation, course.scene if course_view else -1, selected_mode, raw)
            if next_view_key != view_key:
                material_confirmation.reset()
                mode = selected_mode
                view_key = next_view_key
                if camera is not None and view != active_view:
                    if not camera.close():
                        raise RuntimeError(f"等待相机释放超时：{camera.device}")
                    camera = None
                    correction = None
                active_view = view
                qr.reset()
                result = empty_result(mode, "waiting")
                view_image, last_sequence, last_processed = None, None, None
                mode_started = time.monotonic()
                fps = 0.0
                if request is not None and request.source != "keyboard":
                    source = "串口断开" if request.source == "disconnect" else "主控指令"
                    print(f"{source}：{MODE_NAMES[mode]}。", flush=True)
            if mode is not None:
                camera_name = "qr" if mode == "qr" else "work"
                if camera is None:
                    camera = CameraStream(
                        config["cameras"][camera_name], capture["width"], capture["height"], capture["fps"],
                        exposure_ms=capture.get("work_exposure_ms") if camera_name == "work" else None,
                    )
                    camera.start()
                packet, error = camera.snapshot()
                if packet is None:
                    result = empty_result(mode, "camera_error", error)
                    view_image = None
                    qr.reset()
                elif now - packet.timestamp > capture["max_frame_age_s"]:
                    result = empty_result(mode, "stale", "采集帧过期")
                    view_image = None
                    qr.reset()
                elif packet.sequence != last_sequence and packet.timestamp >= mode_started:
                    last_sequence = packet.sequence
                    preparation_started = time.monotonic()
                    if not raw:
                        if correction is None:
                            correction = ImageCorrection(config["correction"][camera_name],
                                                         capture["width"], capture["height"],
                                                         camera.device)
                        packet = correction.apply(packet)
                    result = process_frame(
                        packet, mode, yolo, qr, selected_hsv,
                        course.bottom_confirmation if course_view and course.station == 6 else
                        None if course_view else material_confirmation,
                        selected_colors=course.colors if course_view else None,
                        one_per_color=course_view and course.station == 6,
                    )
                    result["processing_ms"] = round((time.monotonic() - preparation_started) * 1000, 1)
                    view_image = packet.image
                    processed += 1
                    finished = time.monotonic()
                    if last_processed is not None:
                        fps = 1.0 / max(finished - last_processed, 1e-6)
                    last_processed = finished
                    if course_view:
                        course.capture_result(result, packet)
                result["coordinate_space"] = coordinate_space
                result = expire_result(result, time.monotonic(), capture["max_frame_age_s"])
                # 推理过程中相机可能已经断开；本轮结果也应作废。
                _, current_error = camera.snapshot()
                if current_error:
                    result = empty_result(mode, "camera_error", current_error)
                    view_image = None
                if result["status"] in ("stale", "camera_error"):
                    qr.reset()
                    material_confirmation.reset()
                    if course_view:
                        course.result = None
                result["coordinate_space"] = coordinate_space
                last_problem = report_camera_problem(result, last_problem)
                if course is None or mode != "qr" or course.observe_qr(result):
                    session.publish(generation, result)
            if args.headless:
                time.sleep(0.005)
            else:
                result["coordinate_space"] = coordinate_space
                cv2.imshow(WINDOW, draw_view(
                    view_image, result, fps, (capture["width"], capture["height"]),
                ))
                key = cv2.waitKey(10) & 0xFF
                if key == 27 or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    break
                selected = MODES.get(chr(key))
                if selected is not None and not args.course:
                    session.keyboard_mode(selected)
                    print(f"已切换：{MODE_NAMES[selected]}。", flush=True)
            if args.max_frames and processed >= args.max_frames:
                break
    finally:
        if course is not None and course.routine is not None:
            course.fail("视觉程序退出")
        if link is not None:
            link.close()
        if camera is not None:
            camera.close()
        if not args.headless:
            cv2.destroyAllWindows()


def main():
    """集中报告依赖/配置/推理错误；不悄悄降级到其他相机或旧结果。"""
    try:
        run(parse_args())
    except KeyboardInterrupt:
        print("已停止。")
    except (OSError, ValueError, KeyError, RuntimeError, ImportError, cv2.error) as exc:
        print(f"视觉程序错误: {exc}", flush=True)
        raise SystemExit(1) from exc


if __name__ == "__main__":
    main()
