"""串口屏发车后的六站编排，沿用实际保存的台架参数。"""

from dataclasses import replace
from datetime import datetime
import json
from math import atan2, degrees, hypot, isfinite
from pathlib import Path

from Vison.vision.material_hsv import HsvMaterialDetector, MaterialConfirmation
from Vison.vision.material_colors import MATERIAL_COLORS
from Vison.vision.parking_control import ParkingPID
from Vison.vision.ring_alignment import RingConfirmation, station_angle
from Vison.vision.task_code import parse_task_code
from Vison.vision.turntable_plan import POINTS, TURNS_BETWEEN_PICKS, TurntablePlan
from Vison.vision.uart_protocol import (
    BENCH_CLAW_OPEN, BASE_DRIVE_MAX_AGE_S, SETUP_ARM_READY, SETUP_BASE_READY,
    SETUP_BUSY, SETUP_DONE, SETUP_FIXED_POINT, SETUP_FIXED_STORE, SETUP_STOP,
    SETUP_FIXED_TRACK_GRAB, SETUP_PARK_VIEW, SETUP_PICK, SETUP_PLACE,
    SETUP_TRAY_PICK, SETUP_TRAY_SELECT, SETUP_TRAY_STORE, WORK_ABORT,
    WORK_ACTIVE, WORK_BEGIN, WORK_FINISH, WORK_PARKED, WORK_RELEASED, WORK_STOPPED,
)


STATIONS = {1: "RAW1", 2: "PROC1", 3: "BUF1", 4: "RAW2", 5: "PROC2", 6: "BUF2"}


def color_name(color):
    return MATERIAL_COLORS[color][1]


class CourseRun:
    def __init__(self, session, config, load_detector, directory):
        self.session = session
        self.capture = config["capture"]
        self.max_age = min(self.capture["max_frame_age_s"], BASE_DRIVE_MAX_AGE_S)
        self.size = self.capture["width"], self.capture["height"]
        self.ring_confirmation = RingConfirmation(self.max_age)
        self.bottom_confirmation = MaterialConfirmation(self.max_age, frames=2)
        self.pid = ParkingPID()
        self.task = None
        self.qr_candidate = None
        self.job = 0
        self.station = 0
        self.failed = False
        self.routine = None
        self.wait = None
        self.result = None
        self.after = 0.
        self.sent = 0.
        self.retry_at = 0.
        self.claw_mismatch_since = None
        self.mode = None
        self.raw = False
        self.hsv = None
        self.colors = None
        self.scene = 0
        directory = Path(directory)
        self.raw_config = self.read(directory / "fixed_pick_debug.json")
        self.ring = self.read(directory / "ring_debug.json")
        self.stack = self.read(directory / "buf2_debug.json")
        self.detectors = {}
        for stage, options in (("observe", self.raw_config), ("wait", self.raw_config), ("buf2", self.stack)):
            path = directory / f"material_hsv_{stage}.json"
            profile = load_detector(path, self.capture, "raw_image_px").profile
            roi = options.get("observation_roi")
            self.detectors[stage] = HsvMaterialDetector(replace(profile, roi=tuple(roi) if roi else None))
        self.validate(config["cameras"]["work"])
        self.warehouses = {}
        self.bottoms = {}

    @staticmethod
    def read(path):
        return json.loads(path.read_text(encoding="utf-8"))

    @staticmethod
    def pose(value):
        if len(value) != 3 or not all(isfinite(item) for item in value):
            raise ValueError("点位需要三个有限数值")
        yaw, out, down = value
        if not (-180 <= yaw <= 180 and 0 <= out <= 200 and 0 <= down <= 171.87):
            raise ValueError(f"点位超出界面范围 {value}")
        return tuple(value)

    def validate(self, device):
        if tuple(self.raw_config["observation_size"]) != self.size:
            raise ValueError("原料区选区和标注点的分辨率需要与相机一致")
        if (self.ring["camera"], *self.ring["size"]) != (device, *self.size):
            raise ValueError("编号靶配置与实际 HJ 相机不一致")
        if tuple(self.stack["image"]) != (device, *self.size):
            raise ValueError("BUF2 配置与实际 HJ 相机不一致")
        if not TurntablePlan.valid_anchors(self.raw_config["observation_anchors"]):
            raise ValueError("原料区需要保存下、左、右标注点")
        raw = self.raw_config
        self.pose((-90, raw["view_out"], raw["view_z"]))
        self.pose(raw["store_point"])
        for name in POINTS:
            self.pose((*raw["points"][name], raw["wait_z"]))
            self.pose((*raw["points"][name], raw["grab_z"]))
        if not 0 <= max(raw["wait_z"], raw["lift_z"]) < raw["grab_z"]:
            raise ValueError("原料区等待 Z、抬升 Z 应小于抓取 Z")
        self.pose(self.ring["parking_pose"])
        self.pose(self.stack["view_pose"])
        for number in (1, 2, 3):
            self.placement(number, False)
            self.placement(number, False, pick=True)
            self.placement(number, True)
        self.pose(self.ring["tray_pose"][:3])
        self.pose((*self.ring["tray_pose"][:2], self.ring["tray_pose"][3]))
        if self.stack.get("tray") is not None:
            self.pose(self.stack["tray"])
        for percent in (raw["view_light"], raw["wait_light"], self.ring["view_light"], self.stack["light"]):
            if type(percent) is not int or not 0 <= percent <= 100:
                raise ValueError("补光亮度需要是 0 到 100 的整数")
        directions = self.ring["parking_directions"]
        if (len(directions) != 3 or set(directions[:2]).isdisjoint((1, 2)) or
                set(directions[:2]).isdisjoint((3, 4)) or directions[2] not in (5, 6)):
            raise ValueError("BUF1 对车方向设置不完整")

    def placement(self, number, stack, *, pick=False):
        if stack:
            pose = self.stack["points"][str(number)]
            if number == 2:
                pose = (*self.stack["view_pose"][:2], pose[2])
        else:
            yaw, out, down, pick_down = self.ring["points"][f"place{number}"]
            if number == 2:
                yaw, out = self.ring["parking_pose"][:2]
            pose = (yaw, out, (pick_down or down) if pick else down)
        if pose[2] <= 20:
            raise ValueError(f"{number} 号抓放 Z 应大于机械臂抬升位置 20 mm")
        return self.pose(pose)

    def select(self, mode, now, *, stage=None, colors=None):
        self.mode = mode
        self.raw = stage is not None
        self.hsv = self.detectors.get(stage)
        self.colors = None if colors is None else frozenset(colors)
        self.scene += 1
        self.after = now
        self.result = None
        self.ring_confirmation.reset()
        self.bottom_confirmation.reset()

    def owns_camera(self):
        return self.job != 0 and (self.station in STATIONS or self.failed)

    def capture_result(self, result, packet):
        if self.mode == "ring":
            self.ring_confirmation.update(packet, result["detections"])
            result = dict(result, fitted=self.ring_confirmation.fitted_centers)
        self.result = result

    def log(self, message):
        station = STATIONS.get(self.station, "发车")
        print(f"{datetime.now():%H:%M:%S} [{station}] {message}", flush=True)

    def observe_qr(self, result):
        if not result.get("valid"):
            return True
        task = parse_task_code(result["text"])
        colors = set(task["first_colors"])
        missing = colors - set.intersection(*(set(detector.profile.colors) for detector in self.detectors.values()))
        if missing:
            if self.qr_candidate != result["text"]:
                self.log(f"任务码含未标定颜色 {sorted(missing)}，等待重新扫码。")
            self.qr_candidate = result["text"]
            return False
        if self.qr_candidate != result["text"]:
            first = " → ".join(map(color_name, task["first_colors"]))
            second = " → ".join(map(color_name, task["second_colors"]))
            self.log(f"任务码 {result['text']} 已确认。首批 {first}，第二批 {second}。")
        self.qr_candidate = result["text"]
        self.task = task
        return True

    def fail(self, detail):
        if self.failed:
            return
        self.log(f"整车作业已停：{detail}")
        self.failed = True
        self.routine = self.wait = None
        self.session.clear_base_drive()
        if self.job:
            self.session.setup_command(SETUP_STOP)
            self.session.work_command(self.job, 0, WORK_ABORT)
        self.select(None, 0.)

    def tick(self, now):
        self.now = now
        report = self.session.work_snapshot()
        if report is None or now - report[0] > .8:
            if self.routine is not None:
                self.fail("工位状态丢失")
            return
        _, (job, station, state) = report
        if not job and self.routine is not None:
            self.fail("机械臂任务状态已清除")
        if job != self.job:
            if self.job and not job and not self.failed:
                self.log("本轮路线已结束。")
            self.job, self.station = job, 0
            self.routine = self.wait = None
            self.failed = False
            self.task = self.qr_candidate = None
            self.warehouses.clear()
            self.bottoms.clear()
            self.select(None, now)
            if job:
                self.log(f"收到 STM32 发车状态，任务号 {job}。")
        if state == WORK_STOPPED:
            self.fail("32 已停止或报告工位故障")
        if not job or self.failed:
            return
        if self.routine is None and station in STATIONS and station != self.station and state == WORK_PARKED:
            self.station = station
            if self.task is None:
                self.fail("缺少本轮有效任务码")
                return
            self.log("底盘已停车，开始工位作业。")
            self.routine = self.run_station()
        if self.routine is None:
            return
        if station != self.station and not (
            self.wait == ("work", (WORK_FINISH, WORK_RELEASED)) and station == self.station + 1
        ):
            self.fail("工位号变化早于作业完成")
            return
        try:
            if self.wait is None:
                self.wait = next(self.routine)
                self.sent = now
            kind, expected = self.wait
            value = self.ready(kind, expected, WORK_RELEASED if station != self.station else state, now)
            if value is not None:
                self.wait = self.routine.send(value)
                self.sent = now
                self.claw_mismatch_since = None
        except StopIteration:
            self.log("作业完成，底盘放行。" if self.station < 6 else "码垛完成，底盘放行返程。")
            self.routine = self.wait = None
        except (ValueError, RuntimeError, KeyError) as exc:
            self.fail(str(exc))

    def ready(self, kind, expected, state, now):
        if kind == "work":
            operation, target = expected
            if state == target:
                return True
            if now - self.sent > 2.:
                raise RuntimeError("32 未确认工位交接")
            if now >= self.retry_at:
                self.session.work_command(self.job, self.station, operation)
                self.retry_at = now + .2
        elif kind == "action":
            number, action = expected
            snap = self.session.setup_snapshot()
            if snap and snap[0] >= self.sent and snap[1][0] == number:
                result = snap[1][1]
                if result == SETUP_DONE:
                    if action in (SETUP_TRAY_PICK, SETUP_PICK, SETUP_FIXED_TRACK_GRAB):
                        arm, _ = self.session.status_snapshot()
                        if arm is None or arm[0] < self.sent:
                            if now - self.sent > 45.:
                                raise RuntimeError("未收到夹爪状态")
                            return None
                        if arm[1].flags & BENCH_CLAW_OPEN:
                            if self.claw_mismatch_since is None:
                                self.claw_mismatch_since = now
                            elif now - self.claw_mismatch_since > .8:
                                raise RuntimeError("夹爪仍报告张开")
                            return None
                    return True
                if result != SETUP_BUSY:
                    raise RuntimeError(f"动作 {action} 未完成，32 状态 {result}，故障位 {snap[1][2] >> 4}")
            if now - self.sent > (2. if action is None else 45.):
                raise RuntimeError(f"动作 {action} 未收到完成回执")
        elif kind == "light":
            reply = self.session.light_snapshot()
            if reply and reply[0] == expected:
                if reply[2]:
                    raise RuntimeError("机械臂补光控制失败")
                self.after = now
                self.result = None
                return True
            if now - self.sent > 2.:
                raise RuntimeError("补光灯没有回执")
        else:
            result = self.result
            stamp = (result or {}).get("read_time_monotonic_s")
            if stamp is None or not 0 <= now - stamp <= self.max_age:
                return False
            if stamp <= self.after:
                return None
            self.after = stamp
            return result
        return None

    def action(self, action, pose=(0., 0., 0.), *, slot=None, lift=None, store=None):
        request = self.session.setup_command(
            action, *(round(value * 100) for value in pose), slot=slot,
            lift_height=None if lift is None else round(lift * 100),
            store_pose=None if store is None else tuple(round(value * 100) for value in store),
        )
        yield "action", (request, action)

    def light(self, percent):
        request = self.session.set_light(bool(percent), brightness=round(percent * 255 / 100) if percent else None)
        yield "light", request

    def run_station(self):
        yield "work", (WORK_BEGIN, WORK_ACTIVE)
        second = self.station >= 4
        colors = self.task["second_colors" if second else "first_colors"]
        targets = self.task["second_positions" if second else "first_positions"]
        if self.station in (1, 4):
            yield from self.raw_pick(colors)
        else:
            yield from self.transfer(colors, targets)
        self.select(None, self.after)
        arm, _ = self.session.status_snapshot()
        if arm is None or not arm[1].flags & BENCH_CLAW_OPEN:
            raise RuntimeError("离站前夹爪未确认张开")
        yield from self.action(SETUP_FIXED_POINT, (arm[1].yaw_cdeg / 100, 0, 0))
        yield "work", (WORK_FINISH, WORK_RELEASED)

    @staticmethod
    def centers(result):
        return {item["competition_id"]: item["center"] for item in result.get("detections", ())}

    def raw_pick(self, colors):
        raw = self.raw_config
        if self.warehouses:
            raise RuntimeError("进入原料区时车载仓记录非空")
        self.log("机械臂前往原料观察位。")
        yield from self.action(SETUP_TRAY_SELECT, slot=1)
        yield from self.action(SETUP_PARK_VIEW, (-90, raw["view_out"], raw["view_z"]))
        yield from self.light(raw["view_light"])
        self.select("material", self.after, stage="observe", colors=colors)
        plan = TurntablePlan(raw["observation_anchors"])
        self.log("等待转盘停在标注点，随后确认起转方向。")
        reported_slots = {}
        while not plan.direction:
            result = yield "frame", None
            if result:
                plan.observe(self.centers(result), colors, self.after)
                if plan.colors and plan.colors != reported_slots:
                    reported_slots = plan.colors.copy()
                    positions = "，".join(f"{point}={color_name(plan.colors[point])}" for point in POINTS)
                    self.log(f"三色已定位（{positions}），等待起转。")
        name = plan.next_point(colors[0])
        direction = "顺时针" if plan.direction > 0 else "逆时针"
        self.log(f"转盘{direction}，前往{name}位等待{color_name(colors[0])}料。")
        plan.advance()
        self.select(None, self.after)
        yield from self.action(SETUP_FIXED_POINT, (*raw["points"][name], raw["wait_z"]))
        for index, color in enumerate(colors, 1):
            yield from self.light(raw["wait_light"])
            self.select("material", self.after, stage="wait", colors=(color,))
            self.log(f"第 {index} 件在{name}位等待{color_name(color)}料进入画面。")
            while True:
                result = yield "frame", None
                if result and color in self.centers(result):
                    break
            self.session.set_reference(tuple(side // 2 for side in self.size),
                                       color_id=color, coordinate_space="raw_image_px")
            self.select("track", self.after, stage="wait", colors=(color,))
            self.log(f"已看到{color_name(color)}料，开始局部跟随和抓取。")
            yield from self.action(SETUP_FIXED_TRACK_GRAB, (*raw["points"][name], raw["grab_z"]), lift=raw["lift_z"])
            self.select(None, self.after)
            yield from self.light(0)
            if index < len(colors):
                name = plan.next_point(colors[index], TURNS_BETWEEN_PICKS)
                self.log(f"第 {index} 件抓取完成，开始入仓，随后前往{name}位。")
                yield from self.action(SETUP_FIXED_STORE, (*raw["points"][name], raw["wait_z"]), store=raw["store_point"])
                plan.advance(color, steps=TURNS_BETWEEN_PICKS)
            else:
                yield from self.action(SETUP_TRAY_STORE, raw["store_point"], slot=index)
            self.warehouses[index] = color
            self.log(f"第 {index} 件{color_name(color)}料已入 {index} 仓。")

    def transfer(self, colors, targets):
        stack = self.station == 6
        if [self.warehouses.get(slot) for slot in (1, 2, 3)] != colors:
            raise RuntimeError("车载仓颜色记录与当前批次不同")
        if stack:
            targets = [self.bottoms[color] for color in colors]
        view = self.stack["view_pose"] if stack else self.ring["parking_pose"]
        self.log("机械臂前往码垛观察位。" if stack else "机械臂前往编号靶观察位。")
        yield from self.action(SETUP_PARK_VIEW, view)
        yield from self.light(self.stack["light"] if stack else self.ring["view_light"])
        self.select("material" if stack else "ring", self.after,
                    stage="buf2" if stack else None, colors=self.bottoms if stack else None)
        yield from self.align(stack, heading=False)
        yield from self.align(stack, heading=True)
        self.select(None, self.after)
        yield from self.light(0)
        self.log("对齐完成，补光已关闭，开始连续取仓放置。")
        tray = self.ring["tray_pose"]
        out_pose = (self.stack.get("tray") or tray[:3]) if stack else tray[:3]
        for slot, (color, target) in enumerate(zip(colors, targets), 1):
            yield from self.action(SETUP_TRAY_PICK, out_pose, slot=slot)
            yield from self.action(SETUP_PLACE, self.placement(target, stack))
            del self.warehouses[slot]
            if self.station == 3:
                self.bottoms[color] = target
            self.log(f"第 {slot} 件{color_name(color)}料已放到 {target} 号位。")
        if self.station in (2, 5):
            for slot, (color, target) in enumerate(zip(colors, targets), 1):
                yield from self.action(SETUP_PICK, self.placement(target, False, pick=True))
                yield from self.action(SETUP_TRAY_STORE, (*tray[:2], tray[3]), slot=slot)
                self.warehouses[slot] = color
                self.log(f"第 {slot} 件{color_name(color)}料已抓回 {slot} 仓。")

    def align(self, stack, *, heading):
        self.log("开始修正车身角度并保持 2 号位置。" if heading else "开始定位 2 号。")
        self.pid.reset()
        request = None
        count = 0
        target_u, target_v = self.stack["target_uv"] if stack else self.ring["parking_uv"]
        tolerance, yaw_tol = (self.stack["tolerance"], self.stack["yaw_tolerance"]) if stack else self.ring["parking_tolerance"]
        needed = self.stack.get("frames", 3) if stack else 3
        gains = self.ring["parking_gains"]
        wait_at = self.now
        report_at = wait_at + 3.
        while True:
            result = yield "frame", None
            if not result:
                if self.now >= report_at:
                    self.log("对车等待相机新画面。")
                    report_at = self.now + 3.
                count = 0
                self.pid.discard_measurement()
                if request is not None:
                    self.session.drive_base(request, self.now, (0, 0, 0))
                continue
            stamp = self.after
            snapshot = self.session.setup_snapshot()
            if request is not None and snapshot and snapshot[1][0] == request:
                if snapshot[1][1] not in (SETUP_BUSY, SETUP_DONE):
                    raise RuntimeError(f"底盘对车未完成，32 状态 {snapshot[1][1]}")
            centers = self.centers(result)
            if stack:
                centers = {self.bottoms[color]: center for color, center in centers.items() if color in self.bottoms}
                angle = None
                if 1 in centers and 3 in centers:
                    u, v = (b-a for a, b in zip(centers[1], centers[3]))
                    if hypot(u, v) >= 20:
                        angle = degrees(atan2(v, u))
            else:
                fitted = result.get("fitted", {})
                angle = station_angle(fitted)
                candidates = [item["center"] for item in result["detections"] if item["competition_id"] == 2]
                centers = {2: candidates[0]} if len(candidates) == 1 else {}
                centers.update(fitted)
            if 2 not in centers or (heading and angle is None):
                if self.now >= report_at:
                    self.log("对车等待 2 号目标。" if 2 not in centers else "对车等待两侧目标连线。")
                    report_at = self.now + 3.
                count = 0
                self.pid.discard_measurement()
                if request is not None:
                    self.session.drive_base(request, stamp, (0, 0, 0))
                continue
            if not self.session.supports_base_drive(self.now, combined=True):
                if self.now - wait_at > 3.:
                    raise RuntimeError("两块 32 未报告正式工位对车能力")
                continue
            u, v = centers[2]
            angle = None if angle is None else (angle + 90) % 180 - 90
            error = (u - target_u, v - target_v, angle)
            if self.now >= report_at:
                yaw = f"，角度 {angle:+.1f}°" if heading else ""
                self.log(f"对车偏差 U {error[0]:+.1f} px，V {error[1]:+.1f} px{yaw}。")
                report_at = self.now + 3.
            velocity = self.pid.velocity(error, stamp, (gains[:3], gains[3:6], gains[6:]),
                                         self.ring["parking_directions"], align_heading=heading,
                                         position_tolerance=tolerance, yaw_tolerance=yaw_tol, combined=heading)
            at_target = hypot(*error[:2]) <= tolerance and (not heading or abs(angle) <= yaw_tol)
            count = count + 1 if at_target else 0
            if count >= needed:
                if request is not None and self.session.finish_base_drive(request, stamp):
                    yield "action", (request, None)
                self.session.clear_base_drive()
                self.log("车身角度对齐完成。" if heading else "2 号位置已对齐。")
                return
            if not at_target and not any(velocity):
                raise RuntimeError("对车 PID 输出为零")
            if request is None and any(velocity):
                ready_flags = SETUP_ARM_READY | SETUP_BASE_READY
                if not snapshot or snapshot[1][2] & ready_flags != ready_flags:
                    if self.now - wait_at > 3.:
                        raise RuntimeError("工位已识别，底盘未确认可视觉对车")
                    continue
                request = self.session.begin_base_drive()
            if request is not None:
                self.session.drive_base(request, stamp, velocity)
