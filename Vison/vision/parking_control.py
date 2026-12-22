"""按停轮后的画面计算底盘对齐短步。"""

import math
import numpy as np

from Vison.vision.uart_protocol import BASE_DRIVE_SCALE


class ParkingPID:
    """用停轮后的像素误差和拟合角计算下一次短步。输出单位为 40 ms 的 tick。"""

    def __init__(self):
        self.polarity = [0, 0, 0]
        self.swap_translation_axes = False
        self.reset()

    def set_verified_directions(self, verified):
        self.polarity = [int(value) for value in verified]
        self.swap_translation_axes = False
        self.reset()

    def reset(self):
        self.previous = None
        self.last_move = None
        self.integral = [0.0, 0.0, 0.0]
        self.probed_axes = set()
        self.direction_corrected = False

    def effective_directions(self, directions):
        if self.swap_translation_axes:
            directions = (directions[1], directions[0], directions[2])
        return tuple(((direction - 1) ^ 1) + 1 if polarity < 0 else direction
                     for direction, polarity in zip(directions, self.polarity))

    def next_move(self, error, stamp, gains, directions, *, align_heading,
                  position_tolerance, yaw_tolerance, translation_axis=None):
        self.direction_corrected = False
        corrected_axis = None
        if self.last_move is not None:
            moved_axis, signed_ticks, before = self.last_move
            self.last_move = None
            after = error[moved_axis]
            if after is not None:
                change = after - before[moved_axis]
                if moved_axis < 2 and not any(self.polarity[:2]):
                    other_axis = 1 - moved_axis
                    other_change = error[other_axis] - before[other_axis]
                    if abs(other_change) >= max(1.5, 2 * abs(change)):
                        # 相机转过约 90° 时，信号可能主要出现在另一条图像轴。
                        self.swap_translation_axes = not self.swap_translation_axes
                        self.probed_axes.difference_update((0, 1))
                        self.integral[:2] = (0.0, 0.0)
                        self.previous = None
                        self.direction_corrected = True
                        moved_axis, change = other_axis, other_change
                if moved_axis == 2:
                    change = (change + 90) % 180 - 90
                # 正向修正应让该轴的带符号误差减小。跨过目标也用带符号变化判方向。
                threshold = 0.2 if moved_axis == 2 else 1.0
                if abs(change) >= threshold and not self.polarity[moved_axis]:
                    polarity = -1 if change * signed_ticks > 0 else 1
                    if polarity != (self.polarity[moved_axis] or 1):
                        corrected_axis = moved_axis
                        self.integral[moved_axis] = 0.0
                        self.direction_corrected = True
                    self.polarity[moved_axis] = polarity

        u, v, angle = error
        distance = math.hypot(u, v) if translation_axis is None else abs(error[translation_axis])
        position_aligned = distance <= position_tolerance
        if not position_aligned:
            axis = translation_axis if translation_axis is not None else int(abs(v) > abs(u))
        elif align_heading and angle is None:
            return "angle", 0
        elif align_heading and abs(angle) > yaw_tolerance:
            axis = 2
        else:
            return None, 0

        value = error[axis]
        kp, ki, kd = gains[axis]
        limit = 8  # 两板现有短步协议的最大 tick
        integral = self.integral[axis]
        derivative = 0.0
        if self.previous is not None and axis != corrected_axis:
            old_error, old_stamp = self.previous
            dt = stamp - old_stamp
            if dt > 0 and old_error[axis] is not None:
                old_value = old_error[axis]
                difference = value - old_value
                if axis == 2:
                    difference = (difference + 90) % 180 - 90
                derivative = difference / dt
                if value * old_value <= 0:
                    integral = 0.0
                candidate = integral + value * dt
                if ki and abs(kp * value + ki * candidate + kd * derivative) <= limit:
                    integral = candidate
        self.integral[axis] = integral
        if position_aligned:
            self.integral[:2] = (0.0, 0.0)
        if angle is not None and abs(angle) <= yaw_tolerance:
            self.integral[2] = 0.0
        self.previous = error, stamp

        output = kp * value + ki * integral + kd * derivative
        if output == 0:
            raise ValueError("当前方向 PID 输出为 0，请检查参数")
        if not self.polarity[axis] and axis not in self.probed_axes:
            limit = 2  # 每轴首次用小短步确认实际画面方向。
            self.probed_axes.add(axis)
        ticks = max(1, min(limit, round(abs(output))))
        direction = self.effective_directions(directions)[axis]
        signed_ticks = ticks if output * (self.polarity[axis] or 1) > 0 else -ticks
        if output < 0:
            direction = ((direction - 1) ^ 1) + 1
        self.last_move = axis, signed_ticks, error
        return direction, ticks

    def discard_measurement(self):
        if self.last_move is not None:
            self.probed_axes.discard(self.last_move[0])
        self.last_move = self.previous = None
        self.integral[:] = (0.0, 0.0, 0.0)

    def velocity(self, error, stamp, gains, directions, *, align_heading,
                 position_tolerance, yaw_tolerance, translation_axis=None, combined=False):
        """每张新画面更新一次速度，输出百分比。"""
        u, v, angle = error
        distance = math.hypot(u, v)
        if translation_axis is not None:
            axes = (translation_axis,) if abs(error[translation_axis]) > position_tolerance else ()
        elif align_heading and angle is None:
            return None
        elif align_heading and abs(angle) > yaw_tolerance:
            axes = (0, 1, 2) if combined and distance > position_tolerance else (2,)
        else:
            axes = (0, 1) if distance > position_tolerance else ()
        output = [0, 0, 0]
        for axis in range(3):
            if axis not in axes:
                self.integral[axis] = 0.0
                continue
            value = error[axis]
            kp, ki, kd = gains[axis]
            derivative = 0.0
            if self.previous is not None:
                previous, previous_stamp = self.previous
                dt = stamp - previous_stamp
                if dt > 0 and previous[axis] is not None:
                    difference = value - previous[axis]
                    if axis == 2:
                        difference = (difference + 90) % 180 - 90
                    derivative = difference / dt
                    if value * previous[axis] <= 0:
                        self.integral[axis] = 0.0
                    candidate = self.integral[axis] + value * dt
                    if ki and abs(kp * value + ki * candidate + kd * derivative) <= 8:
                        self.integral[axis] = candidate
            correction = kp * value + ki * self.integral[axis] + kd * derivative
            direction = directions[axis] - 1
            signed = correction if direction % 2 == 0 else -correction
            if signed != 0:
                # 速度百分比按整数传输，保留小偏差下的微调。
                percent = max(1, min(BASE_DRIVE_SCALE, round(abs(signed) * BASE_DRIVE_SCALE / 8)))
                output[direction // 2] = percent if signed > 0 else -percent
        self.previous = error, stamp
        return tuple(output)


class ParkingControl:
    """每次只返回一个点动。调用者在底盘停车并取得新帧后再调用。"""

    def __init__(self):
        self.translation = [None, None]
        self.rotation = None
        self.reset_attempts()

    def reset_attempts(self):
        self.previous = None
        self.stagnant = 0

    def next_move(self, error, *, align_heading=True, position_tolerance=3.0, yaw_tolerance=1.0):
        u, v, angle = error
        distance = math.hypot(u, v)
        if self.previous:
            axis, signed_ticks, old = self.previous
            if axis < 2:
                change = (np.array((u, v)) - old[:2]) / signed_ticks
                if np.linalg.norm(change) > 0.25:
                    self.translation[axis] = change
                    self.stagnant = 0
                else:
                    self.stagnant += 1
            elif angle is not None and old[2] is not None:
                change = ((angle - old[2] + 90) % 180 - 90) / signed_ticks
                if abs(change) > 0.08:
                    self.rotation = change
                    self.stagnant = 0
                else:
                    self.stagnant += 1
            self.previous = None
        if self.stagnant >= 2:
            raise ValueError("点动后目标变化太小")
        if distance > position_tolerance:
            missing = next((axis for axis, value in enumerate(self.translation) if value is None), None)
            if missing is not None:
                axis, ticks = missing, 4 * (1 + self.stagnant)
            else:
                matrix = np.column_stack(self.translation)
                if np.linalg.cond(matrix) > 10:
                    raise ValueError("前移和横移在画面上变化相近，检查相机观察姿态")
                move = np.linalg.solve(matrix, -np.array((u, v)))
                axis = int(np.argmax(np.abs(move)))
                ticks = 0.75 * float(move[axis])
        elif align_heading and angle is None:
            return "angle", 0
        elif align_heading and abs(angle) > yaw_tolerance:
            axis = 2
            ticks = 4 * (1 + self.stagnant) if self.rotation is None else -0.75 * angle / self.rotation
        else:
            return None, 0
        signed_ticks = (1 if ticks >= 0 else -1) * max(1, min(8, round(abs(ticks))))
        self.previous = axis, signed_ticks, error
        return 2 * axis + (1 if signed_ticks > 0 else 2), abs(signed_ticks)
