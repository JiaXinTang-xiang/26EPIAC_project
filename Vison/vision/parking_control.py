"""按停轮后的画面计算底盘对齐短步。"""

import math
import numpy as np


class ParkingPID:
    """用停轮后的像素误差和拟合角计算下一次短步。输出单位为 40 ms 的 tick。"""

    def __init__(self):
        self.previous = None
        self.integral = [0.0, 0.0, 0.0]
        self.attempts = 0

    def next_move(self, error, stamp, gains, directions, *, align_heading,
                  position_tolerance, yaw_tolerance):
        u, v, angle = error
        position_aligned = math.hypot(u, v) <= position_tolerance
        if not position_aligned:
            axis = 0 if abs(u) >= abs(v) else 1
        elif align_heading and angle is None:
            return "angle", 0
        elif align_heading and abs(angle) > yaw_tolerance:
            axis = 2
        else:
            return None, 0

        if self.attempts >= 28:
            raise ValueError("多次点动后仍未对齐，请检查方向和 PID")
        value = error[axis]
        kp, ki, kd = gains[1 if axis == 2 else 0]
        limit = 8  # 两板现有短步协议的最大 tick
        integral = self.integral[axis]
        derivative = 0.0
        if self.previous is not None:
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
        ticks = max(1, min(limit, round(abs(output))))
        direction = directions[axis]
        if output < 0:
            direction = ((direction - 1) ^ 1) + 1
        self.attempts += 1
        return direction, ticks


class ParkingControl:
    """每次只返回一个点动。调用者在底盘停车并取得新帧后再调用。"""

    def __init__(self):
        self.translation = [None, None]
        self.rotation = None
        self.reset_attempts()

    def reset_attempts(self):
        self.previous = None
        self.attempts = 0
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
        if self.attempts >= 28:
            raise ValueError("多次点动后仍未对齐")
        signed_ticks = (1 if ticks >= 0 else -1) * max(1, min(8, round(abs(ticks))))
        self.previous = axis, signed_ticks, error
        self.attempts += 1
        return 2 * axis + (1 if signed_ticks > 0 else 2), abs(signed_ticks)
