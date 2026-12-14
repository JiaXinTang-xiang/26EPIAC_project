"""三点全场标定的纯计算逻辑，不执行串口动作。"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Pose2D:
    x_mm: float
    y_mm: float
    yaw_deg: float


@dataclass(frozen=True)
class RigidTransform2D:
    """把系统观测坐标转换到地图坐标的二维刚体变换。"""

    translation_x_mm: float
    translation_y_mm: float
    yaw_offset_deg: float
    max_residual_mm: float

    def apply(self, pose: Pose2D) -> Pose2D:
        angle = math.radians(self.yaw_offset_deg)
        cosine, sine = math.cos(angle), math.sin(angle)
        return Pose2D(
            self.translation_x_mm + cosine * pose.x_mm - sine * pose.y_mm,
            self.translation_y_mm + sine * pose.x_mm + cosine * pose.y_mm,
            normalize_angle_deg(pose.yaw_deg + self.yaw_offset_deg),
        )


@dataclass(frozen=True)
class ValidationResult:
    """独立验证点经三点校正后的坐标误差。"""

    corrected_pose: Pose2D
    error_x_mm: float
    error_y_mm: float
    position_error_mm: float
    yaw_error_deg: float


def normalize_angle_deg(angle_deg: float) -> float:
    """将角度归一化到 [-180, 180)。"""
    value = (float(angle_deg) + 180.0) % 360.0 - 180.0
    return 180.0 if value == -180.0 else value


def parse_pose_line(line: str) -> Pose2D | None:
    """解析下位机的 POSE,x,y,yaw 文本行；其他日志返回 None。"""
    if not isinstance(line, str):
        return None
    fields = [field.strip() for field in line.strip().split(",")]
    if len(fields) != 4 or fields[0].upper() != "POSE":
        return None
    try:
        values = tuple(float(value) for value in fields[1:])
    except ValueError:
        return None
    if not all(math.isfinite(value) for value in values):
        return None
    return Pose2D(*values)


def evaluate_validation_point(
    transform: RigidTransform2D,
    expected_map_pose: Pose2D,
    observed_pose: Pose2D,
) -> ValidationResult:
    """将独立点的系统 POSE 换算到地图坐标并计算验证误差。"""
    corrected_pose = transform.apply(observed_pose)
    error_x = corrected_pose.x_mm - expected_map_pose.x_mm
    error_y = corrected_pose.y_mm - expected_map_pose.y_mm
    return ValidationResult(
        corrected_pose=corrected_pose,
        error_x_mm=error_x,
        error_y_mm=error_y,
        position_error_mm=math.hypot(error_x, error_y),
        yaw_error_deg=normalize_angle_deg(
            corrected_pose.yaw_deg - expected_map_pose.yaw_deg
        ),
    )


def fit_rigid_transform(
    map_poses: tuple[Pose2D, ...] | list[Pose2D],
    observed_poses: tuple[Pose2D, ...] | list[Pose2D],
) -> RigidTransform2D:
    """用对应的三个地图点和系统观测点拟合观测到地图的刚体变换。"""
    if len(map_poses) != 3 or len(observed_poses) != 3:
        raise ValueError("三点标定必须提供恰好 3 个地图点和 3 个观测点")

    def twice_area(points: tuple[Pose2D, ...] | list[Pose2D]) -> float:
        first, second, third = points
        return ((second.x_mm - first.x_mm) * (third.y_mm - first.y_mm) -
                (second.y_mm - first.y_mm) * (third.x_mm - first.x_mm))

    if abs(twice_area(map_poses)) < 1e-6 or abs(twice_area(observed_poses)) < 1e-6:
        raise ValueError("三点不能共线")

    map_x = sum(p.x_mm for p in map_poses) / 3.0
    map_y = sum(p.y_mm for p in map_poses) / 3.0
    observed_x = sum(p.x_mm for p in observed_poses) / 3.0
    observed_y = sum(p.y_mm for p in observed_poses) / 3.0
    covariance_a = 0.0
    covariance_b = 0.0
    for target, source in zip(map_poses, observed_poses):
        target_x, target_y = target.x_mm - map_x, target.y_mm - map_y
        source_x, source_y = source.x_mm - observed_x, source.y_mm - observed_y
        covariance_a += source_x * target_x + source_y * target_y
        covariance_b += source_x * target_y - source_y * target_x

    yaw_offset = math.degrees(math.atan2(covariance_b, covariance_a))
    angle = math.radians(yaw_offset)
    cosine, sine = math.cos(angle), math.sin(angle)
    translation_x = map_x - (cosine * observed_x - sine * observed_y)
    translation_y = map_y - (sine * observed_x + cosine * observed_y)

    residuals = []
    for target, source in zip(map_poses, observed_poses):
        corrected_x = translation_x + cosine * source.x_mm - sine * source.y_mm
        corrected_y = translation_y + sine * source.x_mm + cosine * source.y_mm
        residuals.append(math.hypot(corrected_x - target.x_mm,
                                    corrected_y - target.y_mm))
    yaw_differences = [
        normalize_angle_deg(target.yaw_deg - source.yaw_deg)
        for target, source in zip(map_poses, observed_poses)
    ]
    yaw_offset = normalize_angle_deg(sum(yaw_differences) / 3.0)
    return RigidTransform2D(
        translation_x, translation_y, yaw_offset, max(residuals)
    )
