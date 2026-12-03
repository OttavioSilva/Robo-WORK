"""Funcoes puras usadas pelo ensaio fisico do Nav2."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float


def normalize_angle(value: float) -> float:
    return math.atan2(math.sin(value), math.cos(value))


def offset_pose(
    origin: Pose2D,
    forward_m: float,
    left_m: float,
    yaw_offset_rad: float,
) -> Pose2D:
    """Converte um deslocamento no corpo em uma pose no frame global."""
    cosine = math.cos(origin.yaw)
    sine = math.sin(origin.yaw)
    return Pose2D(
        x=origin.x + forward_m * cosine - left_m * sine,
        y=origin.y + forward_m * sine + left_m * cosine,
        yaw=normalize_angle(origin.yaw + yaw_offset_rad),
    )


def pose_difference(first: Pose2D, second: Pose2D) -> tuple[float, float]:
    translation = math.hypot(second.x - first.x, second.y - first.y)
    rotation = abs(normalize_angle(second.yaw - first.yaw))
    return translation, rotation
