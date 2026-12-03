"""Funcoes puras para adaptar juntas do Gazebo ao contrato dos encoders."""

import math
from typing import Sequence


WHEEL_JOINTS = (
    "front_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
)


def _leaf_name(name: str) -> str:
    """Remove namespaces ROS, Gazebo ou SDF do nome de uma junta."""
    return str(name).replace("::", "/").rstrip("/").rsplit("/", 1)[-1]


def ordered_joint_values(
    names: Sequence[str], values: Sequence[float]
) -> tuple[float, float, float, float]:
    """Retorna FL, FR, RL e RR, aceitando nomes com namespace."""
    if len(names) != len(values):
        raise ValueError("names e values devem ter o mesmo tamanho")
    by_name = {}
    for name, value in zip(names, values):
        leaf = _leaf_name(name)
        numeric = float(value)
        if not math.isfinite(numeric):
            raise ValueError(f"velocidade nao finita em {leaf}")
        by_name[leaf] = numeric
    missing = [name for name in WHEEL_JOINTS if name not in by_name]
    if missing:
        raise ValueError("juntas ausentes: " + ", ".join(missing))
    return tuple(by_name[name] for name in WHEEL_JOINTS)


def firmware_like_feedback(
    ideal_wheel_speeds: Sequence[float], correction_scales: Sequence[float]
) -> tuple[float, float, float, float]:
    """Gera o sinal bruto que wheel_odometry corrigira novamente."""
    if len(ideal_wheel_speeds) != 4 or len(correction_scales) != 4:
        raise ValueError("Sao necessarios quatro valores FL, FR, RL e RR")
    result = []
    for speed, scale in zip(ideal_wheel_speeds, correction_scales):
        speed = float(speed)
        scale = float(scale)
        if not math.isfinite(speed) or not math.isfinite(scale):
            raise ValueError("Velocidades e escalas devem ser finitas")
        if scale <= 0.0:
            raise ValueError("Escalas devem ser positivas")
        result.append(speed / scale)
    return tuple(result)


def corrected_body_velocity(
    raw_feedback: Sequence[float],
    correction_scales: Sequence[float],
    wheel_radius: float,
    robot_length: float,
    robot_width: float,
) -> tuple[float, float, float]:
    """Replica a cinemática inversa usada por robo_odometry."""
    if len(raw_feedback) != 4 or len(correction_scales) != 4:
        raise ValueError("Sao necessarios quatro valores FL, FR, RL e RR")
    radius = float(wheel_radius)
    k = 0.5 * (float(robot_length) + float(robot_width))
    if radius <= 0.0 or k <= 0.0:
        raise ValueError("Geometria mecanum deve ser positiva")
    fl, fr, rl, rr = (
        float(value) * float(scale)
        for value, scale in zip(raw_feedback, correction_scales)
    )
    return (
        radius * (fl + fr + rl + rr) / 4.0,
        radius * (-fl + fr + rl - rr) / 4.0,
        radius * (-fl + fr - rl + rr) / (4.0 * k),
    )
