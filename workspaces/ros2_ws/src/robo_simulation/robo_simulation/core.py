"""Nucleo matematico independente do ROS para a simulacao 2D."""

from dataclasses import dataclass
import math
from typing import Iterable, Sequence, Tuple


def normalize_angle(angle: float) -> float:
    """Normaliza um angulo para [-pi, pi)."""
    return math.atan2(math.sin(angle), math.cos(angle))


def move_toward(current: float, target: float, maximum_step: float) -> float:
    """Aproxima current de target sem ultrapassar maximum_step."""
    if maximum_step < 0.0:
        raise ValueError("maximum_step deve ser nao negativo")
    difference = target - current
    if abs(difference) <= maximum_step:
        return target
    return current + math.copysign(maximum_step, difference)


@dataclass(frozen=True)
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


@dataclass(frozen=True)
class RectangleFootprint:
    """Retangulo da base no frame do robo, incluindo margem de seguranca."""

    half_length: float
    half_width: float

    def __post_init__(self) -> None:
        if self.half_length <= 0.0 or self.half_width <= 0.0:
            raise ValueError("As semidimensoes do footprint devem ser positivas")

    @property
    def circumscribed_radius(self) -> float:
        """Raio do menor circulo que envolve o retangulo em qualquer yaw."""
        return math.hypot(self.half_length, self.half_width)

    def corners(self, pose: Pose2D) -> Tuple[Tuple[float, float], ...]:
        """Quatro cantos do retangulo orientado no frame do mundo."""
        forward = (math.cos(pose.yaw), math.sin(pose.yaw))
        left = (-forward[1], forward[0])
        return tuple(
            (
                pose.x
                + longitudinal * self.half_length * forward[0]
                + lateral * self.half_width * left[0],
                pose.y
                + longitudinal * self.half_length * forward[1]
                + lateral * self.half_width * left[1],
            )
            for longitudinal, lateral in (
                (1.0, 1.0),
                (1.0, -1.0),
                (-1.0, -1.0),
                (-1.0, 1.0),
            )
        )


@dataclass(frozen=True)
class Box:
    min_x: float
    max_x: float
    min_y: float
    max_y: float

    @classmethod
    def from_center(
        cls, center_x: float, center_y: float, size_x: float, size_y: float
    ) -> "Box":
        if size_x <= 0.0 or size_y <= 0.0:
            raise ValueError("As dimensoes do obstaculo devem ser positivas")
        return cls(
            center_x - size_x * 0.5,
            center_x + size_x * 0.5,
            center_y - size_y * 0.5,
            center_y + size_y * 0.5,
        )


class MecanumKinematics:
    """Cinematica mecanum na ordem FL, FR, RL e RR."""

    def __init__(self, wheel_radius: float, length: float, width: float):
        if wheel_radius <= 0.0 or length <= 0.0 or width <= 0.0:
            raise ValueError("Geometria mecanum deve ser positiva")
        self.wheel_radius = float(wheel_radius)
        self.k = 0.5 * (float(length) + float(width))

    def wheels_from_body(
        self, vx: float, vy: float, wz: float
    ) -> Tuple[float, float, float, float]:
        r = self.wheel_radius
        k = self.k
        return (
            (vx - vy - k * wz) / r,
            (vx + vy + k * wz) / r,
            (vx + vy - k * wz) / r,
            (vx - vy + k * wz) / r,
        )

    def body_from_wheels(
        self, wheels: Sequence[float]
    ) -> Tuple[float, float, float]:
        if len(wheels) != 4:
            raise ValueError("Sao necessarias quatro velocidades de roda")
        fl, fr, rl, rr = (float(value) for value in wheels)
        r = self.wheel_radius
        return (
            r * (fl + fr + rl + rr) / 4.0,
            r * (-fl + fr + rl - rr) / 4.0,
            r * (-fl + fr - rl + rr) / (4.0 * self.k),
        )

    def raw_feedback_from_body(
        self,
        vx: float,
        vy: float,
        wz: float,
        correction_scales: Sequence[float],
    ) -> Tuple[float, float, float, float]:
        """Gera o sinal bruto que a odometria atual corrigira novamente."""
        if len(correction_scales) != 4:
            raise ValueError("correction_scales deve conter quatro valores")
        ideal = self.wheels_from_body(vx, vy, wz)
        result = []
        for value, correction in zip(ideal, correction_scales):
            correction = float(correction)
            if correction == 0.0:
                raise ValueError("Escala de correcao nao pode ser zero")
            result.append(value / correction)
        return tuple(result)


def integrate_pose(
    pose: Pose2D, vx: float, vy: float, wz: float, dt: float
) -> Pose2D:
    """Integra velocidades no corpo para uma pose no mundo."""
    if dt < 0.0:
        raise ValueError("dt deve ser nao negativo")
    cosine = math.cos(pose.yaw)
    sine = math.sin(pose.yaw)
    return Pose2D(
        pose.x + (vx * cosine - vy * sine) * dt,
        pose.y + (vx * sine + vy * cosine) * dt,
        normalize_angle(pose.yaw + wz * dt),
    )


def offset_pose(
    origin: Pose2D,
    forward: float,
    left: float,
    yaw_offset: float = 0.0,
) -> Pose2D:
    """Converte um deslocamento no frame inicial para o frame global."""
    values = (origin.x, origin.y, origin.yaw, forward, left, yaw_offset)
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("Pose e deslocamento devem conter valores finitos")
    cosine = math.cos(origin.yaw)
    sine = math.sin(origin.yaw)
    return Pose2D(
        origin.x + float(forward) * cosine - float(left) * sine,
        origin.y + float(forward) * sine + float(left) * cosine,
        normalize_angle(origin.yaw + float(yaw_offset)),
    )


def boxes_from_flat(values: Iterable[float]) -> Tuple[Box, ...]:
    """Converte [cx, cy, sx, sy, ...] em caixas."""
    raw = [float(value) for value in values]
    if len(raw) % 4 != 0:
        raise ValueError("obstacle_boxes deve conter grupos cx, cy, sx, sy")
    return tuple(
        Box.from_center(*raw[index : index + 4])
        for index in range(0, len(raw), 4)
    )


def _ray_box_distance(
    origin_x: float,
    origin_y: float,
    direction_x: float,
    direction_y: float,
    box: Box,
) -> float | None:
    entering = -math.inf
    leaving = math.inf
    for origin, direction, minimum, maximum in (
        (origin_x, direction_x, box.min_x, box.max_x),
        (origin_y, direction_y, box.min_y, box.max_y),
    ):
        if abs(direction) < 1.0e-12:
            if origin < minimum or origin > maximum:
                return None
            continue
        first = (minimum - origin) / direction
        second = (maximum - origin) / direction
        if first > second:
            first, second = second, first
        entering = max(entering, first)
        leaving = min(leaving, second)
        if leaving < entering:
            return None

    if entering >= 0.0:
        return entering
    if leaving >= 0.0:
        return leaving
    return None


def _rectangle_intersects_box(
    pose: Pose2D, footprint: RectangleFootprint, box: Box
) -> bool:
    """Teste SAT entre um footprint orientado e um obstaculo alinhado."""
    cosine = math.cos(pose.yaw)
    sine = math.sin(pose.yaw)
    forward = (cosine, sine)
    left = (-sine, cosine)
    box_center = (
        0.5 * (box.min_x + box.max_x),
        0.5 * (box.min_y + box.max_y),
    )
    box_half = (
        0.5 * (box.max_x - box.min_x),
        0.5 * (box.max_y - box.min_y),
    )
    center_delta = (box_center[0] - pose.x, box_center[1] - pose.y)

    for axis in ((1.0, 0.0), (0.0, 1.0), forward, left):
        center_distance = abs(
            center_delta[0] * axis[0] + center_delta[1] * axis[1]
        )
        footprint_projection = (
            footprint.half_length
            * abs(forward[0] * axis[0] + forward[1] * axis[1])
            + footprint.half_width
            * abs(left[0] * axis[0] + left[1] * axis[1])
        )
        box_projection = (
            box_half[0] * abs(axis[0]) + box_half[1] * abs(axis[1])
        )
        if center_distance > footprint_projection + box_projection:
            return False
    return True


class World2D:
    """Sala retangular com obstaculos retangulares."""

    def __init__(self, room: Box, obstacles: Sequence[Box]):
        if room.min_x >= room.max_x or room.min_y >= room.max_y:
            raise ValueError("Limites da sala invalidos")
        self.room = room
        self.obstacles = tuple(obstacles)

    def pose_is_free(self, pose: Pose2D, radius: float) -> bool:
        """Compatibilidade: colisao circular conservada para testes externos."""
        if radius < 0.0:
            raise ValueError("Raio de colisao deve ser nao negativo")
        if not (
            self.room.min_x + radius <= pose.x <= self.room.max_x - radius
            and self.room.min_y + radius <= pose.y <= self.room.max_y - radius
        ):
            return False

        for obstacle in self.obstacles:
            closest_x = min(max(pose.x, obstacle.min_x), obstacle.max_x)
            closest_y = min(max(pose.y, obstacle.min_y), obstacle.max_y)
            if math.hypot(pose.x - closest_x, pose.y - closest_y) <= radius:
                return False
        return True

    def footprint_is_free(
        self, pose: Pose2D, footprint: RectangleFootprint
    ) -> bool:
        """Verifica paredes e obstaculos usando o retangulo orientado real."""
        for corner_x, corner_y in footprint.corners(pose):
            if not (
                self.room.min_x < corner_x < self.room.max_x
                and self.room.min_y < corner_y < self.room.max_y
            ):
                return False

        return not any(
            _rectangle_intersects_box(pose, footprint, obstacle)
            for obstacle in self.obstacles
        )

    def raycast(
        self,
        origin_x: float,
        origin_y: float,
        angle: float,
        range_min: float,
        range_max: float,
    ) -> float:
        if range_min < 0.0 or range_max <= range_min:
            raise ValueError("Faixa do LiDAR invalida")
        direction_x = math.cos(angle)
        direction_y = math.sin(angle)
        candidates = []

        room_distance = _ray_box_distance(
            origin_x,
            origin_y,
            direction_x,
            direction_y,
            self.room,
        )
        if room_distance is not None:
            candidates.append(room_distance)

        for obstacle in self.obstacles:
            distance = _ray_box_distance(
                origin_x,
                origin_y,
                direction_x,
                direction_y,
                obstacle,
            )
            if distance is not None:
                candidates.append(distance)

        positive = [distance for distance in candidates if distance >= 0.0]
        if not positive:
            return math.inf
        nearest = min(positive)
        if nearest > range_max:
            return math.inf
        return max(range_min, nearest)
