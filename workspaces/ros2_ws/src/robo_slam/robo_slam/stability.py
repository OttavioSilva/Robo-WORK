"""Funcoes puras usadas pelo filtro de estabilidade do SLAM."""

import math
from statistics import median
from typing import Iterable, List, Sequence, Tuple


Pose2D = Tuple[float, float, float]


def angle_difference(current: float, previous: float) -> float:
    """Retorna a menor diferenca angular com sinal, em radianos."""
    return math.atan2(
        math.sin(current - previous),
        math.cos(current - previous),
    )


def pose_change(previous: Pose2D, current: Pose2D) -> Tuple[float, float]:
    """Retorna translacao e rotacao absolutas entre duas poses 2D."""
    translation = math.hypot(
        current[0] - previous[0],
        current[1] - previous[1],
    )
    rotation = abs(angle_difference(current[2], previous[2]))
    return translation, rotation


def consensus_range(
    values: Iterable[float],
    minimum_confirmations: int,
    tolerance_m: float,
    range_min: float,
    range_max: float,
) -> float:
    """Escolhe um retorno confirmado; obstaculos vencem empates com +inf."""
    if minimum_confirmations < 1:
        raise ValueError("minimum_confirmations precisa ser >= 1")
    if tolerance_m < 0.0:
        raise ValueError("tolerance_m precisa ser >= 0")

    finite = []
    positive_infinite = 0
    for raw_value in values:
        value = float(raw_value)
        if math.isinf(value) and value > 0.0:
            positive_infinite += 1
        elif math.isfinite(value) and range_min <= value <= range_max:
            finite.append(value)

    # Um retorno finito confirmado e conservador: se houver empate entre
    # obstaculo e espaco livre, o obstaculo permanece no scan do SLAM.
    if finite:
        center = float(median(finite))
        inliers = [
            value for value in finite if abs(value - center) <= tolerance_m
        ]
        if len(inliers) >= minimum_confirmations:
            return float(median(inliers))

    if positive_infinite >= minimum_confirmations:
        return math.inf

    # NaN significa que esse raio nao deve alterar o mapa nesta varredura.
    return math.nan


def consensus_ranges(
    history: Sequence[Sequence[float]],
    minimum_confirmations: int,
    tolerance_m: float,
    range_min: float,
    range_max: float,
) -> List[float]:
    """Aplica consenso temporal, indice a indice, a varios LaserScans."""
    if not history:
        return []
    count = len(history[0])
    if any(len(scan) != count for scan in history):
        raise ValueError("todos os scans do historico devem ter o mesmo tamanho")

    return [
        consensus_range(
            (scan[index] for scan in history),
            minimum_confirmations,
            tolerance_m,
            range_min,
            range_max,
        )
        for index in range(count)
    ]
