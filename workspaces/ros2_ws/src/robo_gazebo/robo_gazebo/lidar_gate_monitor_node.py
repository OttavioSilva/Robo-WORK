"""Verifica o LiDAR do Gate 2 sem publicar comandos de movimento."""

import math
import time
from typing import Sequence

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger


class LidarGateMonitor(Node):
    """Resume taxa, frame e distancias dos scans bruto e frontal."""

    def __init__(self) -> None:
        super().__init__("gazebo_lidar_gate")
        self.declare_parameter("raw_topic", "/scan_raw")
        self.declare_parameter("front_topic", "/scan_front")
        self.declare_parameter("timeout_s", 1.0)

        raw_topic = str(self.get_parameter("raw_topic").value)
        front_topic = str(self.get_parameter("front_topic").value)
        self._timeout = float(self.get_parameter("timeout_s").value)
        if raw_topic != "/scan_raw" or front_topic != "/scan_front":
            raise ValueError(
                "Este gate aceita somente /scan_raw e /scan_front"
            )
        if not math.isfinite(self._timeout) or self._timeout <= 0.0:
            raise ValueError("timeout_s deve ser finito e positivo")

        self._raw = None
        self._front = None
        self._ready_reported = False
        self.create_subscription(LaserScan, raw_topic, self._on_raw, 10)
        self.create_subscription(LaserScan, front_topic, self._on_front, 10)
        self.create_service(
            Trigger, "/gazebo_lidar_gate/status", self._on_status
        )
        self.create_timer(0.5, self._check_ready)
        self.get_logger().info(
            "GATE LIDAR aguardando /scan_raw e /scan_front; sem movimento"
        )

    @staticmethod
    def _snapshot(message: LaserScan):
        values = list(message.ranges)
        finite = [value for value in values if math.isfinite(value)]
        return {
            "received": time.monotonic(),
            "frame": message.header.frame_id,
            "total": len(values),
            "finite": len(finite),
            "inf": sum(math.isinf(value) for value in values),
            "nan": sum(math.isnan(value) for value in values),
            "minimum": min(finite) if finite else math.inf,
            "angle_min": float(message.angle_min),
            "angle_max": float(message.angle_max),
            "range_min": float(message.range_min),
            "range_max": float(message.range_max),
        }

    def _on_raw(self, message: LaserScan) -> None:
        self._raw = self._snapshot(message)

    def _on_front(self, message: LaserScan) -> None:
        self._front = self._snapshot(message)

    def _fresh(self, snapshot) -> bool:
        return (
            snapshot is not None
            and time.monotonic() - snapshot["received"] <= self._timeout
        )

    @staticmethod
    def _text(name: str, snapshot) -> str:
        if snapshot is None:
            return f"{name}=AUSENTE"
        minimum = (
            f"{snapshot['minimum']:.3f}m"
            if math.isfinite(snapshot["minimum"])
            else "sem_retorno"
        )
        return (
            f"{name}: frame={snapshot['frame']}; total={snapshot['total']}; "
            f"validos={snapshot['finite']}; inf={snapshot['inf']}; "
            f"nan={snapshot['nan']}; minimo={minimum}"
        )

    def _evaluation(self) -> tuple[bool, str]:
        if not self._fresh(self._raw):
            return False, "/scan_raw ausente ou atrasado"
        if not self._fresh(self._front):
            return False, "/scan_front ausente ou atrasado"
        if self._raw["frame"] != "laser_raw":
            return False, f"frame inesperado: {self._raw['frame']}"
        if self._raw["total"] != 180:
            return False, f"quantidade inesperada: {self._raw['total']} raios"
        if self._raw["finite"] == 0 or self._front["finite"] == 0:
            return False, "nenhum obstaculo produziu retorno finito"
        if not 0.70 <= self._raw["minimum"] <= 1.50:
            return False, (
                "distancia minima fora do gate: "
                f"{self._raw['minimum']:.3f} m"
            )
        return True, "LiDAR, filtro frontal e obstaculos aprovados"

    def _check_ready(self) -> None:
        passed, reason = self._evaluation()
        if passed and not self._ready_reported:
            self._ready_reported = True
            self.get_logger().info(f"GATE LIDAR PRONTO: {reason}")

    def _on_status(self, _request, response):
        passed, reason = self._evaluation()
        response.success = passed
        response.message = (
            f"{reason} | {self._text('raw', self._raw)} | "
            f"{self._text('frontal', self._front)}"
        )
        return response


def main(args: Sequence[str] = None) -> None:
    rclpy.init(args=args)
    node = LidarGateMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
