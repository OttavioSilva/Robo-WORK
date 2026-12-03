"""Compara continuamente a odometria calculada com a pose virtual real."""

import math
from typing import Sequence

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw(message: Odometry) -> float:
    quaternion = message.pose.pose.orientation
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


class AccuracyMonitor(Node):
    def __init__(self) -> None:
        super().__init__("simulation_accuracy_monitor")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("ground_truth_topic", "/ground_truth/odom")
        self.declare_parameter("warning_translation_m", 0.08)
        self.declare_parameter("warning_yaw_rad", 0.10)
        self.declare_parameter("report_period_s", 2.0)
        self._odom = None
        self._truth = None
        self.create_subscription(
            Odometry,
            str(self.get_parameter("odom_topic").value),
            self._on_odom,
            20,
        )
        self.create_subscription(
            Odometry,
            str(self.get_parameter("ground_truth_topic").value),
            self._on_truth,
            20,
        )
        self.create_timer(
            max(0.5, float(self.get_parameter("report_period_s").value)),
            self._report,
        )

    def _on_odom(self, message: Odometry) -> None:
        self._odom = message

    def _on_truth(self, message: Odometry) -> None:
        self._truth = message

    def _report(self) -> None:
        if self._odom is None or self._truth is None:
            self.get_logger().warning("Aguardando /odom e /ground_truth/odom")
            return
        odom_position = self._odom.pose.pose.position
        truth_position = self._truth.pose.pose.position
        translation = math.hypot(
            odom_position.x - truth_position.x,
            odom_position.y - truth_position.y,
        )
        yaw_error = abs(
            math.atan2(
                math.sin(yaw(self._odom) - yaw(self._truth)),
                math.cos(yaw(self._odom) - yaw(self._truth)),
            )
        )
        message = (
            f"Erro odometrico: posicao={translation:.4f} m, "
            f"yaw={yaw_error:.4f} rad"
        )
        if (
            translation > float(
                self.get_parameter("warning_translation_m").value
            )
            or yaw_error > float(self.get_parameter("warning_yaw_rad").value)
        ):
            self.get_logger().warning(message)
        else:
            self.get_logger().info(message)


def main(args: Sequence[str] = None) -> None:
    rclpy.init(args=args)
    node = AccuracyMonitor()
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
