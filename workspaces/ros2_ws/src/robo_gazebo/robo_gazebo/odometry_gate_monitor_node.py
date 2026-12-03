"""Compara a odometria real do projeto com a pose fisica do Gazebo."""

import math
import time
from typing import Sequence

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import Trigger


def _yaw(message: Odometry) -> float:
    orientation = message.pose.pose.orientation
    return math.atan2(
        2.0
        * (
            orientation.w * orientation.z
            + orientation.x * orientation.y
        ),
        1.0
        - 2.0
        * (
            orientation.y * orientation.y
            + orientation.z * orientation.z
        ),
    )


def _normalize(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _pose(message: Odometry) -> tuple[float, float, float]:
    return (
        float(message.pose.pose.position.x),
        float(message.pose.pose.position.y),
        _yaw(message),
    )


def _relative(origin, current) -> tuple[float, float, float]:
    delta_x = current[0] - origin[0]
    delta_y = current[1] - origin[1]
    cosine = math.cos(origin[2])
    sine = math.sin(origin[2])
    return (
        delta_x * cosine + delta_y * sine,
        -delta_x * sine + delta_y * cosine,
        _normalize(current[2] - origin[2]),
    )


class OdometryGateMonitor(Node):
    """Mede erro atual e maximo durante a sequencia mecanum."""

    def __init__(self) -> None:
        super().__init__("gazebo_odometry_gate")
        self.declare_parameter("wheel_topic", "/wheel_speeds")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("truth_topic", "/ground_truth/odom")
        self.declare_parameter("timeout_s", 1.0)
        self.declare_parameter("current_position_limit_m", 0.05)
        self.declare_parameter("current_yaw_limit_rad", 0.05)
        self.declare_parameter("maximum_position_limit_m", 0.08)
        self.declare_parameter("maximum_yaw_limit_rad", 0.10)

        wheel_topic = str(self.get_parameter("wheel_topic").value)
        odom_topic = str(self.get_parameter("odom_topic").value)
        truth_topic = str(self.get_parameter("truth_topic").value)
        if (
            wheel_topic != "/wheel_speeds"
            or odom_topic != "/odom"
            or truth_topic != "/ground_truth/odom"
        ):
            raise ValueError("Topicos do Gate 3 nao podem ser remapeados")

        self._timeout = float(self.get_parameter("timeout_s").value)
        self._current_position_limit = float(
            self.get_parameter("current_position_limit_m").value
        )
        self._current_yaw_limit = float(
            self.get_parameter("current_yaw_limit_rad").value
        )
        self._maximum_position_limit = float(
            self.get_parameter("maximum_position_limit_m").value
        )
        self._maximum_yaw_limit = float(
            self.get_parameter("maximum_yaw_limit_rad").value
        )

        self._wheel_time = None
        self._odom_time = None
        self._truth_time = None
        self._wheel_messages = 0
        self._odom_messages = 0
        self._truth_messages = 0
        self._latest_wheels = None
        self._odom_pose = None
        self._truth_pose = None
        self._odom_origin = None
        self._truth_origin = None
        self._relative_odom = (0.0, 0.0, 0.0)
        self._relative_truth = (0.0, 0.0, 0.0)
        self._current_position_error = math.inf
        self._current_yaw_error = math.inf
        self._maximum_position_error = 0.0
        self._maximum_yaw_error = 0.0
        self._maximum_truth_translation = 0.0
        self._maximum_truth_yaw = 0.0
        self._ready_reported = False

        self.create_subscription(
            Float32MultiArray, wheel_topic, self._on_wheels, 20
        )
        self.create_subscription(Odometry, odom_topic, self._on_odom, 20)
        self.create_subscription(Odometry, truth_topic, self._on_truth, 20)
        self.create_service(
            Trigger, "/gazebo_odometry_gate/ready", self._on_ready
        )
        self.create_service(
            Trigger, "/gazebo_odometry_gate/status", self._on_status
        )
        self.create_timer(0.05, self._update)
        self.get_logger().info(
            "GATE ODOM aguardando /wheel_speeds, /odom e ground truth"
        )

    def _on_wheels(self, message: Float32MultiArray) -> None:
        if len(message.data) != 4:
            return
        values = tuple(float(value) for value in message.data)
        if not all(math.isfinite(value) for value in values):
            return
        self._latest_wheels = values
        self._wheel_time = time.monotonic()
        self._wheel_messages += 1

    def _on_odom(self, message: Odometry) -> None:
        self._odom_pose = _pose(message)
        if self._odom_origin is None:
            self._odom_origin = self._odom_pose
        self._odom_time = time.monotonic()
        self._odom_messages += 1

    def _on_truth(self, message: Odometry) -> None:
        self._truth_pose = _pose(message)
        if self._truth_origin is None:
            self._truth_origin = self._truth_pose
        self._truth_time = time.monotonic()
        self._truth_messages += 1

    def _fresh(self, stamp) -> bool:
        return stamp is not None and time.monotonic() - stamp <= self._timeout

    def _ready_evaluation(self) -> tuple[bool, str]:
        missing = []
        if not self._fresh(self._wheel_time):
            missing.append("/wheel_speeds")
        if not self._fresh(self._odom_time):
            missing.append("/odom")
        if not self._fresh(self._truth_time):
            missing.append("/ground_truth/odom")
        if missing:
            return False, "ausente ou atrasado: " + ", ".join(missing)
        if self._wheel_messages < 10 or self._odom_messages < 10:
            return False, "aguardando pelo menos 10 amostras"
        return True, "encoders virtuais e wheel_odometry ativos"

    def _update(self) -> None:
        ready, reason = self._ready_evaluation()
        if not ready:
            return
        self._relative_odom = _relative(
            self._odom_origin, self._odom_pose
        )
        self._relative_truth = _relative(
            self._truth_origin, self._truth_pose
        )
        delta_x = self._relative_odom[0] - self._relative_truth[0]
        delta_y = self._relative_odom[1] - self._relative_truth[1]
        self._current_position_error = math.hypot(delta_x, delta_y)
        self._current_yaw_error = abs(
            _normalize(self._relative_odom[2] - self._relative_truth[2])
        )
        self._maximum_position_error = max(
            self._maximum_position_error, self._current_position_error
        )
        self._maximum_yaw_error = max(
            self._maximum_yaw_error, self._current_yaw_error
        )
        self._maximum_truth_translation = max(
            self._maximum_truth_translation,
            math.hypot(self._relative_truth[0], self._relative_truth[1]),
        )
        self._maximum_truth_yaw = max(
            self._maximum_truth_yaw, abs(self._relative_truth[2])
        )
        if not self._ready_reported:
            self._ready_reported = True
            self.get_logger().info(f"GATE ODOM PRONTO: {reason}")

    def _movement_observed(self) -> bool:
        return (
            self._maximum_truth_translation >= 0.10
            and self._maximum_truth_yaw >= 0.30
        )

    @staticmethod
    def _pose_text(pose) -> str:
        return f"x={pose[0]:.3f},y={pose[1]:.3f},yaw={pose[2]:.3f}"

    def _details(self) -> str:
        return (
            f"amostras rodas/odom/truth="
            f"{self._wheel_messages}/{self._odom_messages}/"
            f"{self._truth_messages}; "
            f"odom[{self._pose_text(self._relative_odom)}]; "
            f"truth[{self._pose_text(self._relative_truth)}]; "
            f"erro_atual={self._current_position_error:.4f}m/"
            f"{self._current_yaw_error:.4f}rad; "
            f"erro_max={self._maximum_position_error:.4f}m/"
            f"{self._maximum_yaw_error:.4f}rad"
        )

    def _on_ready(self, _request, response):
        passed, reason = self._ready_evaluation()
        response.success = passed
        response.message = f"{reason} | {self._details()}"
        return response

    def _on_status(self, _request, response):
        ready, reason = self._ready_evaluation()
        failures = []
        if not ready:
            failures.append(reason)
        if not self._movement_observed():
            failures.append("sequencia completa ainda nao observada")
        if self._current_position_error > self._current_position_limit:
            failures.append("erro final de posicao excedeu o limite")
        if self._current_yaw_error > self._current_yaw_limit:
            failures.append("erro final de yaw excedeu o limite")
        if self._maximum_position_error > self._maximum_position_limit:
            failures.append("pico de erro de posicao excedeu o limite")
        if self._maximum_yaw_error > self._maximum_yaw_limit:
            failures.append("pico de erro de yaw excedeu o limite")
        response.success = not failures
        verdict = "ODOMETRIA APROVADA" if not failures else "; ".join(failures)
        response.message = f"{verdict} | {self._details()}"
        return response


def main(args: Sequence[str] = None) -> None:
    rclpy.init(args=args)
    node = OdometryGateMonitor()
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
