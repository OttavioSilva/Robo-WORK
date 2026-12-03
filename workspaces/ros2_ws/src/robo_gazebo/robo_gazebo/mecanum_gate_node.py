"""Executa movimentos curtos e limitados para validar o mecanum no Gazebo."""

import math
import time
from typing import Sequence

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


def _normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _yaw(message: Odometry) -> float:
    orientation = message.pose.pose.orientation
    sin_yaw = 2.0 * (
        orientation.w * orientation.z + orientation.x * orientation.y
    )
    cos_yaw = 1.0 - 2.0 * (
        orientation.y * orientation.y + orientation.z * orientation.z
    )
    return math.atan2(sin_yaw, cos_yaw)


class MecanumGateNode(Node):
    """Publica apenas em /sim/cmd_vel e sempre encerra com comando zero."""

    def __init__(self) -> None:
        super().__init__("gazebo_mecanum_gate")

        self.declare_parameter("cmd_topic", "/sim/cmd_vel")
        self.declare_parameter("odom_topic", "/ground_truth/odom")
        self.declare_parameter("forward_speed_mps", 0.08)
        self.declare_parameter("lateral_speed_mps", 0.08)
        self.declare_parameter("yaw_speed_rad_s", 0.30)
        self.declare_parameter("motion_duration_s", 2.0)
        self.declare_parameter("stop_duration_s", 1.0)
        self.declare_parameter("odom_timeout_s", 1.0)

        cmd_topic = str(self.get_parameter("cmd_topic").value)
        odom_topic = str(self.get_parameter("odom_topic").value)
        if cmd_topic != "/sim/cmd_vel":
            raise ValueError("Este gate aceita somente cmd_topic=/sim/cmd_vel")

        forward = self._positive_parameter("forward_speed_mps")
        lateral = self._positive_parameter("lateral_speed_mps")
        yaw_speed = self._positive_parameter("yaw_speed_rad_s")
        motion_duration = self._positive_parameter("motion_duration_s")
        stop_duration = self._positive_parameter("stop_duration_s")
        self._odom_timeout = self._positive_parameter("odom_timeout_s")

        self._segments = (
            ("FRENTE", motion_duration, forward, 0.0, 0.0),
            ("PARADA_1", stop_duration, 0.0, 0.0, 0.0),
            ("LATERAL_ESQUERDA", motion_duration, 0.0, lateral, 0.0),
            ("PARADA_2", stop_duration, 0.0, 0.0, 0.0),
            ("ROTACAO_ANTI_HORARIA", motion_duration, 0.0, 0.0, yaw_speed),
            ("PARADA_FINAL", 0.50, 0.0, 0.0, 0.0),
        )

        self._command_publisher = self.create_publisher(Twist, cmd_topic, 10)
        self.create_subscription(Odometry, odom_topic, self._on_odom, 20)

        status_qos = QoSProfile(depth=1)
        status_qos.reliability = ReliabilityPolicy.RELIABLE
        status_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._status_publisher = self.create_publisher(
            String, "/gazebo_gate/state", status_qos
        )
        self.create_service(Trigger, "/gazebo_gate/start", self._on_start)
        self.create_service(Trigger, "/gazebo_gate/stop", self._on_stop)
        self.create_service(Trigger, "/gazebo_gate/status", self._on_status)
        self.create_timer(0.05, self._update)

        self._latest_pose = None
        self._last_odom_wall = None
        self._origin = None
        self._running = False
        self._segment_index = -1
        self._segment_started = None
        self._state = "AGUARDANDO"
        self._detail = "Aguardando odometria e comando START."
        self._publish_zero()
        self._publish_status()
        self.get_logger().info(
            "GATE GAZEBO pronto: publica exclusivamente em /sim/cmd_vel"
        )

    def _positive_parameter(self, name: str) -> float:
        value = float(self.get_parameter(name).value)
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f"{name} deve ser finito e positivo")
        return value

    def _on_odom(self, message: Odometry) -> None:
        self._latest_pose = (
            float(message.pose.pose.position.x),
            float(message.pose.pose.position.y),
            _yaw(message),
        )
        self._last_odom_wall = time.monotonic()

    def _odom_is_fresh(self) -> tuple[bool, str]:
        if self._latest_pose is None or self._last_odom_wall is None:
            return False, "/ground_truth/odom ainda nao foi recebido"
        age = time.monotonic() - self._last_odom_wall
        if age > self._odom_timeout:
            return False, f"/ground_truth/odom atrasado ({age:.2f} s)"
        return True, "odometria recente"

    def _publish_command(self, vx: float, vy: float, wz: float) -> None:
        command = Twist()
        command.linear.x = float(vx)
        command.linear.y = float(vy)
        command.angular.z = float(wz)
        self._command_publisher.publish(command)

    def _publish_zero(self) -> None:
        self._publish_command(0.0, 0.0, 0.0)

    def _publish_status(self) -> None:
        message = String()
        message.data = f"{self._state} | {self._detail}"
        self._status_publisher.publish(message)

    def _set_status(self, state: str, detail: str, warning: bool = False) -> None:
        self._state = state
        self._detail = detail
        self._publish_status()
        text = f"GATE GAZEBO: {state}: {detail}"
        if warning:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)

    def _relative_displacement(self) -> tuple[float, float, float] | None:
        if self._origin is None or self._latest_pose is None:
            return None
        origin_x, origin_y, origin_yaw = self._origin
        current_x, current_y, current_yaw = self._latest_pose
        delta_x = current_x - origin_x
        delta_y = current_y - origin_y
        cosine = math.cos(origin_yaw)
        sine = math.sin(origin_yaw)
        return (
            delta_x * cosine + delta_y * sine,
            -delta_x * sine + delta_y * cosine,
            _normalize_angle(current_yaw - origin_yaw),
        )

    def _displacement_text(self) -> str:
        displacement = self._relative_displacement()
        if displacement is None:
            return "deslocamento indisponivel"
        x_value, y_value, yaw_value = displacement
        return (
            f"delta_x={x_value:.3f} m; delta_y={y_value:.3f} m; "
            f"delta_yaw={yaw_value:.3f} rad"
        )

    def _on_start(self, _request, response):
        if self._running:
            response.success = False
            response.message = f"Gate ja esta ativo: {self._state}"
            return response
        odom_ok, reason = self._odom_is_fresh()
        if not odom_ok:
            response.success = False
            response.message = f"Inicio recusado: {reason}"
            return response

        self._origin = self._latest_pose
        self._running = True
        self._segment_index = 0
        self._segment_started = time.monotonic()
        name, duration, vx, vy, wz = self._segments[0]
        self._set_status(
            name,
            f"duracao={duration:.2f} s; vx={vx:.2f}; vy={vy:.2f}; wz={wz:.2f}",
        )
        response.success = True
        response.message = (
            "Gate iniciado: frente, parada, lateral esquerda, parada e rotacao."
        )
        return response

    def _on_stop(self, _request, response):
        was_running = self._running
        self._running = False
        self._segment_index = -1
        self._segment_started = None
        self._publish_zero()
        self._set_status(
            "CANCELADO" if was_running else "PARADO",
            self._displacement_text(),
            warning=was_running,
        )
        response.success = True
        response.message = "Comando zero publicado."
        return response

    def _on_status(self, _request, response):
        response.success = True
        response.message = f"estado={self._state}; detalhe={self._detail}"
        return response

    def _finish(self, state: str, detail: str, warning: bool = False) -> None:
        self._running = False
        self._segment_index = -1
        self._segment_started = None
        self._publish_zero()
        self._set_status(state, detail, warning=warning)

    def _update(self) -> None:
        if not self._running:
            # O zero continuo impede que o plugin retenha o ultimo comando.
            self._publish_zero()
            return

        odom_ok, reason = self._odom_is_fresh()
        if not odom_ok:
            self._finish("FALHA", reason, warning=True)
            return

        name, duration, vx, vy, wz = self._segments[self._segment_index]
        self._publish_command(vx, vy, wz)
        if time.monotonic() - self._segment_started < duration:
            return

        self._segment_index += 1
        if self._segment_index >= len(self._segments):
            self._finish("CONCLUIDO", self._displacement_text())
            return

        name, duration, vx, vy, wz = self._segments[self._segment_index]
        self._segment_started = time.monotonic()
        self._set_status(
            name,
            f"duracao={duration:.2f} s; vx={vx:.2f}; vy={vy:.2f}; wz={wz:.2f}",
        )


def main(args: Sequence[str] = None) -> None:
    rclpy.init(args=args)
    node = MecanumGateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_zero()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
