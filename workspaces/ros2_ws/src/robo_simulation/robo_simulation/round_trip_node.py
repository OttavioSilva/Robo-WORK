"""Executa uma ida e volta controlada usando duas metas NavigateToPose."""

import math
import time
from typing import Sequence

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from robo_simulation.core import Pose2D, offset_pose


STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: "UNKNOWN",
    GoalStatus.STATUS_ACCEPTED: "ACCEPTED",
    GoalStatus.STATUS_EXECUTING: "EXECUTING",
    GoalStatus.STATUS_CANCELING: "CANCELING",
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
    GoalStatus.STATUS_CANCELED: "CANCELED",
    GoalStatus.STATUS_ABORTED: "ABORTED",
}


def _yaw_from_odometry(message: Odometry) -> float:
    orientation = message.pose.pose.orientation
    sin_yaw = 2.0 * (
        orientation.w * orientation.z + orientation.x * orientation.y
    )
    cos_yaw = 1.0 - 2.0 * (
        orientation.y * orientation.y + orientation.z * orientation.z
    )
    return math.atan2(sin_yaw, cos_yaw)


class RoundTripNode(Node):
    """Maquina de estados acionada por servico, sem publicar cmd_vel."""

    def __init__(self) -> None:
        super().__init__("round_trip_test")

        self.declare_parameter("action_name", "/navigate_to_pose")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("scan_topic", "/scan_front")
        self.declare_parameter("global_frame", "odom")
        self.declare_parameter("target_forward_m", 5.0)
        self.declare_parameter("target_left_m", 0.0)
        self.declare_parameter("target_yaw_offset_rad", 0.0)
        self.declare_parameter("pause_at_target_s", 2.0)
        self.declare_parameter("goal_timeout_s", 180.0)
        self.declare_parameter("sensor_timeout_s", 1.0)

        self._pause_s = self._nonnegative_parameter("pause_at_target_s")
        self._goal_timeout_s = self._positive_parameter("goal_timeout_s")
        self._sensor_timeout_s = self._positive_parameter(
            "sensor_timeout_s"
        )

        action_name = str(self.get_parameter("action_name").value)
        odom_topic = str(self.get_parameter("odom_topic").value)
        scan_topic = str(self.get_parameter("scan_topic").value)

        self._action_client = ActionClient(
            self, NavigateToPose, action_name
        )
        self.create_subscription(Odometry, odom_topic, self._on_odom, 20)
        self.create_subscription(LaserScan, scan_topic, self._on_scan, 10)

        status_qos = QoSProfile(depth=1)
        status_qos.reliability = ReliabilityPolicy.RELIABLE
        status_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._status_publisher = self.create_publisher(
            String, "/round_trip/state", status_qos
        )
        self.create_service(Trigger, "/round_trip/start", self._on_start)
        self.create_service(Trigger, "/round_trip/cancel", self._on_cancel)
        self.create_service(Trigger, "/round_trip/status", self._on_status)
        self.create_timer(0.10, self._watchdog)

        self._latest_pose = None
        self._last_odom_wall = None
        self._last_scan_wall = None
        self._origin = None
        self._target = None
        self._running = False
        self._route_id = 0
        self._phase = None
        self._state = "AGUARDANDO"
        self._detail = "Pronto para registrar a origem."
        self._goal_handle = None
        self._goal_send_future = None
        self._result_future = None
        self._goal_deadline = None
        self._pause_deadline = None
        self._cancel_reason = None
        self._distance_remaining = None
        self._publish_status()

        self.get_logger().info(
            "IDA E VOLTA pronta: o servico /round_trip/start registra a "
            "origem e usa somente /navigate_to_pose"
        )

    def _nonnegative_parameter(self, name: str) -> float:
        value = float(self.get_parameter(name).value)
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(f"{name} deve ser finito e nao negativo")
        return value

    def _positive_parameter(self, name: str) -> float:
        value = self._nonnegative_parameter(name)
        if value == 0.0:
            raise ValueError(f"{name} deve ser positivo")
        return value

    def _on_odom(self, message: Odometry) -> None:
        self._latest_pose = Pose2D(
            float(message.pose.pose.position.x),
            float(message.pose.pose.position.y),
            _yaw_from_odometry(message),
        )
        self._last_odom_wall = time.monotonic()

    def _on_scan(self, _message: LaserScan) -> None:
        self._last_scan_wall = time.monotonic()

    def _sensors_are_fresh(self) -> tuple[bool, str]:
        now = time.monotonic()
        if self._last_odom_wall is None or self._latest_pose is None:
            return False, "/odom ainda nao foi recebido"
        if now - self._last_odom_wall > self._sensor_timeout_s:
            return False, "/odom esta atrasado"
        if self._last_scan_wall is None:
            return False, "/scan_front ainda nao foi recebido"
        if now - self._last_scan_wall > self._sensor_timeout_s:
            return False, "/scan_front esta atrasado"
        return True, "sensores recentes"

    @staticmethod
    def _format_pose(pose: Pose2D) -> str:
        return f"x={pose.x:.3f}, y={pose.y:.3f}, yaw={pose.yaw:.3f}"

    def _publish_status(self) -> None:
        message = String()
        message.data = f"{self._state} | {self._detail}"
        self._status_publisher.publish(message)

    def _set_status(
        self, state: str, detail: str, severity: str = "info"
    ) -> None:
        self._state = state
        self._detail = detail
        self._publish_status()
        logger = self.get_logger()
        if severity == "error":
            logger.error(f"IDA E VOLTA: {state}: {detail}")
        elif severity == "warning":
            logger.warning(f"IDA E VOLTA: {state}: {detail}")
        else:
            logger.info(f"IDA E VOLTA: {state}: {detail}")

    def _on_start(self, _request, response):
        if self._running:
            response.success = False
            response.message = f"Sequencia ja ativa: {self._state}"
            return response

        sensors_ok, reason = self._sensors_are_fresh()
        if not sensors_ok:
            response.success = False
            response.message = f"Inicio recusado: {reason}"
            return response
        if not self._action_client.server_is_ready():
            response.success = False
            response.message = (
                "Inicio recusado: /navigate_to_pose ainda nao esta ativo"
            )
            return response

        self._origin = self._latest_pose
        self._target = offset_pose(
            self._origin,
            float(self.get_parameter("target_forward_m").value),
            float(self.get_parameter("target_left_m").value),
            float(self.get_parameter("target_yaw_offset_rad").value),
        )
        self._route_id += 1
        self._running = True
        self._cancel_reason = None
        self._distance_remaining = None
        if not self._send_goal("IDA", self._target, self._route_id):
            response.success = False
            response.message = self._detail
            return response

        response.success = True
        response.message = (
            f"Sequencia {self._route_id} iniciada; "
            f"origem({self._format_pose(self._origin)}); "
            f"alvo({self._format_pose(self._target)})"
        )
        return response

    def _on_cancel(self, _request, response):
        if not self._running:
            response.success = False
            response.message = f"Nenhuma sequencia ativa; estado={self._state}"
            return response

        self._request_cancel("cancelamento solicitado pelo operador")
        response.success = True
        response.message = "Cancelamento solicitado; aguarde o estado CANCELADO"
        return response

    def _on_status(self, _request, response):
        response.success = True
        distance = (
            "desconhecida"
            if self._distance_remaining is None
            else f"{self._distance_remaining:.3f} m"
        )
        response.message = (
            f"estado={self._state}; detalhe={self._detail}; "
            f"distancia_restante={distance}"
        )
        return response

    def _goal_message(self, pose: Pose2D) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.header.frame_id = str(
            self.get_parameter("global_frame").value
        )
        goal.pose.pose.position.x = pose.x
        goal.pose.pose.position.y = pose.y
        goal.pose.pose.orientation.z = math.sin(pose.yaw * 0.5)
        goal.pose.pose.orientation.w = math.cos(pose.yaw * 0.5)
        goal.behavior_tree = ""
        return goal

    def _send_goal(
        self, phase: str, pose: Pose2D, route_id: int
    ) -> bool:
        self._phase = phase
        self._goal_handle = None
        self._goal_deadline = None
        self._set_status(
            f"ENVIANDO_{phase}", self._format_pose(pose)
        )
        try:
            self._goal_send_future = self._action_client.send_goal_async(
                self._goal_message(pose),
                feedback_callback=self._on_feedback,
            )
            self._goal_send_future.add_done_callback(
                lambda future: self._on_goal_response(
                    future, phase, route_id
                )
            )
            return True
        except Exception as error:  # pragma: no cover - protecao ROS
            self._finish_failure(
                f"Excecao ao enviar {phase.lower()}: {error}"
            )
            return False

    def _on_feedback(self, feedback_message) -> None:
        try:
            self._distance_remaining = float(
                feedback_message.feedback.distance_remaining
            )
        except (AttributeError, TypeError, ValueError):
            self._distance_remaining = None

    def _on_goal_response(self, future, phase: str, route_id: int) -> None:
        if route_id != self._route_id or not self._running:
            return
        self._goal_send_future = None
        try:
            goal_handle = future.result()
        except Exception as error:  # pragma: no cover - protecao ROS
            self._finish_failure(
                f"Falha ao obter resposta da meta {phase.lower()}: {error}"
            )
            return
        if goal_handle is None or not goal_handle.accepted:
            self._finish_failure(f"Meta de {phase.lower()} foi rejeitada")
            return

        self._goal_handle = goal_handle
        self._goal_deadline = time.monotonic() + self._goal_timeout_s
        self._set_status(
            phase,
            f"Meta aceita; timeout={self._goal_timeout_s:.1f} s",
        )
        self._result_future = goal_handle.get_result_async()
        self._result_future.add_done_callback(
            lambda result_future: self._on_goal_result(
                result_future, phase, route_id
            )
        )
        if self._cancel_reason is not None:
            self._cancel_active_goal()

    def _on_goal_result(self, future, phase: str, route_id: int) -> None:
        if route_id != self._route_id:
            return
        try:
            wrapped_result = future.result()
            status = int(wrapped_result.status)
            result = wrapped_result.result
        except Exception as error:  # pragma: no cover - protecao ROS
            self._finish_failure(
                f"Falha ao receber resultado de {phase.lower()}: {error}"
            )
            return

        self._goal_handle = None
        self._result_future = None
        self._goal_deadline = None
        status_name = STATUS_NAMES.get(status, str(status))

        if self._cancel_reason is not None:
            reason = self._cancel_reason
            if reason.startswith("timeout") or reason.startswith("seguranca"):
                self._finish_failure(
                    f"{reason}; resultado da acao={status_name}"
                )
            else:
                self._finish_canceled(
                    f"{reason}; resultado da acao={status_name}"
                )
            return

        if status != GoalStatus.STATUS_SUCCEEDED:
            error_code = getattr(result, "error_code", "indisponivel")
            error_message = getattr(result, "error_msg", "")
            self._finish_failure(
                f"{phase} terminou {status_name}; "
                f"error_code={error_code}; error_msg={error_message}"
            )
            return

        if phase == "IDA":
            self._pause_deadline = time.monotonic() + self._pause_s
            self._set_status(
                "PAUSA_NO_ALVO",
                f"IDA SUCCEEDED; retorno em {self._pause_s:.1f} s",
            )
            return

        self._running = False
        self._phase = None
        self._distance_remaining = 0.0
        self._set_status(
            "CONCLUIDO", "IDA SUCCEEDED e RETORNO SUCCEEDED"
        )

    def _request_cancel(self, reason: str) -> None:
        if self._cancel_reason is not None:
            return
        self._cancel_reason = reason
        self._pause_deadline = None
        self._goal_deadline = None
        if self._goal_handle is not None:
            self._set_status("CANCELANDO", reason, "warning")
            self._cancel_active_goal()
        elif self._goal_send_future is not None:
            self._set_status(
                "CANCELAMENTO_PENDENTE",
                f"{reason}; aguardando aceite da meta",
                "warning",
            )
        else:
            if reason.startswith("timeout") or reason.startswith("seguranca"):
                self._finish_failure(reason)
            else:
                self._finish_canceled(reason)

    def _cancel_active_goal(self) -> None:
        if self._goal_handle is None:
            return
        try:
            self._goal_handle.cancel_goal_async()
        except Exception as error:  # pragma: no cover - protecao ROS
            self._finish_failure(f"Falha ao cancelar meta: {error}")

    def _finish_failure(self, detail: str) -> None:
        self._running = False
        self._phase = None
        self._goal_deadline = None
        self._pause_deadline = None
        self._goal_send_future = None
        self._result_future = None
        self._goal_handle = None
        self._set_status("FALHA", detail, "error")

    def _finish_canceled(self, detail: str) -> None:
        self._running = False
        self._phase = None
        self._goal_deadline = None
        self._pause_deadline = None
        self._goal_send_future = None
        self._result_future = None
        self._goal_handle = None
        self._set_status("CANCELADO", detail, "warning")

    def _watchdog(self) -> None:
        if not self._running:
            return
        sensors_ok, reason = self._sensors_are_fresh()
        if not sensors_ok:
            self._request_cancel(f"seguranca: {reason}")
            return

        now = time.monotonic()
        if self._goal_deadline is not None and now >= self._goal_deadline:
            self._request_cancel(
                f"timeout: {self._phase} excedeu {self._goal_timeout_s:.1f} s"
            )
            return
        if self._pause_deadline is not None and now >= self._pause_deadline:
            self._pause_deadline = None
            if self._origin is None:
                self._finish_failure("Origem nao esta disponivel para retorno")
                return
            self._send_goal("RETORNO", self._origin, self._route_id)


def main(args: Sequence[str] = None) -> None:
    rclpy.init(args=args)
    node = RoundTripNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node._running and node._goal_handle is not None:
            node._cancel_active_goal()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
