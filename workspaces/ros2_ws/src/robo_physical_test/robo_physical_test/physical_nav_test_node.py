"""Gate fisico para ida/volta completa pelo Nav2.

O no nunca publica Twist. Ele verifica automaticamente a prontidao, envia
metas NavigateToPose e cancela a acao se a localizacao LiDAR, sensores,
firmware ou TF ficarem indisponiveis.
"""

import math
import time
from typing import Dict, Optional, Sequence

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Int16MultiArray, String, UInt16
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .core import Pose2D, offset_pose, pose_difference


ACTIVE_GOAL_STATES = {
    GoalStatus.STATUS_ACCEPTED,
    GoalStatus.STATUS_EXECUTING,
    GoalStatus.STATUS_CANCELING,
}

STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: "UNKNOWN",
    GoalStatus.STATUS_ACCEPTED: "ACCEPTED",
    GoalStatus.STATUS_EXECUTING: "EXECUTING",
    GoalStatus.STATUS_CANCELING: "CANCELING",
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
    GoalStatus.STATUS_CANCELED: "CANCELED",
    GoalStatus.STATUS_ABORTED: "ABORTED",
}


def _yaw_from_quaternion(quaternion) -> float:
    sin_yaw = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y
    )
    cos_yaw = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z
    )
    return math.atan2(sin_yaw, cos_yaw)


class PhysicalNavTest(Node):
    """Maquina de estados para ida e volta fisica com protecoes automaticas."""

    def __init__(self) -> None:
        super().__init__("physical_nav_test")

        self.declare_parameter("action_name", "/navigate_to_pose")
        self.declare_parameter("global_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("scan_topic", "/scan_front")
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("base_status_topic", "/base_status")
        self.declare_parameter("motor_pwm_topic", "/motor_pwm")
        self.declare_parameter(
            "lidar_odometry_valid_topic", "/lidar_odometry/valid"
        )
        self.declare_parameter("required_idle_base_status", 259)
        self.declare_parameter("required_runtime_status_mask", 258)
        self.declare_parameter("required_runtime_status_value", 258)
        self.declare_parameter("sensor_timeout_s", 0.80)
        self.declare_parameter("lidar_odometry_invalid_grace_s", 2.0)
        self.declare_parameter("base_timeout_s", 0.80)
        self.declare_parameter("tf_timeout_s", 0.80)
        self.declare_parameter("map_timeout_s", 5.0)
        self.declare_parameter("minimum_valid_scan_points", 20)
        self.declare_parameter("minimum_known_map_cells", 20)
        self.declare_parameter("arm_timeout_s", 60.0)
        self.declare_parameter("maximum_motion_after_arm_m", 0.03)
        self.declare_parameter("maximum_rotation_after_arm_rad", 0.05)
        self.declare_parameter("short_forward_m", 0.50)
        self.declare_parameter("short_left_m", 0.0)
        self.declare_parameter("short_yaw_offset_rad", 0.0)
        self.declare_parameter("full_forward_m", 5.0)
        self.declare_parameter("full_left_m", 0.0)
        self.declare_parameter("full_yaw_offset_rad", 0.0)
        self.declare_parameter("pause_at_target_s", 2.0)
        self.declare_parameter("short_goal_timeout_s", 90.0)
        self.declare_parameter("full_goal_timeout_s", 240.0)
        self.declare_parameter("require_short_before_full", True)
        self.declare_parameter("direct_start_without_arm", False)
        self.declare_parameter(
            "lifecycle_nodes",
            [
                "controller_server",
                "planner_server",
                "bt_navigator",
                "velocity_smoother",
                "collision_monitor",
            ],
        )
        self.declare_parameter(
            "forbidden_nodes", ["kinematic_simulator", "robo_gazebo_bridge"]
        )

        self._global_frame = str(self.get_parameter("global_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._required_idle_base_status = int(
            self.get_parameter("required_idle_base_status").value
        )
        self._runtime_status_mask = int(
            self.get_parameter("required_runtime_status_mask").value
        )
        self._runtime_status_value = int(
            self.get_parameter("required_runtime_status_value").value
        )
        self._sensor_timeout = self._positive("sensor_timeout_s")
        self._lidar_invalid_grace = self._positive(
            "lidar_odometry_invalid_grace_s"
        )
        self._base_timeout = self._positive("base_timeout_s")
        self._tf_timeout = self._positive("tf_timeout_s")
        self._map_timeout = self._positive("map_timeout_s")
        self._minimum_valid_scan_points = int(
            self.get_parameter("minimum_valid_scan_points").value
        )
        self._minimum_known_map_cells = int(
            self.get_parameter("minimum_known_map_cells").value
        )
        self._arm_timeout = self._positive("arm_timeout_s")
        self._max_arm_translation = self._nonnegative(
            "maximum_motion_after_arm_m"
        )
        self._max_arm_rotation = self._nonnegative(
            "maximum_rotation_after_arm_rad"
        )
        self._pause_s = self._nonnegative("pause_at_target_s")
        self._short_timeout = self._positive("short_goal_timeout_s")
        self._full_timeout = self._positive("full_goal_timeout_s")
        self._require_short = bool(
            self.get_parameter("require_short_before_full").value
        )
        self._direct_start = bool(
            self.get_parameter("direct_start_without_arm").value
        )
        self._lifecycle_names = [
            str(value)
            for value in self.get_parameter("lifecycle_nodes").value
        ]
        self._forbidden_names = {
            str(value)
            for value in self.get_parameter("forbidden_nodes").value
        }
        if self._minimum_valid_scan_points < 1:
            raise ValueError("minimum_valid_scan_points deve ser positivo")
        if self._minimum_known_map_cells < 1:
            raise ValueError("minimum_known_map_cells deve ser positivo")

        self._tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._action_client = ActionClient(
            self,
            NavigateToPose,
            str(self.get_parameter("action_name").value),
        )

        self.create_subscription(
            Odometry,
            str(self.get_parameter("odom_topic").value),
            self._on_odom,
            20,
        )
        self.create_subscription(
            LaserScan,
            str(self.get_parameter("scan_topic").value),
            self._on_scan,
            10,
        )
        self.create_subscription(
            OccupancyGrid,
            str(self.get_parameter("map_topic").value),
            self._on_map,
            10,
        )
        self.create_subscription(
            UInt16,
            str(self.get_parameter("base_status_topic").value),
            self._on_base_status,
            10,
        )
        self.create_subscription(
            Int16MultiArray,
            str(self.get_parameter("motor_pwm_topic").value),
            self._on_motor_pwm,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter("lidar_odometry_valid_topic").value),
            self._on_lidar_odometry_valid,
            10,
        )
        action_status_qos = QoSProfile(depth=10)
        action_status_qos.reliability = ReliabilityPolicy.RELIABLE
        action_status_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(
            GoalStatusArray,
            "/navigate_to_pose/_action/status",
            self._on_action_status,
            action_status_qos,
        )

        status_qos = QoSProfile(depth=1)
        status_qos.reliability = ReliabilityPolicy.RELIABLE
        status_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._status_publisher = self.create_publisher(
            String, "/physical_nav/state", status_qos
        )

        self.create_service(Trigger, "/physical_nav/preflight", self._preflight)
        self.create_service(Trigger, "/physical_nav/arm", self._arm)
        self.create_service(
            Trigger, "/physical_nav/start_short", self._start_short
        )
        self.create_service(Trigger, "/physical_nav/start", self._start_full)
        self.create_service(
            Trigger, "/physical_nav/start_full", self._start_full
        )
        self.create_service(Trigger, "/physical_nav/cancel", self._cancel)
        self.create_service(Trigger, "/physical_nav/status", self._status)

        self._lifecycle_clients = {
            name: self.create_client(GetState, f"/{name}/get_state")
            for name in self._lifecycle_names
        }
        self._lifecycle_states: Dict[str, str] = {}
        self._lifecycle_pending = {name: False for name in self._lifecycle_names}

        self._last_odom_wall: Optional[float] = None
        self._last_scan_wall: Optional[float] = None
        self._last_map_wall: Optional[float] = None
        self._last_base_wall: Optional[float] = None
        self._last_pwm_wall: Optional[float] = None
        self._last_lidar_odom_wall: Optional[float] = None
        self._last_lidar_odom_valid_wall: Optional[float] = None
        self._lidar_odom_valid = False
        self._last_base_status: Optional[int] = None
        self._last_motor_pwm = None
        self._last_scan_valid = 0
        self._last_map_known = 0
        self._active_action_statuses = set()

        self._armed_origin: Optional[Pose2D] = None
        self._arm_deadline: Optional[float] = None
        self._short_passed = False
        self._running = False
        self._sequence_kind: Optional[str] = None
        self._phase: Optional[str] = None
        self._origin: Optional[Pose2D] = None
        self._target: Optional[Pose2D] = None
        self._goal_handle = None
        self._goal_send_future = None
        self._result_future = None
        self._goal_deadline: Optional[float] = None
        self._pause_deadline: Optional[float] = None
        self._cancel_reason: Optional[str] = None
        self._distance_remaining: Optional[float] = None
        self._route_id = 0
        self._state = "AGUARDANDO"
        self._detail = "Pronto para iniciar diretamente o percurso completo."

        self.create_timer(1.0, self._poll_lifecycle)
        self.create_timer(0.10, self._watchdog)
        self.create_timer(1.0, self._publish_status)
        self._publish_status()
        self.get_logger().info(
            "Teste Nav2 fisico pronto e PARADO. /physical_nav/start "
            "verifica, registra a origem e inicia ida e volta."
        )

    def _nonnegative(self, name: str) -> float:
        value = float(self.get_parameter(name).value)
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(f"{name} deve ser finito e nao negativo")
        return value

    def _positive(self, name: str) -> float:
        value = self._nonnegative(name)
        if value == 0.0:
            raise ValueError(f"{name} deve ser positivo")
        return value

    def _on_odom(self, _message: Odometry) -> None:
        self._last_odom_wall = time.monotonic()

    def _on_scan(self, message: LaserScan) -> None:
        self._last_scan_wall = time.monotonic()
        self._last_scan_valid = sum(
            1
            for value in message.ranges
            if math.isfinite(value)
            and float(message.range_min) <= value <= float(message.range_max)
        )

    def _on_map(self, message: OccupancyGrid) -> None:
        self._last_map_wall = time.monotonic()
        self._last_map_known = sum(1 for value in message.data if value >= 0)

    def _on_base_status(self, message: UInt16) -> None:
        self._last_base_wall = time.monotonic()
        self._last_base_status = int(message.data)

    def _on_motor_pwm(self, message: Int16MultiArray) -> None:
        self._last_pwm_wall = time.monotonic()
        self._last_motor_pwm = [int(value) for value in message.data]

    def _on_lidar_odometry_valid(self, message: Bool) -> None:
        self._last_lidar_odom_wall = time.monotonic()
        self._lidar_odom_valid = bool(message.data)
        if self._lidar_odom_valid:
            self._last_lidar_odom_valid_wall = self._last_lidar_odom_wall

    def _on_action_status(self, message: GoalStatusArray) -> None:
        self._active_action_statuses = {
            int(item.status)
            for item in message.status_list
            if int(item.status) in ACTIVE_GOAL_STATES
        }

    def _poll_lifecycle(self) -> None:
        for name, client in self._lifecycle_clients.items():
            if self._lifecycle_pending[name] or not client.service_is_ready():
                continue
            self._lifecycle_pending[name] = True
            future = client.call_async(GetState.Request())
            future.add_done_callback(
                lambda result, node_name=name: self._lifecycle_result(
                    node_name, result
                )
            )

    def _lifecycle_result(self, name: str, future) -> None:
        self._lifecycle_pending[name] = False
        try:
            self._lifecycle_states[name] = str(
                future.result().current_state.label
            ).lower()
        except Exception:
            self._lifecycle_states[name] = "indisponivel"

    def _lookup_global_pose(self) -> tuple[Optional[Pose2D], str]:
        try:
            transform = self._tf_buffer.lookup_transform(
                self._global_frame,
                self._base_frame,
                Time(),
                timeout=Duration(seconds=0.05),
            )
        except TransformException as error:
            return None, f"TF {self._global_frame}->{self._base_frame}: {error}"

        stamp = transform.header.stamp
        stamp_seconds = float(stamp.sec) + float(stamp.nanosec) / 1e9
        now_seconds = self.get_clock().now().nanoseconds / 1e9
        if stamp_seconds > 0.0 and now_seconds - stamp_seconds > self._tf_timeout:
            return None, (
                f"TF {self._global_frame}->{self._base_frame} atrasado "
                f"({now_seconds - stamp_seconds:.3f}s)"
            )
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        pose = Pose2D(
            float(translation.x),
            float(translation.y),
            _yaw_from_quaternion(rotation),
        )
        if not all(math.isfinite(value) for value in (pose.x, pose.y, pose.yaw)):
            return None, "TF global contem valor nao finito"
        return pose, "TF global recente"

    def _node_names(self) -> set[str]:
        return {
            name.lstrip("/")
            for name, _namespace in self.get_node_names_and_namespaces()
        }

    def _endpoint_nodes(self, topic: str, publishers: bool) -> set[str]:
        getter = (
            self.get_publishers_info_by_topic
            if publishers
            else self.get_subscriptions_info_by_topic
        )
        return {endpoint.node_name.lstrip("/") for endpoint in getter(topic)}

    def _preflight_reasons(self, require_stationary: bool = True) -> list[str]:
        now = time.monotonic()
        reasons = []

        if self._last_scan_wall is None:
            reasons.append("/scan_front ausente")
        elif now - self._last_scan_wall > self._sensor_timeout:
            reasons.append("/scan_front atrasado")
        elif self._last_scan_valid < self._minimum_valid_scan_points:
            reasons.append(
                f"scan com apenas {self._last_scan_valid} pontos validos"
            )

        if self._last_odom_wall is None:
            reasons.append("/odom ausente")
        elif now - self._last_odom_wall > self._sensor_timeout:
            reasons.append("/odom atrasado")

        if self._last_lidar_odom_wall is None:
            reasons.append("/lidar_odometry/valid ausente")
        elif now - self._last_lidar_odom_wall > self._sensor_timeout:
            reasons.append("/lidar_odometry/valid atrasado")
        elif not self._lidar_odom_valid:
            reasons.append("scan matching do LiDAR ainda nao esta travado")

        if self._last_map_wall is None:
            reasons.append("/map ausente")
        elif now - self._last_map_wall > self._map_timeout:
            reasons.append("/map atrasado")
        elif self._last_map_known < self._minimum_known_map_cells:
            reasons.append(
                f"mapa com apenas {self._last_map_known} celulas conhecidas"
            )

        if self._last_base_wall is None:
            reasons.append("/base_status ausente")
        elif now - self._last_base_wall > self._base_timeout:
            reasons.append("/base_status atrasado")
        elif self._last_base_status != self._required_idle_base_status:
            reasons.append(
                f"firmware={self._last_base_status}; esperado="
                f"{self._required_idle_base_status}"
            )

        if require_stationary:
            if self._last_pwm_wall is None:
                reasons.append("/motor_pwm ausente")
            elif now - self._last_pwm_wall > self._base_timeout:
                reasons.append("/motor_pwm atrasado")
            elif self._last_motor_pwm is None or len(self._last_motor_pwm) != 4:
                reasons.append("/motor_pwm invalido")
            elif any(value != 0 for value in self._last_motor_pwm):
                reasons.append(f"motores nao parados: PWM={self._last_motor_pwm}")

        for name in self._lifecycle_names:
            state = self._lifecycle_states.get(name, "sem resposta")
            if state != "active":
                reasons.append(f"{name}={state}")

        if not self._action_client.server_is_ready():
            reasons.append("/navigate_to_pose indisponivel")

        pose, tf_detail = self._lookup_global_pose()
        if pose is None:
            reasons.append(tf_detail)

        nodes = self._node_names()
        forbidden = sorted(nodes.intersection(self._forbidden_names))
        if forbidden:
            reasons.append(f"simulacao ativa: {forbidden}")

        if self._endpoint_nodes("/clock", publishers=True):
            reasons.append("/clock possui publicador; esperado tempo real")

        cmd_publishers = self._endpoint_nodes("/cmd_vel", publishers=True)
        if cmd_publishers != {"collision_monitor"}:
            reasons.append(
                f"publicadores /cmd_vel={sorted(cmd_publishers)}; "
                "esperado apenas collision_monitor"
            )
        cmd_subscribers = self._endpoint_nodes("/cmd_vel", publishers=False)
        if "base_bridge" not in cmd_subscribers:
            reasons.append("base_bridge nao assina /cmd_vel")
        if "odometry_node" not in cmd_subscribers:
            reasons.append("odometry_node nao assina /cmd_vel")

        nav_publishers = self._endpoint_nodes("/cmd_vel_nav", publishers=True)
        if "controller_server" not in nav_publishers:
            reasons.append("controller_server nao publica /cmd_vel_nav")

        if require_stationary and self._active_action_statuses:
            active = [
                STATUS_NAMES.get(value, str(value))
                for value in sorted(self._active_action_statuses)
            ]
            reasons.append(f"ja existe meta Nav2 ativa: {active}")

        return reasons

    def _preflight(self, _request, response):
        reasons = self._preflight_reasons(require_stationary=True)
        response.success = not reasons
        if reasons:
            response.message = "REPROVADO: " + " | ".join(reasons)
        else:
            response.message = (
                "APROVADO: firmware 259, motores parados, LiDAR/odom/TF "
                "recentes, Nav2 ativo e cadeia /cmd_vel exclusiva"
            )
        return response

    def _arm(self, _request, response):
        if self._running:
            response.success = False
            response.message = f"Recusado: sequencia ativa ({self._state})"
            return response
        reasons = self._preflight_reasons(require_stationary=True)
        if reasons:
            response.success = False
            response.message = "ARM recusado: " + " | ".join(reasons)
            return response
        pose, detail = self._lookup_global_pose()
        if pose is None:
            response.success = False
            response.message = f"ARM recusado: {detail}"
            return response
        self._armed_origin = pose
        self._arm_deadline = time.monotonic() + self._arm_timeout
        self._set_status(
            "ARMADO",
            f"origem {self._format_pose(pose)}; expira em "
            f"{self._arm_timeout:.0f}s",
        )
        response.success = True
        response.message = (
            f"ARMADO sem movimento; origem({self._format_pose(pose)}). "
            "Use start_short ou start dentro do prazo."
        )
        return response

    def _start_short(self, _request, response):
        return self._start_sequence("CURTO", response)

    def _start_full(self, _request, response):
        return self._start_sequence("COMPLETO", response)

    def _start_sequence(self, kind: str, response):
        if self._running:
            response.success = False
            response.message = f"Sequencia ja ativa: {self._state}"
            return response
        if kind == "COMPLETO" and self._require_short and not self._short_passed:
            response.success = False
            response.message = (
                "Teste completo bloqueado: conclua start_short nesta sessao"
            )
            return response
        if (
            kind == "COMPLETO"
            and self._direct_start
            and self._armed_origin is None
        ):
            reasons = self._preflight_reasons(require_stationary=True)
            if reasons:
                response.success = False
                response.message = (
                    "Inicio automatico recusado: " + " | ".join(reasons)
                )
                return response
            pose, detail = self._lookup_global_pose()
            if pose is None:
                response.success = False
                response.message = f"Inicio automatico recusado: {detail}"
                return response
            self._armed_origin = pose
            self._arm_deadline = time.monotonic() + self._arm_timeout
        if self._armed_origin is None or self._arm_deadline is None:
            response.success = False
            response.message = "Recusado: execute /physical_nav/arm primeiro"
            return response
        if time.monotonic() > self._arm_deadline:
            self._disarm()
            response.success = False
            response.message = "Recusado: ARM expirou; arme novamente"
            return response
        reasons = self._preflight_reasons(require_stationary=True)
        if reasons:
            response.success = False
            response.message = "Inicio recusado: " + " | ".join(reasons)
            return response
        current, detail = self._lookup_global_pose()
        if current is None:
            response.success = False
            response.message = f"Inicio recusado: {detail}"
            return response
        translation, rotation = pose_difference(self._armed_origin, current)
        if (
            translation > self._max_arm_translation
            or rotation > self._max_arm_rotation
        ):
            self._disarm()
            response.success = False
            response.message = (
                "Inicio recusado: robo mudou apos ARM "
                f"({translation:.3f}m/{rotation:.3f}rad); arme novamente"
            )
            return response

        if kind == "CURTO":
            forward = float(self.get_parameter("short_forward_m").value)
            left = float(self.get_parameter("short_left_m").value)
            yaw = float(self.get_parameter("short_yaw_offset_rad").value)
            timeout = self._short_timeout
        else:
            forward = float(self.get_parameter("full_forward_m").value)
            left = float(self.get_parameter("full_left_m").value)
            yaw = float(self.get_parameter("full_yaw_offset_rad").value)
            timeout = self._full_timeout

        self._origin = self._armed_origin
        self._target = offset_pose(self._origin, forward, left, yaw)
        self._disarm()
        self._sequence_kind = kind
        self._running = True
        self._cancel_reason = None
        self._distance_remaining = None
        self._route_id += 1
        if not self._send_goal("IDA", self._target, timeout, self._route_id):
            response.success = False
            response.message = self._detail
            return response
        response.success = True
        response.message = (
            f"{kind} iniciado; origem({self._format_pose(self._origin)}); "
            f"alvo({self._format_pose(self._target)}); retorno automatico"
        )
        return response

    def _cancel(self, _request, response):
        self._disarm()
        if not self._running:
            response.success = True
            response.message = f"Nenhuma meta ativa; estado={self._state}"
            return response
        self._request_cancel("cancelamento solicitado pelo operador")
        response.success = True
        response.message = "Cancelamento solicitado ao Nav2"
        return response

    def _status(self, _request, response):
        distance = (
            "desconhecida"
            if self._distance_remaining is None
            else f"{self._distance_remaining:.3f} m"
        )
        response.success = True
        response.message = (
            f"estado={self._state}; detalhe={self._detail}; "
            f"curto_aprovado={self._short_passed}; "
            f"distancia_restante={distance}"
        )
        return response

    @staticmethod
    def _format_pose(pose: Pose2D) -> str:
        return f"x={pose.x:.3f}, y={pose.y:.3f}, yaw={pose.yaw:.3f}"

    def _goal_message(self, pose: Pose2D) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.header.frame_id = self._global_frame
        goal.pose.pose.position.x = pose.x
        goal.pose.pose.position.y = pose.y
        goal.pose.pose.orientation.z = math.sin(pose.yaw * 0.5)
        goal.pose.pose.orientation.w = math.cos(pose.yaw * 0.5)
        goal.behavior_tree = ""
        return goal

    def _send_goal(
        self, phase: str, pose: Pose2D, timeout: float, route_id: int
    ) -> bool:
        self._phase = phase
        self._goal_handle = None
        self._goal_deadline = None
        self._set_status(
            f"ENVIANDO_{phase}_{self._sequence_kind}", self._format_pose(pose)
        )
        try:
            self._goal_send_future = self._action_client.send_goal_async(
                self._goal_message(pose), feedback_callback=self._on_feedback
            )
            self._goal_send_future.add_done_callback(
                lambda future: self._on_goal_response(
                    future, phase, timeout, route_id
                )
            )
            return True
        except Exception as error:
            self._finish_failure(f"Excecao ao enviar {phase}: {error}")
            return False

    def _on_feedback(self, feedback_message) -> None:
        try:
            self._distance_remaining = float(
                feedback_message.feedback.distance_remaining
            )
        except (AttributeError, TypeError, ValueError):
            self._distance_remaining = None

    def _on_goal_response(
        self, future, phase: str, timeout: float, route_id: int
    ) -> None:
        if route_id != self._route_id or not self._running:
            return
        self._goal_send_future = None
        try:
            handle = future.result()
        except Exception as error:
            self._finish_failure(f"Falha na resposta de {phase}: {error}")
            return
        if handle is None or not handle.accepted:
            self._finish_failure(f"Meta {phase} rejeitada")
            return
        self._goal_handle = handle
        self._goal_deadline = time.monotonic() + timeout
        self._set_status(
            f"{phase}_{self._sequence_kind}",
            f"Meta aceita; timeout={timeout:.0f}s",
        )
        self._result_future = handle.get_result_async()
        self._result_future.add_done_callback(
            lambda result: self._on_goal_result(result, phase, route_id)
        )
        if self._cancel_reason is not None:
            self._cancel_active_goal()

    def _on_goal_result(self, future, phase: str, route_id: int) -> None:
        if route_id != self._route_id:
            return
        try:
            wrapped = future.result()
            status = int(wrapped.status)
            result = wrapped.result
        except Exception as error:
            self._finish_failure(f"Falha ao receber resultado de {phase}: {error}")
            return

        self._goal_handle = None
        self._result_future = None
        self._goal_deadline = None
        status_name = STATUS_NAMES.get(status, str(status))

        if self._cancel_reason is not None:
            reason = self._cancel_reason
            if reason.startswith("seguranca") or reason.startswith("timeout"):
                self._finish_failure(
                    f"{reason}; resultado da acao={status_name}"
                )
            else:
                self._finish_canceled(
                    f"{reason}; resultado da acao={status_name}"
                )
            return

        if status != GoalStatus.STATUS_SUCCEEDED:
            self._finish_failure(
                f"{phase} terminou {status_name}; "
                f"error_code={getattr(result, 'error_code', '-')}; "
                f"error_msg={getattr(result, 'error_msg', '')}"
            )
            return

        if phase == "IDA":
            self._pause_deadline = time.monotonic() + self._pause_s
            self._set_status(
                f"PAUSA_{self._sequence_kind}",
                f"IDA SUCCEEDED; retorno em {self._pause_s:.1f}s",
            )
            return

        completed_kind = self._sequence_kind
        self._running = False
        self._phase = None
        self._distance_remaining = 0.0
        if completed_kind == "CURTO":
            self._short_passed = True
            self._set_status(
                "CURTO_CONCLUIDO",
                "IDA/RETORNO de 0,50m SUCCEEDED; teste completo liberado",
            )
        else:
            self._set_status(
                "CONCLUIDO",
                "IDA/RETORNO de 5,00m SUCCEEDED",
            )
        self._sequence_kind = None

    def _runtime_reasons(self) -> list[str]:
        now = time.monotonic()
        reasons = []
        for label, stamp, timeout in (
            ("/scan_front", self._last_scan_wall, self._sensor_timeout),
            ("/odom", self._last_odom_wall, self._sensor_timeout),
            (
                "/lidar_odometry/valid",
                self._last_lidar_odom_wall,
                self._sensor_timeout,
            ),
            ("/base_status", self._last_base_wall, self._base_timeout),
            ("/map", self._last_map_wall, self._map_timeout),
        ):
            if stamp is None or now - stamp > timeout:
                reasons.append(f"{label} ausente ou atrasado")
        if self._last_scan_valid < self._minimum_valid_scan_points:
            reasons.append("scan sem pontos validos suficientes")
        if not self._lidar_odom_valid:
            invalid_age = (
                math.inf
                if self._last_lidar_odom_valid_wall is None
                else now - self._last_lidar_odom_valid_wall
            )
            if invalid_age > self._lidar_invalid_grace:
                reasons.append(
                    "scan matching do LiDAR perdeu o alinhamento por "
                    f"{invalid_age:.2f}s"
                )
        if (
            self._last_base_status is None
            or (
                self._last_base_status & self._runtime_status_mask
            ) != self._runtime_status_value
        ):
            reasons.append(
                f"firmware/LiDAR invalido: status={self._last_base_status}"
            )
        pose, detail = self._lookup_global_pose()
        if pose is None:
            reasons.append(detail)
        return reasons

    def _watchdog(self) -> None:
        if self._arm_deadline is not None and time.monotonic() > self._arm_deadline:
            self._disarm()
            if not self._running:
                self._set_status("AGUARDANDO", "ARM expirou; execute novamente")

        if not self._running:
            return
        reasons = self._runtime_reasons()
        if reasons:
            self._request_cancel("seguranca: " + " | ".join(reasons))
            return
        now = time.monotonic()
        if self._goal_deadline is not None and now >= self._goal_deadline:
            self._request_cancel(f"timeout: fase {self._phase}")
            return
        if self._pause_deadline is not None and now >= self._pause_deadline:
            self._pause_deadline = None
            if self._origin is None:
                self._finish_failure("Origem perdida antes do retorno")
                return
            timeout = (
                self._short_timeout
                if self._sequence_kind == "CURTO"
                else self._full_timeout
            )
            self._send_goal("RETORNO", self._origin, timeout, self._route_id)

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
            self._finish_canceled(reason)

    def _cancel_active_goal(self) -> None:
        if self._goal_handle is None:
            return
        try:
            self._goal_handle.cancel_goal_async()
        except Exception as error:
            self._finish_failure(f"Falha ao cancelar meta: {error}")

    def _finish_failure(self, detail: str) -> None:
        self._clear_run()
        self._set_status("FALHA", detail, "error")

    def _finish_canceled(self, detail: str) -> None:
        self._clear_run()
        self._set_status("CANCELADO", detail, "warning")

    def _clear_run(self) -> None:
        self._running = False
        self._phase = None
        self._sequence_kind = None
        self._goal_deadline = None
        self._pause_deadline = None
        self._goal_send_future = None
        self._result_future = None
        self._goal_handle = None

    def _disarm(self) -> None:
        self._armed_origin = None
        self._arm_deadline = None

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
        text = f"NAV2 FISICO: {state}: {detail}"
        if severity == "error":
            self.get_logger().error(text)
        elif severity == "warning":
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)


def main(args: Sequence[str] = None) -> None:
    rclpy.init(args=args)
    node = PhysicalNavTest()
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
