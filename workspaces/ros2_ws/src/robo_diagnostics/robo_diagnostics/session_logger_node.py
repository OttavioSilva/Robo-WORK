"""Reune logs e telemetria de uma sessao de teste em um unico diretorio."""

import csv
import math
import os
import platform
import shutil
import time
from collections import Counter, defaultdict
from dataclasses import dataclass
from datetime import datetime
from functools import partial
from pathlib import Path
from typing import Dict, Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray, Int16MultiArray, UInt16
from tf2_ros import Buffer, TransformListener


LEVEL_NAMES = {
    10: "DEBUG",
    20: "INFO",
    30: "WARN",
    40: "ERROR",
    50: "FATAL",
}

GOAL_STATUS_NAMES = {
    0: "UNKNOWN",
    1: "ACCEPTED",
    2: "EXECUTING",
    3: "CANCELING",
    4: "SUCCEEDED",
    5: "CANCELED",
    6: "ABORTED",
}

LIFECYCLE_SERVICES = {
    "controller_server": "/controller_server/get_state",
    "planner_server": "/planner_server/get_state",
    "bt_navigator": "/bt_navigator/get_state",
    "behavior_server": "/behavior_server/get_state",
    "velocity_smoother": "/velocity_smoother/get_state",
    "local_costmap": "/local_costmap/local_costmap/get_state",
    "global_costmap": "/global_costmap/global_costmap/get_state",
}

TF_CHECKS = {
    "odom -> base_link": ("odom", "base_link", True),
    "base_link -> laser_raw": ("base_link", "laser_raw", True),
    "map -> odom": ("map", "odom", False),
}


@dataclass
class TopicStats:
    count: int = 0
    first_monotonic: Optional[float] = None
    last_monotonic: Optional[float] = None
    maximum_gap: float = 0.0

    def touch(self, now: float) -> None:
        if self.first_monotonic is None:
            self.first_monotonic = now
        if self.last_monotonic is not None:
            self.maximum_gap = max(self.maximum_gap, now - self.last_monotonic)
        self.last_monotonic = now
        self.count += 1


def _yaw_from_quaternion(quaternion) -> float:
    sin_yaw = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y
    )
    cos_yaw = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z
    )
    return math.atan2(sin_yaw, cos_yaw)


def _path_length(message: NavPath) -> float:
    total = 0.0
    for previous, current in zip(message.poses, message.poses[1:]):
        total += math.hypot(
            current.pose.position.x - previous.pose.position.x,
            current.pose.position.y - previous.pose.position.y,
        )
    return total


def _wall_time() -> str:
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


class SessionLogger(Node):
    """Registra /rosout, estado do grafo e uma telemetria compacta."""

    def __init__(self) -> None:
        super().__init__("test_session_logger")

        self.declare_parameter("output_dir", "")
        self.declare_parameter("test_name", "teste")
        self.declare_parameter("heartbeat_period", 1.0)
        self.declare_parameter("snapshot_period", 5.0)
        self.declare_parameter("stale_timeout", 2.0)
        self.declare_parameter("output_cmd_topic", "/cmd_vel")

        self._start_epoch = time.time()
        self._start_monotonic = time.monotonic()
        self._test_name = str(self.get_parameter("test_name").value)
        self._stale_timeout = float(self.get_parameter("stale_timeout").value)
        self._output_cmd_topic = str(
            self.get_parameter("output_cmd_topic").value
        )
        self._closed = False

        output_value = str(self.get_parameter("output_dir").value).strip()
        if output_value:
            self._output_dir = Path(output_value).expanduser().resolve()
        else:
            timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
            self._output_dir = (
                Path.home() / "robo_testes" / f"{timestamp}_{self._test_name}"
            )
        self._output_dir.mkdir(parents=True, exist_ok=True)

        self._rosout_file = (self._output_dir / "todos_os_nos.log").open(
            "a", encoding="utf-8", buffering=1
        )
        self._events_file = (self._output_dir / "eventos.log").open(
            "a", encoding="utf-8", buffering=1
        )
        self._telemetry_handle = (self._output_dir / "telemetria.csv").open(
            "a", encoding="utf-8", newline="", buffering=1
        )
        self._telemetry = csv.writer(self._telemetry_handle)
        if self._telemetry_handle.tell() == 0:
            self._telemetry.writerow(
                [
                    "horario",
                    "tempo_ros_s",
                    "decorrido_s",
                    "nos_ativos",
                    "odom_x_m",
                    "odom_y_m",
                    "odom_yaw_rad",
                    "distancia_integrada_m",
                    "cmd_nav_x",
                    "cmd_nav_y",
                    "cmd_nav_w",
                    "cmd_saida_x",
                    "cmd_saida_y",
                    "cmd_saida_w",
                    "scan_validos",
                    "scan_inf",
                    "scan_nan",
                    "scan_min_m",
                    "plano_global_pontos",
                    "plano_global_m",
                    "plano_local_pontos",
                    "plano_local_m",
                    "estado_meta",
                    "lifecycle",
                    "tf",
                ]
            )

        self._topic_stats: Dict[str, TopicStats] = defaultdict(TopicStats)
        self._rosout_levels = Counter()
        self._node_levels = defaultdict(Counter)
        self._nodes = []
        self._topics = []
        self._lifecycle_states: Dict[str, str] = {}
        self._lifecycle_pending = set()
        self._tf_states: Dict[str, bool] = {}
        self._health_states: Dict[str, str] = {}
        self._goal_states: Dict[str, str] = {}
        self._last_goal_status = "SEM META"

        self._odom: Optional[Tuple[float, float, float]] = None
        self._odom_start: Optional[Tuple[float, float, float]] = None
        self._odom_previous: Optional[Tuple[float, float]] = None
        self._distance = 0.0
        self._cmd_nav = (0.0, 0.0, 0.0)
        self._cmd_output = (0.0, 0.0, 0.0)
        self._moving_states = {"/cmd_vel_nav": False, "/cmd_vel": False}
        self._output_motion_start: Optional[float] = None
        self._output_motion_origin: Optional[Tuple[float, float, float]] = None
        self._motion_without_odom_reported = False
        self._chain_mismatch_start: Optional[float] = None
        self._chain_mismatch_reported = False
        self._reverse_detected = False
        self._max_commands = {
            "/cmd_vel_nav": [0.0, 0.0, 0.0],
            "/cmd_vel": [0.0, 0.0, 0.0],
        }
        self._scan_summary = (0, 0, 0, math.nan)
        self._global_plan = (0, 0.0)
        self._local_plan = (0, 0.0)
        self._maps: Dict[str, Tuple[int, int, float]] = {}
        self._last_wheel_speeds = []
        self._last_motor_pwm = []
        self._base_status: Optional[int] = None

        live_qos = QoSProfile(depth=50)
        live_qos.reliability = ReliabilityPolicy.RELIABLE
        map_qos = QoSProfile(depth=1)
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        action_qos = QoSProfile(depth=1)
        action_qos.reliability = ReliabilityPolicy.RELIABLE
        action_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        rosout_qos = QoSProfile(depth=1000)
        rosout_qos.reliability = ReliabilityPolicy.RELIABLE
        rosout_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.create_subscription(Log, "/rosout", self._on_rosout, rosout_qos)
        self.create_subscription(Odometry, "/odom", self._on_odom, live_qos)
        self.create_subscription(
            LaserScan, "/scan_front", self._on_scan, qos_profile_sensor_data
        )
        self.create_subscription(
            LaserScan,
            "/scan_slam_stable",
            self._on_slam_scan,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Twist,
            "/cmd_vel_nav",
            partial(self._on_command, "/cmd_vel_nav"),
            live_qos,
        )
        self.create_subscription(
            Twist,
            self._output_cmd_topic,
            partial(self._on_command, "/cmd_vel"),
            live_qos,
        )
        self.create_subscription(
            NavPath,
            "/plan",
            partial(self._on_path, "/plan"),
            live_qos,
        )
        self.create_subscription(
            NavPath,
            "/local_plan",
            partial(self._on_path, "/local_plan"),
            live_qos,
        )
        self.create_subscription(
            OccupancyGrid,
            "/map",
            partial(self._on_map, "/map"),
            map_qos,
        )
        self.create_subscription(
            OccupancyGrid,
            "/global_costmap/costmap",
            partial(self._on_map, "/global_costmap/costmap"),
            map_qos,
        )
        self.create_subscription(
            OccupancyGrid,
            "/local_costmap/costmap",
            partial(self._on_map, "/local_costmap/costmap"),
            map_qos,
        )
        self.create_subscription(
            GoalStatusArray,
            "/navigate_to_pose/_action/status",
            self._on_goal_status,
            action_qos,
        )
        self.create_subscription(
            Float32MultiArray,
            "/wheel_speeds",
            self._on_wheel_speeds,
            live_qos,
        )
        self.create_subscription(
            Int16MultiArray, "/motor_pwm", self._on_motor_pwm, live_qos
        )
        self.create_subscription(
            UInt16, "/base_status", self._on_base_status, live_qos
        )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._lifecycle_clients = {
            name: self.create_client(GetState, service)
            for name, service in LIFECYCLE_SERVICES.items()
        }

        heartbeat_period = float(
            self.get_parameter("heartbeat_period").value
        )
        snapshot_period = float(self.get_parameter("snapshot_period").value)
        self.create_timer(max(0.2, heartbeat_period), self._write_telemetry)
        self.create_timer(max(1.0, snapshot_period), self._snapshot)
        self.create_timer(2.0, self._flush)

        self._write_session_info()
        self._event(
            "INFO",
            "SESSAO",
            f"Inicio do teste '{self._test_name}' em {self._output_dir}",
        )
        self._event(
            "INFO",
            "SESSAO",
            f"Comando final observado em {self._output_cmd_topic}",
        )
        self.get_logger().info(
            f"Registro central iniciado em {self._output_dir}"
        )

    def _touch(self, topic: str) -> None:
        self._topic_stats[topic].touch(time.monotonic())

    def _event(self, level: str, source: str, message: str) -> None:
        elapsed = time.monotonic() - self._start_monotonic
        self._events_file.write(
            f"{_wall_time()} | +{elapsed:8.3f}s | {level:<5} | "
            f"{source:<24} | {message}\n"
        )
        if level in ("ERROR", "FATAL"):
            self._events_file.flush()

    def _on_rosout(self, message: Log) -> None:
        self._touch("/rosout")
        level = LEVEL_NAMES.get(int(message.level), str(message.level))
        node_name = message.name or "desconhecido"
        self._rosout_levels[level] += 1
        self._node_levels[node_name][level] += 1
        ros_stamp = f"{message.stamp.sec}.{message.stamp.nanosec:09d}"
        location = ""
        if message.file:
            location = (
                f" [{message.file}:{message.function}:{int(message.line)}]"
            )
        self._rosout_file.write(
            f"{_wall_time()} | ROS {ros_stamp} | {level:<5} | "
            f"{node_name} | {message.msg}{location}\n"
        )
        if level in ("ERROR", "FATAL"):
            self._rosout_file.flush()

    def _on_odom(self, message: Odometry) -> None:
        self._touch("/odom")
        position = message.pose.pose.position
        yaw = _yaw_from_quaternion(message.pose.pose.orientation)
        current = (float(position.x), float(position.y), yaw)
        if self._odom_start is None:
            self._odom_start = current
            self._event(
                "INFO",
                "ODOM",
                f"Origem registrada x={current[0]:.3f}, y={current[1]:.3f}, "
                f"yaw={current[2]:.3f}",
            )
        if self._odom_previous is not None:
            step = math.hypot(
                current[0] - self._odom_previous[0],
                current[1] - self._odom_previous[1],
            )
            if step <= 0.50:
                self._distance += step
            else:
                self._event(
                    "WARN",
                    "ODOM",
                    f"Salto de {step:.3f} m detectado; nao somado a distancia",
                )
        self._odom_previous = (current[0], current[1])
        self._odom = current

    def _on_scan(self, message: LaserScan) -> None:
        self._touch("/scan_front")
        valid = 0
        infinite = 0
        nan_count = 0
        minimum = math.inf
        for value in message.ranges:
            if math.isnan(value):
                nan_count += 1
            elif math.isinf(value):
                infinite += 1
            elif message.range_min <= value <= message.range_max:
                valid += 1
                minimum = min(minimum, float(value))
        self._scan_summary = (
            valid,
            infinite,
            nan_count,
            minimum if math.isfinite(minimum) else math.nan,
        )

    def _on_slam_scan(self, _message: LaserScan) -> None:
        self._touch("/scan_slam_stable")

    def _on_command(self, topic: str, message: Twist) -> None:
        self._touch(topic)
        command = (
            float(message.linear.x),
            float(message.linear.y),
            float(message.angular.z),
        )
        if topic == "/cmd_vel_nav":
            self._cmd_nav = command
        else:
            self._cmd_output = command

        maximum = self._max_commands[topic]
        for index, value in enumerate(command):
            maximum[index] = max(maximum[index], abs(value))

        moving = math.hypot(command[0], command[1]) > 0.003 or abs(
            command[2]
        ) > 0.01
        if moving != self._moving_states[topic]:
            self._moving_states[topic] = moving
            state = "MOVENDO" if moving else "PARADO"
            self._event(
                "INFO",
                topic,
                f"{state}: vx={command[0]:+.3f}, vy={command[1]:+.3f}, "
                f"wz={command[2]:+.3f}",
            )
            if topic == "/cmd_vel":
                if moving:
                    self._output_motion_start = time.monotonic()
                    self._output_motion_origin = self._odom
                    self._motion_without_odom_reported = False
                else:
                    self._output_motion_start = None
                    self._output_motion_origin = None
                    self._motion_without_odom_reported = False

        if command[0] < -0.001 and not self._reverse_detected:
            self._reverse_detected = True
            self._event(
                "ERROR",
                topic,
                f"Comando longitudinal de re detectado: vx={command[0]:.3f}",
            )

    def _on_path(self, topic: str, message: NavPath) -> None:
        self._touch(topic)
        summary = (len(message.poses), _path_length(message))
        if topic == "/plan":
            previous = self._global_plan
            self._global_plan = summary
            if summary[0] and (
                previous[0] == 0 or abs(summary[1] - previous[1]) > 0.10
            ):
                self._event(
                    "INFO",
                    "PLANO GLOBAL",
                    f"{summary[0]} pontos, comprimento {summary[1]:.3f} m",
                )
        else:
            self._local_plan = summary

    def _on_map(self, topic: str, message: OccupancyGrid) -> None:
        self._touch(topic)
        summary = (
            int(message.info.width),
            int(message.info.height),
            float(message.info.resolution),
        )
        if self._maps.get(topic) != summary:
            self._maps[topic] = summary
            self._event(
                "INFO",
                topic,
                f"Grade {summary[0]}x{summary[1]}, resolucao {summary[2]:.3f} m",
            )

    def _on_goal_status(self, message: GoalStatusArray) -> None:
        self._touch("/navigate_to_pose/_action/status")
        for status in message.status_list:
            uuid = bytes(status.goal_info.goal_id.uuid).hex()[:8]
            label = GOAL_STATUS_NAMES.get(int(status.status), str(status.status))
            if self._goal_states.get(uuid) == label:
                continue
            self._goal_states[uuid] = label
            self._last_goal_status = f"{uuid}:{label}"
            event_level = "WARN" if label in ("CANCELED", "ABORTED") else "INFO"
            self._event(event_level, "NAV2 META", f"Meta {uuid}: {label}")

    def _on_wheel_speeds(self, message: Float32MultiArray) -> None:
        self._touch("/wheel_speeds")
        self._last_wheel_speeds = [float(value) for value in message.data]

    def _on_motor_pwm(self, message: Int16MultiArray) -> None:
        self._touch("/motor_pwm")
        self._last_motor_pwm = [int(value) for value in message.data]

    def _on_base_status(self, message: UInt16) -> None:
        self._touch("/base_status")
        value = int(message.data)
        if self._base_status is not None and self._base_status != value:
            self._event(
                "INFO",
                "BASE STATUS",
                f"Estado alterado de {self._base_status} para {value}",
            )
        self._base_status = value

    def _query_lifecycle(self) -> None:
        for name, client in self._lifecycle_clients.items():
            if name in self._lifecycle_pending or not client.service_is_ready():
                continue
            self._lifecycle_pending.add(name)
            future = client.call_async(GetState.Request())
            future.add_done_callback(partial(self._on_lifecycle_result, name))

    def _on_lifecycle_result(self, name: str, future) -> None:
        self._lifecycle_pending.discard(name)
        try:
            state = future.result().current_state.label
        except Exception as exc:  # rclpy pode encerrar enquanto ha chamada pendente
            if not self._closed:
                self._event("WARN", "LIFECYCLE", f"{name}: {exc}")
            return
        previous = self._lifecycle_states.get(name)
        self._lifecycle_states[name] = state
        if previous != state:
            level = "INFO" if state in ("active", "inactive") else "WARN"
            self._event(level, "LIFECYCLE", f"{name}: {previous or '-'} -> {state}")

    def _check_transforms(self) -> None:
        for label, (target, source, required) in TF_CHECKS.items():
            try:
                available = self._tf_buffer.can_transform(target, source, Time())
            except Exception:
                available = False
            previous = self._tf_states.get(label)
            self._tf_states[label] = bool(available)
            if previous is None or previous == available:
                continue
            if available:
                self._event("INFO", "TF", f"Disponivel: {label}")
            elif required:
                self._event("ERROR", "TF", f"Perdido: {label}")
            else:
                self._event("INFO", "TF", f"Opcional indisponivel: {label}")

    def _check_health(self) -> None:
        elapsed = time.monotonic() - self._start_monotonic
        if elapsed < 10.0:
            return
        now = time.monotonic()
        for topic in ("/odom", "/scan_front", "/wheel_speeds"):
            stat = self._topic_stats[topic]
            if stat.last_monotonic is None:
                state = "AUSENTE"
            elif now - stat.last_monotonic > self._stale_timeout:
                state = "ATRASADO"
            else:
                state = "OK"
            previous = self._health_states.get(topic)
            self._health_states[topic] = state
            if state == previous:
                continue
            level = "INFO" if state == "OK" else "WARN"
            self._event(level, "SAUDE TOPICO", f"{topic}: {state}")

    def _check_command_chain(self) -> None:
        now = time.monotonic()
        nav_moving = self._moving_states["/cmd_vel_nav"]
        output_moving = self._moving_states["/cmd_vel"]

        if nav_moving and not output_moving:
            if self._chain_mismatch_start is None:
                self._chain_mismatch_start = now
            elif (
                now - self._chain_mismatch_start > 1.5
                and not self._chain_mismatch_reported
            ):
                self._chain_mismatch_reported = True
                self._event(
                    "WARN",
                    "CADEIA CMD_VEL",
                    "Nav2 comanda movimento, mas /cmd_vel permanece parado",
                )
        else:
            self._chain_mismatch_start = None
            self._chain_mismatch_reported = False

        if (
            output_moving
            and self._output_motion_start is not None
            and self._output_motion_origin is not None
            and self._odom is not None
            and now - self._output_motion_start > 3.0
            and not self._motion_without_odom_reported
        ):
            translation = math.hypot(
                self._odom[0] - self._output_motion_origin[0],
                self._odom[1] - self._output_motion_origin[1],
            )
            rotation = abs(
                math.atan2(
                    math.sin(self._odom[2] - self._output_motion_origin[2]),
                    math.cos(self._odom[2] - self._output_motion_origin[2]),
                )
            )
            if translation < 0.02 and rotation < 0.05:
                self._motion_without_odom_reported = True
                self._event(
                    "ERROR",
                    "MOVIMENTO",
                    "Ha comando em /cmd_vel ha 3 s, mas a odometria nao mudou",
                )

    def _snapshot(self) -> None:
        self._nodes = sorted(
            {
                f"/{name}" if namespace == "/" else f"{namespace}/{name}"
                for name, namespace in self.get_node_names_and_namespaces()
            }
        )
        self._topics = sorted(self.get_topic_names_and_types())
        if not self._closed:
            self._query_lifecycle()
        self._check_transforms()
        self._check_health()
        self._write_graph_snapshot()
        self._write_summary(final=False)

    def _write_graph_snapshot(self) -> None:
        lines = [
            f"Atualizado: {_wall_time()}",
            "",
            f"NOS ({len(self._nodes)}):",
            *self._nodes,
            "",
            f"TOPICOS ({len(self._topics)}):",
        ]
        for name, types in self._topics:
            lines.append(f"{name}: {', '.join(types)}")
        self._atomic_write(self._output_dir / "nos_e_topicos.txt", lines)

    def _write_telemetry(self) -> None:
        self._check_command_chain()
        ros_now = self.get_clock().now().nanoseconds / 1_000_000_000.0
        elapsed = time.monotonic() - self._start_monotonic
        odom = self._odom or (math.nan, math.nan, math.nan)
        scan = self._scan_summary
        lifecycle = ";".join(
            f"{name}={state}"
            for name, state in sorted(self._lifecycle_states.items())
        )
        transforms = ";".join(
            f"{name}={'ok' if state else 'ausente'}"
            for name, state in sorted(self._tf_states.items())
        )
        self._telemetry.writerow(
            [
                _wall_time(),
                f"{ros_now:.9f}",
                f"{elapsed:.3f}",
                len(self._nodes),
                f"{odom[0]:.6f}",
                f"{odom[1]:.6f}",
                f"{odom[2]:.6f}",
                f"{self._distance:.6f}",
                *[f"{value:.6f}" for value in self._cmd_nav],
                *[f"{value:.6f}" for value in self._cmd_output],
                scan[0],
                scan[1],
                scan[2],
                "" if math.isnan(scan[3]) else f"{scan[3]:.4f}",
                self._global_plan[0],
                f"{self._global_plan[1]:.4f}",
                self._local_plan[0],
                f"{self._local_plan[1]:.4f}",
                self._last_goal_status,
                lifecycle,
                transforms,
            ]
        )

    def _summary_lines(self, final: bool) -> list:
        elapsed = time.monotonic() - self._start_monotonic
        status = "ENCERRADA" if final else "EM ANDAMENTO"
        lines = [
            "RESUMO DA SESSAO DE TESTE",
            "=" * 72,
            f"Teste: {self._test_name}",
            f"Status: {status}",
            f"Inicio: {datetime.fromtimestamp(self._start_epoch).astimezone().isoformat(timespec='seconds')}",
            f"Atualizacao: {_wall_time()}",
            f"Duracao: {elapsed:.1f} s",
            f"Diretorio: {self._output_dir}",
            "",
            "MOVIMENTO",
            f"Distancia integrada pela odometria: {self._distance:.3f} m",
        ]
        if self._odom_start is not None:
            lines.append(
                "Odom inicial: "
                f"x={self._odom_start[0]:.3f}, y={self._odom_start[1]:.3f}, "
                f"yaw={self._odom_start[2]:.3f} rad"
            )
        if self._odom is not None:
            lines.append(
                "Odom final:   "
                f"x={self._odom[0]:.3f}, y={self._odom[1]:.3f}, "
                f"yaw={self._odom[2]:.3f} rad"
            )
        lines.extend(
            [
                "Maximo |cmd_vel_nav|: "
                f"vx={self._max_commands['/cmd_vel_nav'][0]:.3f}, "
                f"vy={self._max_commands['/cmd_vel_nav'][1]:.3f}, "
                f"wz={self._max_commands['/cmd_vel_nav'][2]:.3f}",
                "Maximo |cmd_vel|:     "
                f"vx={self._max_commands['/cmd_vel'][0]:.3f}, "
                f"vy={self._max_commands['/cmd_vel'][1]:.3f}, "
                f"wz={self._max_commands['/cmd_vel'][2]:.3f}",
                f"Comando longitudinal de re: {'SIM - VERIFICAR' if self._reverse_detected else 'nao detectado'}",
                f"Ultimo estado de meta: {self._last_goal_status}",
                "",
                "SENSORES E PLANOS",
                f"Scan atual: validos={self._scan_summary[0]}, inf={self._scan_summary[1]}, nan={self._scan_summary[2]}",
                f"Plano global: {self._global_plan[0]} pontos, {self._global_plan[1]:.3f} m",
                f"Plano local: {self._local_plan[0]} pontos, {self._local_plan[1]:.3f} m",
                f"Velocidades das rodas: {self._last_wheel_speeds or '-'}",
                f"PWM dos motores: {self._last_motor_pwm or '-'}",
                f"Base status: {self._base_status if self._base_status is not None else '-'}",
                "",
                "LIFECYCLE",
            ]
        )
        if self._lifecycle_states:
            lines.extend(
                f"{name}: {state}"
                for name, state in sorted(self._lifecycle_states.items())
            )
        else:
            lines.append("Nenhum lifecycle consultado ainda.")

        lines.extend(["", "TRANSFORMACOES"])
        if self._tf_states:
            lines.extend(
                f"{name}: {'OK' if state else 'AUSENTE'}"
                for name, state in sorted(self._tf_states.items())
            )
        else:
            lines.append("Ainda nao verificadas.")

        lines.extend(["", "LOGS DOS NOS"])
        lines.append(
            " | ".join(
                f"{level}={self._rosout_levels.get(level, 0)}"
                for level in ("DEBUG", "INFO", "WARN", "ERROR", "FATAL")
            )
        )
        problematic = []
        for node, counts in self._node_levels.items():
            total = counts.get("WARN", 0) + counts.get("ERROR", 0) + counts.get(
                "FATAL", 0
            )
            if total:
                problematic.append((total, node, counts))
        for _, node, counts in sorted(problematic, reverse=True)[:20]:
            lines.append(
                f"{node}: WARN={counts.get('WARN', 0)}, "
                f"ERROR={counts.get('ERROR', 0)}, FATAL={counts.get('FATAL', 0)}"
            )
        if not problematic:
            lines.append("Nenhum WARN/ERROR/FATAL recebido ate agora.")

        lines.extend(["", "TOPICOS OBSERVADOS"])
        now = time.monotonic()
        for topic, stats in sorted(self._topic_stats.items()):
            age = (
                now - stats.last_monotonic
                if stats.last_monotonic is not None
                else math.inf
            )
            age_text = f"{age:.2f}s" if math.isfinite(age) else "nunca"
            lines.append(
                f"{topic}: mensagens={stats.count}, idade={age_text}, "
                f"maior_intervalo={stats.maximum_gap:.3f}s"
            )

        lines.extend(
            [
                "",
                "ARQUIVOS",
                "todos_os_nos.log  - mensagens cronologicas de todos os nos",
                "eventos.log       - alteracoes importantes detectadas",
                "telemetria.csv    - amostra de pose, comandos e sensores",
                "nos_e_topicos.txt - ultimo inventario do grafo ROS",
                "raw_ros_logs/     - logs nativos copiados de ~/.ros/log",
                "bag/              - topicos para reproducao, quando habilitado",
                "",
                "Para compartilhar somente o diagnostico textual:",
                "  ros2 run robo_diagnostics pack_test",
            ]
        )
        return lines

    def _write_summary(self, final: bool) -> None:
        self._atomic_write(
            self._output_dir / "resumo.txt", self._summary_lines(final)
        )

    @staticmethod
    def _atomic_write(path: Path, lines: list) -> None:
        temporary = path.with_name(path.name + ".tmp")
        temporary.write_text("\n".join(lines) + "\n", encoding="utf-8")
        temporary.replace(path)

    def _write_session_info(self) -> None:
        lines = [
            f"teste={self._test_name}",
            f"inicio={_wall_time()}",
            f"hostname={platform.node()}",
            f"sistema={platform.platform()}",
            f"ros_distro={os.environ.get('ROS_DISTRO', '-')}",
            f"ros_domain_id={os.environ.get('ROS_DOMAIN_ID', '0')}",
            f"python={platform.python_version()}",
        ]
        self._atomic_write(self._output_dir / "sessao.txt", lines)

    def _copy_native_ros_logs(self) -> int:
        source_root = Path.home() / ".ros" / "log"
        if not source_root.is_dir():
            return 0
        destination_root = self._output_dir / "raw_ros_logs"
        copied = 0
        for source in source_root.rglob("*.log"):
            try:
                if source.is_symlink() or source.stat().st_mtime < self._start_epoch - 2.0:
                    continue
                relative = source.relative_to(source_root)
                destination = destination_root / relative
                destination.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(source, destination)
                copied += 1
            except OSError:
                continue
        return copied

    def _flush(self) -> None:
        self._rosout_file.flush()
        self._events_file.flush()
        self._telemetry_handle.flush()

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self._snapshot()
        except Exception as exc:
            self._event(
                "WARN",
                "SESSAO",
                f"Grafo ROS indisponivel no encerramento: {exc}",
            )
        copied = self._copy_native_ros_logs()
        self._event(
            "INFO",
            "SESSAO",
            f"Encerramento; {copied} logs nativos do ROS copiados",
        )
        self._write_summary(final=True)
        self._flush()
        self._rosout_file.close()
        self._events_file.close()
        self._telemetry_handle.close()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SessionLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
