"""Preditor local sem encoders para localizacao global por LiDAR.

Este no nao usa /wheel_speeds. Ele integra /cmd_vel apenas para manter a
transformacao local odom -> base_link continua entre as atualizacoes do
SLAM Toolbox. A pose global vem do scan matching do LiDAR em map -> odom.
"""

import math
import time
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster


BodyVelocity = Tuple[float, float, float]


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def _finite(values: Tuple[float, ...]) -> bool:
    return all(math.isfinite(value) for value in values)


class OdometryNode(Node):
    """Publica a predicao local; o LiDAR corrige a pose global pelo SLAM."""

    def __init__(self):
        super().__init__("odometry_node")

        self.declare_parameter("publish_tf", True)
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("command_topic", "/cmd_vel")
        self.declare_parameter("scan_topic", "/scan_front")
        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("command_timeout_s", 0.50)
        self.declare_parameter("scan_timeout_s", 0.60)

        # Escalas da predicao de curto prazo. Nao sao calibracao de encoder.
        # O scan matching do slam_toolbox corrige o erro acumulado.
        self.declare_parameter("forward_prediction_scale", 1.0)
        self.declare_parameter("lateral_prediction_scale", 1.0)
        self.declare_parameter("angular_prediction_scale", 1.0)

        self.declare_parameter("linear_command_deadband_mps", 0.004)
        self.declare_parameter("angular_command_deadband_rad_s", 0.008)
        self.declare_parameter("max_forward_speed_mps", 0.15)
        self.declare_parameter("max_lateral_speed_mps", 0.12)
        self.declare_parameter("max_angular_speed_rad_s", 0.50)
        self.declare_parameter("max_linear_acceleration_mps2", 0.80)
        self.declare_parameter("max_angular_acceleration_rad_s2", 2.0)

        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.command_topic = str(self.get_parameter("command_topic").value)
        self.scan_topic = str(self.get_parameter("scan_topic").value)
        self.publish_rate = float(self.get_parameter("publish_rate_hz").value)
        self.command_timeout = float(
            self.get_parameter("command_timeout_s").value
        )
        self.scan_timeout = float(self.get_parameter("scan_timeout_s").value)
        self.forward_scale = float(
            self.get_parameter("forward_prediction_scale").value
        )
        self.lateral_scale = float(
            self.get_parameter("lateral_prediction_scale").value
        )
        self.angular_scale = float(
            self.get_parameter("angular_prediction_scale").value
        )
        self.linear_deadband = float(
            self.get_parameter("linear_command_deadband_mps").value
        )
        self.angular_deadband = float(
            self.get_parameter("angular_command_deadband_rad_s").value
        )
        self.max_forward_speed = float(
            self.get_parameter("max_forward_speed_mps").value
        )
        self.max_lateral_speed = float(
            self.get_parameter("max_lateral_speed_mps").value
        )
        self.max_angular_speed = float(
            self.get_parameter("max_angular_speed_rad_s").value
        )
        self.max_linear_acceleration = float(
            self.get_parameter("max_linear_acceleration_mps2").value
        )
        self.max_angular_acceleration = float(
            self.get_parameter("max_angular_acceleration_rad_s2").value
        )
        self._validate_parameters()

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.current_velocity: BodyVelocity = (0.0, 0.0, 0.0)
        self.command: BodyVelocity = (0.0, 0.0, 0.0)
        self.last_command_monotonic: Optional[float] = None
        self.last_scan_monotonic: Optional[float] = None
        self.last_update_time = self.get_clock().now()
        self.mode = "PARADO_SEM_COMANDO"

        self.command_messages = 0
        self.invalid_commands = 0
        self.scan_messages = 0
        self.last_scan_valid = 0
        self.last_scan_minimum = math.inf

        self.odom_pub = self.create_publisher(Odometry, "/odom", 20)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Twist, self.command_topic, self.on_command, 20)
        self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.on_scan,
            qos_profile_sensor_data,
        )
        self.create_service(Trigger, "~/guard_status", self.on_status)
        self.create_service(Trigger, "~/localization_status", self.on_status)
        self.create_timer(1.0 / self.publish_rate, self.on_timer)

        self.get_logger().info(
            "Preditor odometrico iniciado SEM ENCODERS: "
            f"{self.command_topic} -> odom; LiDAR={self.scan_topic}; "
            "slam_toolbox e a referencia global"
        )

    def _validate_parameters(self) -> None:
        positive = {
            "publish_rate_hz": self.publish_rate,
            "command_timeout_s": self.command_timeout,
            "scan_timeout_s": self.scan_timeout,
            "max_forward_speed_mps": self.max_forward_speed,
            "max_lateral_speed_mps": self.max_lateral_speed,
            "max_angular_speed_rad_s": self.max_angular_speed,
            "max_linear_acceleration_mps2": self.max_linear_acceleration,
            "max_angular_acceleration_rad_s2": self.max_angular_acceleration,
        }
        for name, value in positive.items():
            if value <= 0.0:
                raise ValueError(f"{name} deve ser maior que zero")
        for name, value in {
            "forward_prediction_scale": self.forward_scale,
            "lateral_prediction_scale": self.lateral_scale,
            "angular_prediction_scale": self.angular_scale,
        }.items():
            if value < 0.0:
                raise ValueError(f"{name} nao pode ser negativo")

    def on_command(self, message: Twist) -> None:
        values = (
            float(message.linear.x),
            float(message.linear.y),
            float(message.angular.z),
        )
        if not _finite(values):
            self.invalid_commands += 1
            return
        self.command = values
        self.last_command_monotonic = time.monotonic()
        self.command_messages += 1

    def on_scan(self, message: LaserScan) -> None:
        valid_ranges = [
            float(value)
            for value in message.ranges
            if math.isfinite(value)
            and float(message.range_min) <= value <= float(message.range_max)
        ]
        self.last_scan_valid = len(valid_ranges)
        self.last_scan_minimum = min(valid_ranges, default=math.inf)
        self.last_scan_monotonic = time.monotonic()
        self.scan_messages += 1

    def _target_velocity(self, monotonic_now: float) -> BodyVelocity:
        if self.last_command_monotonic is None:
            self.mode = "PARADO_SEM_COMANDO"
            return (0.0, 0.0, 0.0)
        if monotonic_now - self.last_command_monotonic > self.command_timeout:
            self.mode = "PARADO_COMANDO_EXPIRADO"
            return (0.0, 0.0, 0.0)

        command_x, command_y, command_yaw = self.command
        if (
            math.hypot(command_x, command_y) <= self.linear_deadband
            and abs(command_yaw) <= self.angular_deadband
        ):
            self.mode = "PARADO_POR_COMANDO"
            return (0.0, 0.0, 0.0)

        self.mode = "PREDICAO_CMD_VEL"
        return (
            _clamp(
                command_x * self.forward_scale,
                -self.max_forward_speed,
                self.max_forward_speed,
            ),
            _clamp(
                command_y * self.lateral_scale,
                -self.max_lateral_speed,
                self.max_lateral_speed,
            ),
            _clamp(
                command_yaw * self.angular_scale,
                -self.max_angular_speed,
                self.max_angular_speed,
            ),
        )

    def _approach_velocity(
        self, target: BodyVelocity, dt: float
    ) -> BodyVelocity:
        # Para imediatamente quando o comando zera ou expira. A rampa serve
        # somente na entrada e durante mudancas entre comandos ativos.
        if target == (0.0, 0.0, 0.0):
            return target

        current_x, current_y, current_yaw = self.current_velocity
        target_x, target_y, target_yaw = target
        delta_x = target_x - current_x
        delta_y = target_y - current_y
        delta_linear = math.hypot(delta_x, delta_y)
        maximum_linear_delta = self.max_linear_acceleration * dt
        if delta_linear > maximum_linear_delta and delta_linear > 0.0:
            ratio = maximum_linear_delta / delta_linear
            target_x = current_x + delta_x * ratio
            target_y = current_y + delta_y * ratio

        maximum_angular_delta = self.max_angular_acceleration * dt
        target_yaw = current_yaw + _clamp(
            target_yaw - current_yaw,
            -maximum_angular_delta,
            maximum_angular_delta,
        )
        return (target_x, target_y, target_yaw)

    def on_timer(self) -> None:
        now = self.get_clock().now()
        dt = (now - self.last_update_time).nanoseconds / 1e9
        self.last_update_time = now
        if dt <= 0.0 or dt > 0.25:
            self.current_velocity = (0.0, 0.0, 0.0)
            return

        target = self._target_velocity(time.monotonic())
        self.current_velocity = self._approach_velocity(target, dt)
        self._integrate(dt)
        self._publish(now)

    def _integrate(self, dt: float) -> None:
        vx, vy, wz = self.current_velocity
        cosine = math.cos(self.yaw)
        sine = math.sin(self.yaw)
        self.x += (vx * cosine - vy * sine) * dt
        self.y += (vx * sine + vy * cosine) * dt
        self.yaw = math.atan2(
            math.sin(self.yaw + wz * dt),
            math.cos(self.yaw + wz * dt),
        )

    def _publish(self, now) -> None:
        vx, vy, wz = self.current_velocity
        qz = math.sin(self.yaw * 0.5)
        qw = math.cos(self.yaw * 0.5)

        message = Odometry()
        message.header.stamp = now.to_msg()
        message.header.frame_id = self.odom_frame
        message.child_frame_id = self.base_frame
        message.pose.pose.position.x = self.x
        message.pose.pose.position.y = self.y
        message.pose.pose.orientation.z = qz
        message.pose.pose.orientation.w = qw
        message.twist.twist.linear.x = vx
        message.twist.twist.linear.y = vy
        message.twist.twist.angular.z = wz

        # Covariancia alta: esta e apenas uma predicao. O LiDAR/SLAM deve ter
        # autoridade sobre a pose global.
        self._fill_covariance(message.pose.covariance, 0.80, 1.00)
        self._fill_covariance(message.twist.covariance, 0.40, 0.60)
        self.odom_pub.publish(message)

        if self.publish_tf:
            transform = TransformStamped()
            transform.header = message.header
            transform.child_frame_id = self.base_frame
            transform.transform.translation.x = self.x
            transform.transform.translation.y = self.y
            transform.transform.rotation.z = qz
            transform.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(transform)

    @staticmethod
    def _fill_covariance(
        covariance: List[float], xy_variance: float, yaw_variance: float
    ) -> None:
        covariance[0] = xy_variance
        covariance[7] = xy_variance
        covariance[14] = 1_000_000.0
        covariance[21] = 1_000_000.0
        covariance[28] = 1_000_000.0
        covariance[35] = yaw_variance

    def on_status(self, _request, response):
        monotonic_now = time.monotonic()
        command_age = math.inf
        if self.last_command_monotonic is not None:
            command_age = monotonic_now - self.last_command_monotonic
        scan_age = math.inf
        if self.last_scan_monotonic is not None:
            scan_age = monotonic_now - self.last_scan_monotonic
        minimum = "inf"
        if math.isfinite(self.last_scan_minimum):
            minimum = f"{self.last_scan_minimum:.3f}"
        vx, vy, wz = self.current_velocity
        response.success = scan_age <= self.scan_timeout
        response.message = (
            f"modo={self.mode}; fonte_local=CMD_VEL; "
            f"encoders_usados=NAO; comandos={self.command_messages}; "
            f"comandos_invalidos={self.invalid_commands}; "
            f"idade_comando={command_age:.3f}s; scans={self.scan_messages}; "
            f"idade_scan={scan_age:.3f}s; scan_validos={self.last_scan_valid}; "
            f"scan_minimo={minimum}m; "
            f"pose=[{self.x:.3f},{self.y:.3f},{self.yaw:.3f}]; "
            f"velocidade=[{vx:.3f},{vy:.3f},{wz:.3f}]"
        )
        return response


def main(args=None):
    rclpy.init(args=args)
    node = OdometryNode()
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
