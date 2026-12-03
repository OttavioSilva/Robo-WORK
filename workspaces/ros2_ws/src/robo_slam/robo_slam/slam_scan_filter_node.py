"""Protege o mapa contra ecos isolados e saltos da odometria."""

import math
import time
from collections import deque
from typing import Deque, Optional, Sequence, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger

from .stability import Pose2D, consensus_ranges, pose_change


def _yaw_from_odometry(message: Odometry) -> float:
    quaternion = message.pose.pose.orientation
    sin_yaw = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y
    )
    cos_yaw = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z
    )
    return math.atan2(sin_yaw, cos_yaw)


def _stamp_seconds(message: Odometry) -> float:
    return (
        float(message.header.stamp.sec)
        + float(message.header.stamp.nanosec) / 1_000_000_000.0
    )


class SlamScanFilter(Node):
    """Publica somente scans confirmados e com odometria plausivel."""

    def __init__(self) -> None:
        super().__init__("slam_scan_filter")

        self.declare_parameter("input_topic", "/scan_front")
        self.declare_parameter("output_topic", "/scan_slam_stable")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("history_size", 5)
        self.declare_parameter("minimum_confirmations", 3)
        self.declare_parameter("range_tolerance_m", 0.12)
        self.declare_parameter("odom_timeout_s", 0.50)
        self.declare_parameter("stable_odom_samples", 8)
        self.declare_parameter("max_odom_linear_speed_mps", 0.35)
        self.declare_parameter("max_odom_angular_speed_rad_s", 0.80)
        self.declare_parameter("max_odom_translation_jump_m", 0.12)
        self.declare_parameter("max_odom_yaw_jump_rad", 0.20)
        self.declare_parameter("history_reset_translation_m", 0.06)
        self.declare_parameter("history_reset_yaw_rad", 0.10)
        self.declare_parameter("latch_on_odom_anomaly", True)
        self.declare_parameter("status_period_s", 10.0)

        self._input_topic = str(self.get_parameter("input_topic").value)
        self._output_topic = str(self.get_parameter("output_topic").value)
        self._odom_topic = str(self.get_parameter("odom_topic").value)
        self._history_size = int(self.get_parameter("history_size").value)
        self._minimum_confirmations = int(
            self.get_parameter("minimum_confirmations").value
        )
        self._range_tolerance = float(
            self.get_parameter("range_tolerance_m").value
        )
        self._odom_timeout = float(
            self.get_parameter("odom_timeout_s").value
        )
        self._stable_odom_required = int(
            self.get_parameter("stable_odom_samples").value
        )
        self._max_linear_speed = float(
            self.get_parameter("max_odom_linear_speed_mps").value
        )
        self._max_angular_speed = float(
            self.get_parameter("max_odom_angular_speed_rad_s").value
        )
        self._max_translation_jump = float(
            self.get_parameter("max_odom_translation_jump_m").value
        )
        self._max_yaw_jump = float(
            self.get_parameter("max_odom_yaw_jump_rad").value
        )
        self._history_reset_translation = float(
            self.get_parameter("history_reset_translation_m").value
        )
        self._history_reset_yaw = float(
            self.get_parameter("history_reset_yaw_rad").value
        )
        self._latch_on_anomaly = bool(
            self.get_parameter("latch_on_odom_anomaly").value
        )

        self._validate_parameters()

        self._history: Deque[Tuple[float, ...]] = deque(
            maxlen=self._history_size
        )
        self._geometry = None
        self._history_anchor: Optional[Pose2D] = None
        self._latest_pose: Optional[Pose2D] = None
        self._last_odom: Optional[Tuple[Pose2D, float]] = None
        self._last_odom_received: Optional[float] = None
        self._stable_odom_count = 0
        self._latched = False
        self._ready_reported = False
        self._stale_reported = False

        self._published = 0
        self._scans_received = 0
        self._scans_blocked = 0
        self._consensus_waits = 0
        self._motion_resets = 0
        self._geometry_resets = 0
        self._odom_anomalies = 0

        self._publisher = self.create_publisher(
            LaserScan, self._output_topic, 10
        )
        self.create_subscription(
            LaserScan,
            self._input_topic,
            self._on_scan,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry,
            self._odom_topic,
            self._on_odom,
            qos_profile_sensor_data,
        )
        self.create_service(Trigger, "~/reset_guard", self._reset_guard)

        status_period = float(self.get_parameter("status_period_s").value)
        self.create_timer(max(2.0, status_period), self._report_status)

        self.get_logger().info(
            "Filtro SLAM iniciado: "
            f"{self._input_topic} -> {self._output_topic}; "
            f"consenso={self._minimum_confirmations}/{self._history_size}, "
            f"tolerancia={self._range_tolerance:.2f} m; "
            "protecao de salto de odometria ativa"
        )

    def _validate_parameters(self) -> None:
        if self._input_topic == self._output_topic:
            raise ValueError("input_topic e output_topic precisam ser diferentes")
        if self._history_size < 1:
            raise ValueError("history_size precisa ser >= 1")
        if not 1 <= self._minimum_confirmations <= self._history_size:
            raise ValueError(
                "minimum_confirmations precisa estar entre 1 e history_size"
            )
        positive_values = {
            "range_tolerance_m": self._range_tolerance,
            "odom_timeout_s": self._odom_timeout,
            "max_odom_linear_speed_mps": self._max_linear_speed,
            "max_odom_angular_speed_rad_s": self._max_angular_speed,
            "max_odom_translation_jump_m": self._max_translation_jump,
            "max_odom_yaw_jump_rad": self._max_yaw_jump,
            "history_reset_translation_m": self._history_reset_translation,
            "history_reset_yaw_rad": self._history_reset_yaw,
        }
        for name, value in positive_values.items():
            if value <= 0.0:
                raise ValueError(f"{name} precisa ser > 0")
        if self._stable_odom_required < 1:
            raise ValueError("stable_odom_samples precisa ser >= 1")

    @staticmethod
    def _pose(message: Odometry) -> Pose2D:
        position = message.pose.pose.position
        return (
            float(position.x),
            float(position.y),
            _yaw_from_odometry(message),
        )

    def _clear_history(self) -> None:
        self._history.clear()
        self._history_anchor = None

    def _on_odom(self, message: Odometry) -> None:
        now = time.monotonic()
        pose = self._pose(message)
        stamp = _stamp_seconds(message)
        if stamp <= 0.0:
            stamp = self.get_clock().now().nanoseconds / 1_000_000_000.0

        self._last_odom_received = now
        self._latest_pose = pose

        if self._last_odom is None:
            self._last_odom = (pose, stamp)
            self._stable_odom_count = 1
            return

        previous_pose, previous_stamp = self._last_odom
        self._last_odom = (pose, stamp)
        dt = stamp - previous_stamp
        if dt <= 0.0 or dt > max(1.0, self._odom_timeout * 3.0):
            self._stable_odom_count = 1
            self._clear_history()
            self._ready_reported = False
            return

        translation, rotation = pose_change(previous_pose, pose)
        derived_linear = translation / dt
        derived_angular = rotation / dt
        twist = message.twist.twist
        reported_linear = math.hypot(
            float(twist.linear.x), float(twist.linear.y)
        )
        reported_angular = abs(float(twist.angular.z))

        reasons = []
        if translation > self._max_translation_jump:
            reasons.append(f"salto={translation:.3f}m")
        if rotation > self._max_yaw_jump:
            reasons.append(f"salto_yaw={rotation:.3f}rad")
        if derived_linear > self._max_linear_speed:
            reasons.append(f"v_pose={derived_linear:.3f}m/s")
        if derived_angular > self._max_angular_speed:
            reasons.append(f"w_pose={derived_angular:.3f}rad/s")
        if reported_linear > self._max_linear_speed:
            reasons.append(f"v_odom={reported_linear:.3f}m/s")
        if reported_angular > self._max_angular_speed:
            reasons.append(f"w_odom={reported_angular:.3f}rad/s")

        if reasons:
            self._odom_anomalies += 1
            self._stable_odom_count = 0
            self._clear_history()
            self._ready_reported = False
            if self._latch_on_anomaly:
                first_latch = not self._latched
                self._latched = True
                if first_latch:
                    self.get_logger().error(
                        "MAPA PROTEGIDO: salto impossivel da odometria ("
                        + ", ".join(reasons)
                        + "). /scan_slam_stable foi travado. Corrija a "
                        "odometria e reinicie a sessao de mapeamento."
                    )
            elif self._odom_anomalies == 1 or self._odom_anomalies % 20 == 0:
                self.get_logger().warning(
                    "Scan SLAM pausado por odometria anormal: "
                    + ", ".join(reasons)
                )
            return

        self._stable_odom_count = min(
            self._stable_odom_count + 1,
            self._stable_odom_required,
        )
        if (
            not self._latched
            and self._stable_odom_count >= self._stable_odom_required
            and not self._ready_reported
        ):
            self._ready_reported = True
            self.get_logger().info(
                "Odometria estavel; iniciando consenso temporal do scan SLAM"
            )

    def _odom_available(self) -> bool:
        if self._latched:
            return False
        if self._last_odom_received is None or self._latest_pose is None:
            return False
        age = time.monotonic() - self._last_odom_received
        if age > self._odom_timeout:
            if not self._stale_reported:
                self._stale_reported = True
                self.get_logger().warning(
                    f"Scan SLAM pausado: /odom atrasou {age:.2f} s"
                )
            self._clear_history()
            return False
        self._stale_reported = False
        return self._stable_odom_count >= self._stable_odom_required

    @staticmethod
    def _geometry_signature(message: LaserScan) -> Tuple:
        return (
            message.header.frame_id,
            len(message.ranges),
            float(message.angle_min),
            float(message.angle_max),
            float(message.angle_increment),
            float(message.range_min),
            float(message.range_max),
        )

    @staticmethod
    def _copy_scan(message: LaserScan, ranges) -> LaserScan:
        output = LaserScan()
        output.header.stamp = message.header.stamp
        output.header.frame_id = message.header.frame_id
        output.angle_min = message.angle_min
        output.angle_max = message.angle_max
        output.angle_increment = message.angle_increment
        output.time_increment = message.time_increment
        output.scan_time = message.scan_time
        output.range_min = message.range_min
        output.range_max = message.range_max
        output.ranges = list(ranges)
        if len(message.intensities) == len(message.ranges):
            output.intensities = list(message.intensities)
        else:
            output.intensities = [0.0] * len(message.ranges)
        return output

    def _on_scan(self, message: LaserScan) -> None:
        self._scans_received += 1
        if not message.ranges or message.angle_increment == 0.0:
            self._scans_blocked += 1
            return
        if not self._odom_available():
            self._scans_blocked += 1
            return

        geometry = self._geometry_signature(message)
        if self._geometry != geometry:
            if self._geometry is not None:
                self._geometry_resets += 1
                self.get_logger().warning(
                    "Geometria do LaserScan mudou; historico temporal reiniciado"
                )
            self._geometry = geometry
            self._clear_history()

        assert self._latest_pose is not None
        if self._history_anchor is None:
            self._history_anchor = self._latest_pose
        else:
            translation, rotation = pose_change(
                self._history_anchor, self._latest_pose
            )
            if (
                translation > self._history_reset_translation
                or rotation > self._history_reset_yaw
            ):
                self._motion_resets += 1
                self._clear_history()
                self._history_anchor = self._latest_pose

        self._history.append(tuple(float(value) for value in message.ranges))
        if len(self._history) < self._history_size:
            self._consensus_waits += 1
            return

        filtered = consensus_ranges(
            list(self._history),
            self._minimum_confirmations,
            self._range_tolerance,
            float(message.range_min),
            float(message.range_max),
        )
        if not any(not math.isnan(value) for value in filtered):
            self._consensus_waits += 1
            return

        self._publisher.publish(self._copy_scan(message, filtered))
        self._published += 1

    def _reset_guard(self, _request, response):
        if self._last_odom_received is None:
            response.success = False
            response.message = "Nao ha /odom para rearmar a protecao."
            return response
        age = time.monotonic() - self._last_odom_received
        if age > self._odom_timeout:
            response.success = False
            response.message = f"/odom esta atrasado ha {age:.2f} s."
            return response

        self._latched = False
        self._last_odom = None
        self._stable_odom_count = 0
        self._ready_reported = False
        self._clear_history()
        response.success = True
        response.message = (
            "Protecao rearmada. Reinicie o SLAM se a pose de odometria mudou."
        )
        self.get_logger().warning(response.message)
        return response

    def _report_status(self) -> None:
        if self._latched:
            state = "BLOQUEADO_SALTO_ODOM"
        elif self._last_odom_received is None:
            state = "AGUARDANDO_ODOM"
        elif self._stable_odom_count < self._stable_odom_required:
            state = "ESTABILIZANDO_ODOM"
        elif len(self._history) < self._history_size:
            state = "FORMANDO_CONSENSO"
        else:
            state = "ATIVO"
        self.get_logger().info(
            "Filtro SLAM: "
            f"estado={state}, recebidos={self._scans_received}, "
            f"publicados={self._published}, bloqueados={self._scans_blocked}, "
            f"anomalias_odom={self._odom_anomalies}, "
            f"resets_movimento={self._motion_resets}"
        )


def main(args: Sequence[str] = None) -> None:
    rclpy.init(args=args)
    node = SlamScanFilter()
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
