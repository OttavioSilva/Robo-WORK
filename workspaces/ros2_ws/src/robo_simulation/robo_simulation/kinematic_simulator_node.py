"""Substitui Arduino, motores, encoders e LiDAR por um mundo virtual 2D."""

import math
import random
import time
from typing import Sequence

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Float32MultiArray, Int16MultiArray, Int64MultiArray, UInt16
from std_srvs.srv import SetBool, Trigger

from robo_simulation.core import (
    Box,
    MecanumKinematics,
    Pose2D,
    RectangleFootprint,
    World2D,
    boxes_from_flat,
    integrate_pose,
    move_toward,
)


WHEEL_NAMES = (
    "front_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
)


class KinematicSimulator(Node):
    """Simulador deterministico com falhas controladas para diagnostico."""

    def __init__(self) -> None:
        super().__init__("kinematic_simulator")

        self.declare_parameter("world_name", "simulation_padrao")
        self.declare_parameter("command_topic", "/sim/cmd_vel")
        self.declare_parameter("wheel_speeds_topic", "/wheel_speeds")
        self.declare_parameter("scan_topic", "/scan_raw")
        self.declare_parameter("ground_truth_topic", "/ground_truth/odom")
        self.declare_parameter("update_rate_hz", 100.0)
        self.declare_parameter("wheel_publish_rate_hz", 20.0)
        self.declare_parameter("state_publish_rate_hz", 20.0)
        self.declare_parameter("scan_publish_rate_hz", 8.0)
        self.declare_parameter("command_timeout_s", 0.60)
        self.declare_parameter("wheel_radius_m", 0.055)
        self.declare_parameter("robot_length_m", 0.551)
        self.declare_parameter("robot_width_m", 0.430)
        self.declare_parameter(
            "wheel_speed_scales", [1.9961, 1.7802, 1.7499, 2.0476]
        )
        self.declare_parameter("encoder_scale_errors", [1.0, 1.0, 1.0, 1.0])
        self.declare_parameter("encoder_noise_std_rad_s", 0.0)
        self.declare_parameter("encoder_pulses_per_revolution", 194.0)
        self.declare_parameter("maximum_velocity_x_mps", 0.30)
        self.declare_parameter("maximum_velocity_y_mps", 0.30)
        self.declare_parameter("maximum_velocity_yaw_rad_s", 1.0)
        self.declare_parameter("maximum_acceleration_x_mps2", 0.50)
        self.declare_parameter("maximum_acceleration_y_mps2", 0.50)
        self.declare_parameter("maximum_acceleration_yaw_rad_s2", 1.5)
        self.declare_parameter("start_pose", [0.0, 0.0, 0.0])
        # Corresponde ao footprint Nav2 (0,30 x 0,34 m) mais 0,02 m
        # de padding em cada lado.
        self.declare_parameter("collision_half_length_m", 0.32)
        self.declare_parameter("collision_half_width_m", 0.36)
        self.declare_parameter("room_bounds", [-3.0, 3.0, -3.0, 3.0])
        self.declare_parameter(
            "obstacle_boxes",
            [
                1.65, 0.95, 0.50, 0.70,
                -1.30, 1.45, 0.60, 0.45,
                0.40, -1.70, 1.10, 0.35,
            ],
        )
        self.declare_parameter("lidar_x_m", 0.2755)
        self.declare_parameter("lidar_y_m", 0.005)
        self.declare_parameter("scan_count", 180)
        self.declare_parameter("scan_angle_min_rad", -math.pi)
        self.declare_parameter("scan_angle_increment_rad", math.radians(2.0))
        self.declare_parameter("scan_range_min_m", 0.08)
        self.declare_parameter("scan_range_max_m", 6.0)
        self.declare_parameter("scan_noise_std_m", 0.003)
        self.declare_parameter("raw_scan_inverted", True)
        self.declare_parameter("delayed_scan_seconds", 1.50)
        self.declare_parameter("fault_spike_linear_mps", 0.60)
        self.declare_parameter("random_seed", 20260827)

        self._wheel_scales = self._four_values("wheel_speed_scales")
        self._encoder_errors = self._four_values("encoder_scale_errors")
        self._kinematics = MecanumKinematics(
            float(self.get_parameter("wheel_radius_m").value),
            float(self.get_parameter("robot_length_m").value),
            float(self.get_parameter("robot_width_m").value),
        )
        start = list(self.get_parameter("start_pose").value)
        if len(start) != 3:
            raise ValueError("start_pose deve conter x, y e yaw")
        self._start_pose = Pose2D(*(float(value) for value in start))
        self._pose = self._start_pose
        self._footprint = RectangleFootprint(
            float(self.get_parameter("collision_half_length_m").value),
            float(self.get_parameter("collision_half_width_m").value),
        )

        room_values = [
            float(value) for value in self.get_parameter("room_bounds").value
        ]
        if len(room_values) != 4:
            raise ValueError("room_bounds deve conter min_x, max_x, min_y, max_y")
        room = Box(room_values[0], room_values[1], room_values[2], room_values[3])
        obstacles = boxes_from_flat(self.get_parameter("obstacle_boxes").value)
        self._world = World2D(room, obstacles)
        if not self._world.footprint_is_free(self._pose, self._footprint):
            raise ValueError("A pose inicial esta em colisao")

        self._random = random.Random(int(self.get_parameter("random_seed").value))
        self._target = [0.0, 0.0, 0.0]
        self._velocity = [0.0, 0.0, 0.0]
        self._wheel_positions = [0.0, 0.0, 0.0, 0.0]
        self._last_command_wall = time.monotonic()
        self._last_update_wall = time.monotonic()
        self._wheel_elapsed = 0.0
        self._state_elapsed = 0.0
        self._scan_elapsed = 0.0
        self._wheel_dropout = False
        self._scan_delay = False
        self._inject_spike = False
        self._collision_reported = False

        command_topic = str(self.get_parameter("command_topic").value)
        wheel_topic = str(self.get_parameter("wheel_speeds_topic").value)
        scan_topic = str(self.get_parameter("scan_topic").value)
        ground_truth_topic = str(self.get_parameter("ground_truth_topic").value)

        self._wheel_pub = self.create_publisher(Float32MultiArray, wheel_topic, 20)
        self._ticks_pub = self.create_publisher(Int64MultiArray, "/wheel_ticks", 20)
        self._pwm_pub = self.create_publisher(Int16MultiArray, "/motor_pwm", 20)
        self._status_pub = self.create_publisher(UInt16, "/base_status", 20)
        self._scan_pub = self.create_publisher(LaserScan, scan_topic, 10)
        self._ground_truth_pub = self.create_publisher(
            Odometry, ground_truth_topic, 20
        )
        self._joint_pub = self.create_publisher(JointState, "/joint_states", 20)
        self._imu_pub = self.create_publisher(Imu, "/imu/data_raw", 20)
        self.create_subscription(Twist, command_topic, self._on_command, 20)

        self.create_service(
            Trigger, "/simulation/inject_odom_spike", self._inject_odom_spike
        )
        self.create_service(
            SetBool, "/simulation/set_wheel_dropout", self._set_wheel_dropout
        )
        self.create_service(
            SetBool, "/simulation/set_scan_delay", self._set_scan_delay
        )

        update_rate = self._positive_rate("update_rate_hz")
        self._wheel_period = 1.0 / self._positive_rate("wheel_publish_rate_hz")
        self._state_period = 1.0 / self._positive_rate("state_publish_rate_hz")
        self._scan_period = 1.0 / self._positive_rate("scan_publish_rate_hz")
        self.create_timer(1.0 / update_rate, self._update)
        self.get_logger().info(
            "SIMULACAO SEGURA: Arduino ausente; "
            f"{command_topic} controla somente o robo virtual; "
            f"ambiente={self.get_parameter('world_name').value}"
        )

    def _four_values(self, name: str) -> list[float]:
        values = [float(value) for value in self.get_parameter(name).value]
        if len(values) != 4:
            raise ValueError(f"{name} deve conter FL, FR, RL e RR")
        return values

    def _positive_rate(self, name: str) -> float:
        value = float(self.get_parameter(name).value)
        if value <= 0.0:
            raise ValueError(f"{name} deve ser positivo")
        return value

    @staticmethod
    def _clamp(value: float, maximum: float) -> float:
        return min(max(value, -abs(maximum)), abs(maximum))

    def _on_command(self, message: Twist) -> None:
        self._target = [
            self._clamp(
                float(message.linear.x),
                float(self.get_parameter("maximum_velocity_x_mps").value),
            ),
            self._clamp(
                float(message.linear.y),
                float(self.get_parameter("maximum_velocity_y_mps").value),
            ),
            self._clamp(
                float(message.angular.z),
                float(self.get_parameter("maximum_velocity_yaw_rad_s").value),
            ),
        ]
        self._last_command_wall = time.monotonic()

    def _update(self) -> None:
        now_wall = time.monotonic()
        dt = min(max(now_wall - self._last_update_wall, 0.0), 0.10)
        self._last_update_wall = now_wall
        if dt <= 0.0:
            return

        if now_wall - self._last_command_wall > float(
            self.get_parameter("command_timeout_s").value
        ):
            self._target = [0.0, 0.0, 0.0]

        accelerations = (
            float(self.get_parameter("maximum_acceleration_x_mps2").value),
            float(self.get_parameter("maximum_acceleration_y_mps2").value),
            float(self.get_parameter("maximum_acceleration_yaw_rad_s2").value),
        )
        self._velocity = [
            move_toward(current, target, acceleration * dt)
            for current, target, acceleration in zip(
                self._velocity, self._target, accelerations
            )
        ]

        proposed = integrate_pose(self._pose, *self._velocity, dt)
        if self._world.footprint_is_free(proposed, self._footprint):
            self._pose = proposed
            self._collision_reported = False
        else:
            rotation_only = integrate_pose(
                self._pose, 0.0, 0.0, self._velocity[2], dt
            )
            rotation_is_free = self._world.footprint_is_free(
                rotation_only, self._footprint
            )
            if rotation_is_free:
                self._pose = rotation_only
            else:
                self._velocity[2] = 0.0
            self._velocity[0] = 0.0
            self._velocity[1] = 0.0
            if not self._collision_reported:
                self.get_logger().warning(
                    "Colisao virtual impediu o movimento da base"
                )
                self._collision_reported = True

        ideal_wheels = self._kinematics.wheels_from_body(*self._velocity)
        for index, angular_speed in enumerate(ideal_wheels):
            self._wheel_positions[index] += angular_speed * dt

        self._wheel_elapsed += dt
        self._state_elapsed += dt
        self._scan_elapsed += dt
        if self._wheel_elapsed >= self._wheel_period:
            self._wheel_elapsed %= self._wheel_period
            self._publish_wheels()
        if self._state_elapsed >= self._state_period:
            self._state_elapsed %= self._state_period
            self._publish_state(ideal_wheels)
        if self._scan_elapsed >= self._scan_period:
            self._scan_elapsed %= self._scan_period
            self._publish_scan()

    def _publish_wheels(self) -> None:
        if self._wheel_dropout:
            return
        if self._inject_spike:
            raw = self._kinematics.raw_feedback_from_body(
                float(self.get_parameter("fault_spike_linear_mps").value),
                0.0,
                0.0,
                self._wheel_scales,
            )
            self._inject_spike = False
            self.get_logger().warning("Falha injetada na proxima odometria")
        else:
            raw = self._kinematics.raw_feedback_from_body(
                *self._velocity, self._wheel_scales
            )

        noise_std = float(self.get_parameter("encoder_noise_std_rad_s").value)
        message = Float32MultiArray()
        message.data = [
            float(value * error + self._random.gauss(0.0, noise_std))
            for value, error in zip(raw, self._encoder_errors)
        ]
        self._wheel_pub.publish(message)

    def _publish_state(self, ideal_wheels: Sequence[float]) -> None:
        stamp = self.get_clock().now().to_msg()
        ground_truth = Odometry()
        ground_truth.header.stamp = stamp
        ground_truth.header.frame_id = "sim_world"
        ground_truth.child_frame_id = "base_link_ground_truth"
        ground_truth.pose.pose.position.x = self._pose.x
        ground_truth.pose.pose.position.y = self._pose.y
        ground_truth.pose.pose.orientation.z = math.sin(self._pose.yaw * 0.5)
        ground_truth.pose.pose.orientation.w = math.cos(self._pose.yaw * 0.5)
        ground_truth.twist.twist.linear.x = self._velocity[0]
        ground_truth.twist.twist.linear.y = self._velocity[1]
        ground_truth.twist.twist.angular.z = self._velocity[2]
        self._ground_truth_pub.publish(ground_truth)

        joints = JointState()
        joints.header.stamp = stamp
        joints.name = list(WHEEL_NAMES)
        joints.position = list(self._wheel_positions)
        joints.velocity = list(ideal_wheels)
        self._joint_pub.publish(joints)

        pulses = float(
            self.get_parameter("encoder_pulses_per_revolution").value
        )
        ticks = Int64MultiArray()
        ticks.data = [
            round(position * pulses / (2.0 * math.pi))
            for position in self._wheel_positions
        ]
        self._ticks_pub.publish(ticks)

        maximum = max((abs(value) for value in ideal_wheels), default=0.0)
        pwm = Int16MultiArray()
        if maximum < 1.0e-9:
            pwm.data = [0, 0, 0, 0]
        else:
            pwm.data = [round(180.0 * value / maximum) for value in ideal_wheels]
        self._pwm_pub.publish(pwm)

        status = UInt16()
        status.data = 3
        self._status_pub.publish(status)

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = "imu_link"
        imu.orientation_covariance[0] = -1.0
        imu.angular_velocity.z = self._velocity[2]
        self._imu_pub.publish(imu)

    def _publish_scan(self) -> None:
        now = self.get_clock().now()
        if self._scan_delay:
            delay_ns = int(
                float(self.get_parameter("delayed_scan_seconds").value) * 1.0e9
            )
            stamp = Time(nanoseconds=max(0, now.nanoseconds - delay_ns)).to_msg()
        else:
            stamp = now.to_msg()

        count = int(self.get_parameter("scan_count").value)
        angle_min = float(self.get_parameter("scan_angle_min_rad").value)
        angle_increment = float(
            self.get_parameter("scan_angle_increment_rad").value
        )
        range_min = float(self.get_parameter("scan_range_min_m").value)
        range_max = float(self.get_parameter("scan_range_max_m").value)
        inverted = bool(self.get_parameter("raw_scan_inverted").value)
        noise_std = float(self.get_parameter("scan_noise_std_m").value)

        lidar_x_body = float(self.get_parameter("lidar_x_m").value)
        lidar_y_body = float(self.get_parameter("lidar_y_m").value)
        cosine = math.cos(self._pose.yaw)
        sine = math.sin(self._pose.yaw)
        origin_x = self._pose.x + lidar_x_body * cosine - lidar_y_body * sine
        origin_y = self._pose.y + lidar_x_body * sine + lidar_y_body * cosine

        ranges = []
        for index in range(count):
            sensor_angle = angle_min + index * angle_increment
            robot_angle = -sensor_angle if inverted else sensor_angle
            distance = self._world.raycast(
                origin_x,
                origin_y,
                self._pose.yaw + robot_angle,
                range_min,
                range_max,
            )
            if math.isfinite(distance) and noise_std > 0.0:
                distance = min(
                    range_max,
                    max(range_min, distance + self._random.gauss(0.0, noise_std)),
                )
            ranges.append(distance)

        message = LaserScan()
        message.header.stamp = stamp
        message.header.frame_id = "laser_raw"
        message.angle_min = angle_min
        message.angle_increment = angle_increment
        message.angle_max = angle_min + (count - 1) * angle_increment
        message.range_min = range_min
        message.range_max = range_max
        message.scan_time = self._scan_period
        message.time_increment = self._scan_period / max(count, 1)
        message.ranges = ranges
        message.intensities = [0.0] * count
        self._scan_pub.publish(message)

    def _inject_odom_spike(self, _request, response):
        self._inject_spike = True
        response.success = True
        response.message = "Proxima amostra simulara vx=0.60 m/s."
        return response

    def _set_wheel_dropout(self, request, response):
        self._wheel_dropout = bool(request.data)
        response.success = True
        response.message = (
            "/wheel_speeds interrompido."
            if self._wheel_dropout
            else "/wheel_speeds restabelecido."
        )
        return response

    def _set_scan_delay(self, request, response):
        self._scan_delay = bool(request.data)
        response.success = True
        response.message = (
            "Scan com timestamp atrasado."
            if self._scan_delay
            else "Timestamp normal do scan restabelecido."
        )
        return response


def main(args: Sequence[str] = None) -> None:
    rclpy.init(args=args)
    node = KinematicSimulator()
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
