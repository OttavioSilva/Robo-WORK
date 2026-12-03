"""Publica no RViz o que o Nav2 planejou, escolheu e executou."""

import math
from collections import Counter
from copy import deepcopy
from typing import Optional, Tuple

import rclpy
from dwb_msgs.msg import LocalPlanEvaluation
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray


def yaw_from_pose(pose) -> float:
    """Extrai o yaw de um quaternion normalizado."""
    quaternion = pose.orientation
    sin_yaw = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y
    )
    cos_yaw = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z
    )
    return math.atan2(sin_yaw, cos_yaw)


def shortest_angle(first: float, second: float) -> float:
    """Diferenca angular absoluta no intervalo [0, pi]."""
    return abs(math.atan2(math.sin(first - second), math.cos(first - second)))


class DecisionMonitor(Node):
    """Resume as decisoes do DWB e registra o caminho real do robo."""

    def __init__(self) -> None:
        super().__init__("decision_monitor")

        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("global_plan_topic", "/plan")
        self.declare_parameter("evaluation_topic", "/evaluation")
        self.declare_parameter("controller_cmd_topic", "/cmd_vel_nav")
        self.declare_parameter("output_cmd_topic", "/cmd_vel")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("minimum_translation", 0.01)
        self.declare_parameter("minimum_rotation", 0.05)
        self.declare_parameter("maximum_path_points", 5000)
        self.declare_parameter("command_arrow_scale", 4.0)
        self.declare_parameter("stale_timeout", 0.75)
        self.declare_parameter("evaluation_log_period", 1.0)

        self._base_frame = str(self.get_parameter("base_frame").value)
        self._minimum_translation = float(
            self.get_parameter("minimum_translation").value
        )
        self._minimum_rotation = float(
            self.get_parameter("minimum_rotation").value
        )
        self._maximum_path_points = int(
            self.get_parameter("maximum_path_points").value
        )
        self._command_arrow_scale = float(
            self.get_parameter("command_arrow_scale").value
        )
        self._stale_timeout = float(
            self.get_parameter("stale_timeout").value
        )
        self._evaluation_log_period = float(
            self.get_parameter("evaluation_log_period").value
        )

        transient_qos = QoSProfile(depth=1)
        transient_qos.reliability = ReliabilityPolicy.RELIABLE
        transient_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        live_qos = QoSProfile(depth=10)
        live_qos.reliability = ReliabilityPolicy.RELIABLE

        self._trail_publisher = self.create_publisher(
            Path, "/debug/executed_path", transient_qos
        )
        self._mission_publisher = self.create_publisher(
            MarkerArray, "/debug/mission_markers", transient_qos
        )
        self._command_publisher = self.create_publisher(
            MarkerArray, "/debug/command_markers", live_qos
        )
        self._decision_publisher = self.create_publisher(
            MarkerArray, "/debug/decision_text", live_qos
        )

        self.create_subscription(
            Odometry,
            str(self.get_parameter("odom_topic").value),
            self._on_odometry,
            live_qos,
        )
        self.create_subscription(
            Path,
            str(self.get_parameter("global_plan_topic").value),
            self._on_global_plan,
            live_qos,
        )
        self.create_subscription(
            LocalPlanEvaluation,
            str(self.get_parameter("evaluation_topic").value),
            self._on_evaluation,
            live_qos,
        )
        self.create_subscription(
            Twist,
            str(self.get_parameter("controller_cmd_topic").value),
            self._on_controller_command,
            live_qos,
        )
        self.create_subscription(
            Twist,
            str(self.get_parameter("output_cmd_topic").value),
            self._on_output_command,
            live_qos,
        )

        self.create_service(Trigger, "/debug/reset_trace", self._reset_trace)
        self.create_timer(0.2, self._publish_live_markers)

        self._home: Optional[PoseStamped] = None
        self._goal: Optional[PoseStamped] = None
        self._last_recorded_pose: Optional[PoseStamped] = None
        self._last_recorded_yaw = 0.0
        self._trail = Path()
        self._decision_text = "DWB: aguardando uma meta"
        self._evaluation_time = None
        self._last_evaluation_log_time = None
        self._controller_command = Twist()
        self._controller_command_time = None
        self._output_command = Twist()
        self._output_command_time = None

        self.get_logger().info(
            "Monitor visual iniciado: origem, meta, trilha, comandos e DWB"
        )

    def _now_seconds(self) -> float:
        return self.get_clock().now().nanoseconds / 1_000_000_000.0

    @staticmethod
    def _pose_from_odometry(message: Odometry) -> PoseStamped:
        pose = PoseStamped()
        pose.header = deepcopy(message.header)
        pose.pose = deepcopy(message.pose.pose)
        return pose

    def _on_odometry(self, message: Odometry) -> None:
        pose = self._pose_from_odometry(message)
        if not pose.header.frame_id:
            pose.header.frame_id = "odom"

        if self._home is None:
            self._home = deepcopy(pose)
            self._trail.header.frame_id = pose.header.frame_id
            self._last_recorded_pose = deepcopy(pose)
            self._last_recorded_yaw = yaw_from_pose(pose.pose)
            self._trail.poses = [deepcopy(pose)]
            self._trail.header.stamp = pose.header.stamp
            self._trail_publisher.publish(self._trail)
            self._publish_mission_markers()
            self.get_logger().info(
                "Origem do teste registrada em (%.3f, %.3f)"
                % (pose.pose.position.x, pose.pose.position.y)
            )
            return

        if self._last_recorded_pose is None:
            return

        previous = self._last_recorded_pose.pose.position
        current = pose.pose.position
        translation = math.hypot(current.x - previous.x, current.y - previous.y)
        current_yaw = yaw_from_pose(pose.pose)
        rotation = shortest_angle(current_yaw, self._last_recorded_yaw)
        if (
            translation < self._minimum_translation
            and rotation < self._minimum_rotation
        ):
            return

        self._trail.poses.append(deepcopy(pose))
        if len(self._trail.poses) > self._maximum_path_points:
            self._trail.poses = self._trail.poses[-self._maximum_path_points :]
        self._trail.header.frame_id = pose.header.frame_id
        self._trail.header.stamp = pose.header.stamp
        self._last_recorded_pose = deepcopy(pose)
        self._last_recorded_yaw = current_yaw
        self._trail_publisher.publish(self._trail)

    def _on_global_plan(self, message: Path) -> None:
        if not message.poses:
            return
        self._goal = deepcopy(message.poses[-1])
        if not self._goal.header.frame_id:
            self._goal.header.frame_id = message.header.frame_id
        self._publish_mission_markers()

    def _on_evaluation(self, message: LocalPlanEvaluation) -> None:
        total = len(message.twists)
        valid_indices = [
            index
            for index, trajectory in enumerate(message.twists)
            if trajectory.total >= 0.0
        ]
        invalid_indices = [
            index
            for index, trajectory in enumerate(message.twists)
            if trajectory.total < 0.0
        ]

        rejection_reasons = Counter()
        for index in invalid_indices:
            scores = message.twists[index].scores
            reason = scores[0].name if scores else "desconhecido"
            rejection_reasons[reason.split("::")[-1]] += 1

        lines = [
            "DWB: %d candidatos | %d validos | %d rejeitados"
            % (total, len(valid_indices), len(invalid_indices))
        ]

        best_index = int(message.best_index)
        if 0 <= best_index < total and message.twists[best_index].total >= 0.0:
            best = message.twists[best_index]
            velocity = best.traj.velocity
            lines.append(
                "escolhido: vx=%+.3f  vy=%+.3f  wz=%+.3f"
                % (velocity.x, velocity.y, velocity.theta)
            )
            contributions = []
            for score in best.scores:
                contribution = float(score.scale) * float(score.raw_score)
                contributions.append(
                    (abs(contribution), score.name.split("::")[-1], contribution)
                )
            contributions.sort(reverse=True)
            if contributions:
                summary = ", ".join(
                    "%s=%.2f" % (name, value)
                    for _, name, value in contributions[:3]
                )
                lines.append("maiores custos: " + summary)

        if rejection_reasons:
            reasons = ", ".join(
                "%s=%d" % item for item in rejection_reasons.most_common(3)
            )
            lines.append("rejeicoes: " + reasons)

        self._decision_text = "\n".join(lines)
        self._evaluation_time = self._now_seconds()
        if (
            self._evaluation_log_period > 0.0
            and (
                self._last_evaluation_log_time is None
                or self._evaluation_time - self._last_evaluation_log_time
                >= self._evaluation_log_period
            )
        ):
            self.get_logger().info(
                "DWB AVALIACAO | "
                + self._decision_text.replace("\n", " | ")
            )
            self._last_evaluation_log_time = self._evaluation_time

    def _on_controller_command(self, message: Twist) -> None:
        self._controller_command = deepcopy(message)
        self._controller_command_time = self._now_seconds()

    def _on_output_command(self, message: Twist) -> None:
        self._output_command = deepcopy(message)
        self._output_command_time = self._now_seconds()

    def _fresh_twist(self, message: Twist, received_at) -> Twist:
        if received_at is None:
            return Twist()
        if self._now_seconds() - received_at > self._stale_timeout:
            return Twist()
        return message

    @staticmethod
    def _set_color(marker: Marker, red: float, green: float, blue: float) -> None:
        marker.color.r = red
        marker.color.g = green
        marker.color.b = blue
        marker.color.a = 1.0

    def _base_marker(self, marker_id: int, namespace: str, marker_type: int) -> Marker:
        marker = Marker()
        marker.header.frame_id = self._base_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.lifetime = Duration(seconds=0.4).to_msg()
        return marker

    def _command_arrow(
        self,
        marker_id: int,
        namespace: str,
        command: Twist,
        color: Tuple[float, float, float],
        height: float,
    ) -> Marker:
        marker = self._base_marker(marker_id, namespace, Marker.ARROW)
        magnitude = math.hypot(command.linear.x, command.linear.y)
        if magnitude < 1e-5:
            marker.action = Marker.DELETE
            return marker

        start = Point(x=0.0, y=0.0, z=height)
        end = Point(
            x=command.linear.x * self._command_arrow_scale,
            y=command.linear.y * self._command_arrow_scale,
            z=height,
        )
        marker.points = [start, end]
        marker.scale.x = 0.025
        marker.scale.y = 0.07
        marker.scale.z = 0.08
        self._set_color(marker, *color)
        return marker

    def _publish_live_markers(self) -> None:
        controller = self._fresh_twist(
            self._controller_command, self._controller_command_time
        )
        output = self._fresh_twist(
            self._output_command, self._output_command_time
        )

        markers = MarkerArray()
        markers.markers.append(
            self._command_arrow(
                0, "cmd_nav", controller, (0.1, 0.5, 1.0), 0.18
            )
        )
        markers.markers.append(
            self._command_arrow(
                0, "cmd_output", output, (1.0, 0.1, 0.8), 0.24
            )
        )

        command_text = self._base_marker(0, "cmd_text", Marker.TEXT_VIEW_FACING)
        command_text.pose.position.x = -0.35
        command_text.pose.position.y = -0.55
        command_text.pose.position.z = 0.45
        command_text.scale.z = 0.11
        command_text.text = (
            "azul cmd_nav: x=%+.3f y=%+.3f z=%+.3f\n"
            "rosa cmd_saida: x=%+.3f y=%+.3f z=%+.3f"
            % (
                controller.linear.x,
                controller.linear.y,
                controller.angular.z,
                output.linear.x,
                output.linear.y,
                output.angular.z,
            )
        )
        self._set_color(command_text, 1.0, 1.0, 1.0)
        markers.markers.append(command_text)
        self._command_publisher.publish(markers)

        decision = self._base_marker(0, "dwb_decision", Marker.TEXT_VIEW_FACING)
        decision.pose.position.x = -0.35
        decision.pose.position.y = 0.55
        decision.pose.position.z = 0.45
        decision.scale.z = 0.11
        evaluation_is_stale = (
            self._evaluation_time is None
            or self._now_seconds() - self._evaluation_time > 1.0
        )
        rotating_without_translation = (
            math.hypot(controller.linear.x, controller.linear.y) < 0.005
            and abs(controller.angular.z) >= 0.005
        )
        if rotating_without_translation and evaluation_is_stale:
            decision.text = (
                "ROTATION SHIM: alinhamento angular\n"
                "wz=%+.3f rad/s\n"
                "inicio da rota ou orientacao final"
                % controller.angular.z
            )
        elif evaluation_is_stale:
            decision.text = "DWB: aguardando uma meta"
        else:
            decision.text = self._decision_text
        self._set_color(decision, 0.95, 0.95, 0.2)
        self._decision_publisher.publish(MarkerArray(markers=[decision]))

    def _publish_mission_markers(self) -> None:
        markers = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        if self._home is not None:
            home = Marker()
            home.header.frame_id = self._home.header.frame_id
            home.header.stamp = stamp
            home.ns = "mission"
            home.id = 0
            home.type = Marker.CYLINDER
            home.action = Marker.ADD
            home.pose = deepcopy(self._home.pose)
            home.pose.position.z = 0.025
            home.scale.x = 0.20
            home.scale.y = 0.20
            home.scale.z = 0.05
            self._set_color(home, 0.1, 0.45, 1.0)
            markers.markers.append(home)

            home_text = deepcopy(home)
            home_text.id = 1
            home_text.type = Marker.TEXT_VIEW_FACING
            home_text.pose.position.z = 0.28
            home_text.scale.x = 0.0
            home_text.scale.y = 0.0
            home_text.scale.z = 0.13
            home_text.text = "ORIGEM / RETORNO"
            markers.markers.append(home_text)

        if self._goal is not None:
            goal = Marker()
            goal.header.frame_id = self._goal.header.frame_id
            goal.header.stamp = stamp
            goal.ns = "mission"
            goal.id = 2
            goal.type = Marker.ARROW
            goal.action = Marker.ADD
            goal.pose = deepcopy(self._goal.pose)
            goal.pose.position.z = 0.05
            goal.scale.x = 0.35
            goal.scale.y = 0.08
            goal.scale.z = 0.08
            self._set_color(goal, 1.0, 0.55, 0.05)
            markers.markers.append(goal)

            goal_text = deepcopy(goal)
            goal_text.id = 3
            goal_text.type = Marker.TEXT_VIEW_FACING
            goal_text.pose.position.z = 0.30
            goal_text.scale.x = 0.0
            goal_text.scale.y = 0.0
            goal_text.scale.z = 0.13
            goal_text.text = "META"
            markers.markers.append(goal_text)

        if markers.markers:
            self._mission_publisher.publish(markers)

    def _reset_trace(self, _request, response):
        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        self._mission_publisher.publish(MarkerArray(markers=[delete_all]))

        self._home = None
        self._goal = None
        self._last_recorded_pose = None
        self._trail = Path()
        self._trail_publisher.publish(self._trail)
        response.success = True
        response.message = "Trilha apagada; a proxima odometria sera a nova origem"
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DecisionMonitor()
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
