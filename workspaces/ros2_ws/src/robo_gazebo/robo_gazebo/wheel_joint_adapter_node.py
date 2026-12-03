"""Converte JointState do Gazebo no contrato real de /wheel_speeds."""

import math
import time
from typing import Sequence

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import Trigger

from .wheel_feedback import firmware_like_feedback, ordered_joint_values


class WheelJointAdapter(Node):
    """Publica FL, FR, RL e RR a 20 Hz, sem qualquer comando de motor."""

    def __init__(self) -> None:
        super().__init__("gazebo_wheel_adapter")
        self.declare_parameter("joint_state_topic", "/joint_states")
        self.declare_parameter("wheel_speeds_topic", "/wheel_speeds")
        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("input_timeout_s", 0.5)
        self.declare_parameter(
            "wheel_speed_scales", [1.9961, 1.7802, 1.7499, 2.0476]
        )

        joint_topic = str(self.get_parameter("joint_state_topic").value)
        output_topic = str(self.get_parameter("wheel_speeds_topic").value)
        rate = float(self.get_parameter("publish_rate_hz").value)
        self._timeout = float(self.get_parameter("input_timeout_s").value)
        self._scales = [
            float(value)
            for value in self.get_parameter("wheel_speed_scales").value
        ]
        if joint_topic != "/joint_states" or output_topic != "/wheel_speeds":
            raise ValueError(
                "Este gate aceita somente /joint_states -> /wheel_speeds"
            )
        if len(self._scales) != 4:
            raise ValueError("wheel_speed_scales deve conter quatro valores")
        if not math.isfinite(rate) or rate <= 0.0:
            raise ValueError("publish_rate_hz deve ser finito e positivo")
        if not math.isfinite(self._timeout) or self._timeout <= 0.0:
            raise ValueError("input_timeout_s deve ser finito e positivo")

        self._latest_ideal = None
        self._latest_raw = None
        self._last_input = None
        self._messages = 0
        self._last_warning = 0.0
        self._publisher = self.create_publisher(
            Float32MultiArray, output_topic, 20
        )
        self.create_subscription(JointState, joint_topic, self._on_joint, 50)
        self.create_service(
            Trigger, "/gazebo_wheel_adapter/status", self._on_status
        )
        self.create_timer(1.0 / rate, self._publish)
        self.get_logger().info(
            "Adaptador aguardando /joint_states; saida isolada /wheel_speeds"
        )

    def _on_joint(self, message: JointState) -> None:
        if len(message.velocity) != len(message.name):
            return
        try:
            ideal = ordered_joint_values(message.name, message.velocity)
            raw = firmware_like_feedback(ideal, self._scales)
        except ValueError as error:
            now = time.monotonic()
            if now - self._last_warning > 2.0:
                self.get_logger().warning(str(error))
                self._last_warning = now
            return
        self._latest_ideal = ideal
        self._latest_raw = raw
        self._last_input = time.monotonic()

    def _is_fresh(self) -> bool:
        return (
            self._latest_raw is not None
            and self._last_input is not None
            and time.monotonic() - self._last_input <= self._timeout
        )

    def _publish(self) -> None:
        if not self._is_fresh():
            return
        message = Float32MultiArray()
        message.data = list(self._latest_raw)
        self._publisher.publish(message)
        self._messages += 1

    def _on_status(self, _request, response):
        response.success = self._is_fresh()
        if not response.success:
            response.message = "/joint_states ausente ou atrasado"
            return response
        ideal = ", ".join(f"{value:.3f}" for value in self._latest_ideal)
        raw = ", ".join(f"{value:.3f}" for value in self._latest_raw)
        response.message = (
            f"mensagens_publicadas={self._messages}; "
            f"juntas_rad_s=[{ideal}]; wheel_speeds=[{raw}]"
        )
        return response


def main(args: Sequence[str] = None) -> None:
    rclpy.init(args=args)
    node = WheelJointAdapter()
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
