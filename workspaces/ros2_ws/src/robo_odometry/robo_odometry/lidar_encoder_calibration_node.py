import json
import math
import statistics
import time
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int64MultiArray, String
from std_srvs.srv import Trigger


class LidarEncoderCalibration(Node):
    """Calibra pulsos por volta usando uma parede frontal como referencia."""

    def __init__(self):
        super().__init__("lidar_encoder_calibration")
        self.declare_parameter("central_half_angle_deg", 5.0)
        self.declare_parameter("command_speed_m_s", 0.04)
        self.declare_parameter("drive_duration_s", 0.8)
        self.declare_parameter("settle_duration_s", 1.0)
        self.declare_parameter("minimum_initial_wall_m", 0.80)
        self.declare_parameter("minimum_displacement_m", 0.03)
        self.declare_parameter("maximum_displacement_m", 0.35)
        self.declare_parameter("wheel_radius_m", 0.055)
        self.declare_parameter("firmware_ppr", 3360.0)

        self.scan_samples = deque(maxlen=12)
        self.latest_ticks = None
        self.last_scan_time = 0.0
        self.last_ticks_time = 0.0
        self.state = "idle"
        self.state_started = 0.0
        self.initial_distance = None
        self.initial_ticks = None

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.result_pub = self.create_publisher(String, "/calibration/result", 10)
        self.create_subscription(LaserScan, "/scan_front", self.on_scan, 10)
        self.create_subscription(Int64MultiArray, "/wheel_ticks", self.on_ticks, 10)
        self.create_service(Trigger, "/calibration/start", self.on_start)
        self.create_service(Trigger, "/calibration/stop", self.on_stop)
        self.create_timer(0.05, self.update)
        self.get_logger().info(
            "Calibrador pronto. Robo parado e perpendicular a uma parede."
        )

    def on_scan(self, msg):
        half = math.radians(float(self.get_parameter("central_half_angle_deg").value))
        values = []
        for index, distance in enumerate(msg.ranges):
            if not math.isfinite(distance):
                continue
            if distance < msg.range_min or distance > msg.range_max:
                continue
            angle = msg.angle_min + index * msg.angle_increment
            angle = math.atan2(math.sin(angle), math.cos(angle))
            if abs(angle) <= half:
                values.append(float(distance))
        if len(values) >= 3:
            self.scan_samples.append(statistics.median(values))
            self.last_scan_time = time.monotonic()

    def on_ticks(self, msg):
        if len(msg.data) == 4:
            self.latest_ticks = [int(value) for value in msg.data]
            self.last_ticks_time = time.monotonic()

    def current_distance(self):
        if len(self.scan_samples) < 4:
            return None
        return statistics.median(self.scan_samples)

    def sensors_fresh(self):
        now = time.monotonic()
        return (
            self.latest_ticks is not None
            and now - self.last_scan_time < 0.5
            and now - self.last_ticks_time < 0.5
        )

    def publish_stop(self):
        self.cmd_pub.publish(Twist())

    def abort(self, reason):
        self.publish_stop()
        self.state = "idle"
        self.get_logger().error(f"Calibracao abortada: {reason}")

    def on_start(self, request, response):
        del request
        if self.state != "idle":
            response.success = False
            response.message = "Calibracao ja esta em andamento."
            return response
        if not self.sensors_fresh():
            response.success = False
            response.message = "LiDAR ou encoders sem dados recentes."
            return response
        distance = self.current_distance()
        minimum_wall = float(self.get_parameter("minimum_initial_wall_m").value)
        if distance is None:
            response.success = False
            response.message = "Parede central ainda nao foi medida."
            return response
        if distance < minimum_wall:
            response.success = False
            response.message = (
                f"Parede muito proxima: {distance:.3f} m; "
                f"necessario pelo menos {minimum_wall:.2f} m."
            )
            return response

        self.initial_distance = distance
        self.initial_ticks = list(self.latest_ticks)
        self.scan_samples.clear()
        self.state = "driving"
        self.state_started = time.monotonic()
        response.success = True
        response.message = f"Calibracao iniciada; parede a {distance:.3f} m."
        self.get_logger().warning(
            "MOVIMENTO DE CALIBRACAO INICIADO; mantenha a area livre."
        )
        return response

    def on_stop(self, request, response):
        del request
        was_running = self.state != "idle"
        self.publish_stop()
        self.state = "idle"
        response.success = True
        response.message = (
            "Calibracao interrompida." if was_running
            else "Robo parado; nao havia calibracao ativa."
        )
        return response

    def finish(self):
        final_distance = self.current_distance()
        if final_distance is None or self.latest_ticks is None:
            self.abort("nao foi possivel obter a medicao final")
            return

        displacement = self.initial_distance - final_distance
        minimum = float(self.get_parameter("minimum_displacement_m").value)
        maximum = float(self.get_parameter("maximum_displacement_m").value)
        if displacement < minimum or displacement > maximum:
            self.abort(f"deslocamento LiDAR fora do limite: {displacement:.3f} m")
            return

        delta_ticks = [
            end - start for start, end in zip(self.initial_ticks, self.latest_ticks)
        ]
        radius = float(self.get_parameter("wheel_radius_m").value)
        rotations = displacement / (2.0 * math.pi * radius)
        ppr = [abs(value) / rotations for value in delta_ticks]
        if any(value <= 1.0 for value in ppr):
            self.abort(f"ticks insuficientes ou roda sem leitura: {delta_ticks}")
            return

        recommended_ppr = statistics.median(ppr)
        firmware_ppr = float(self.get_parameter("firmware_ppr").value)
        result = {
            "initial_wall_m": round(self.initial_distance, 4),
            "final_wall_m": round(final_distance, 4),
            "displacement_m": round(displacement, 4),
            "delta_ticks_fl_fr_rl_rr": delta_ticks,
            "ppr_fl_fr_rl_rr": [round(value, 1) for value in ppr],
            "recommended_ppr": round(recommended_ppr, 1),
            "temporary_speed_scale": round(firmware_ppr / recommended_ppr, 5),
        }
        message = String()
        message.data = json.dumps(result, ensure_ascii=True)
        self.result_pub.publish(message)
        self.get_logger().info("RESULTADO: " + message.data)
        self.state = "idle"

    def update(self):
        if self.state == "idle":
            return
        if not self.sensors_fresh():
            self.abort("LiDAR ou encoders perderam comunicacao")
            return

        elapsed = time.monotonic() - self.state_started
        if self.state == "driving":
            duration = float(self.get_parameter("drive_duration_s").value)
            if elapsed < duration:
                command = Twist()
                command.linear.x = float(
                    self.get_parameter("command_speed_m_s").value
                )
                self.cmd_pub.publish(command)
            else:
                self.publish_stop()
                self.scan_samples.clear()
                self.state = "settling"
                self.state_started = time.monotonic()
        elif self.state == "settling":
            self.publish_stop()
            settle = float(self.get_parameter("settle_duration_s").value)
            if elapsed >= settle:
                self.finish()


def main(args=None):
    rclpy.init(args=args)
    node = LidarEncoderCalibration()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.publish_stop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
