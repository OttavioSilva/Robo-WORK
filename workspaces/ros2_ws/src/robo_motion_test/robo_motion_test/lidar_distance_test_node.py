import math
import statistics
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


class LidarDistanceTest(Node):
    """Move para a frente e para usando deslocamento medido pelo LiDAR."""

    def __init__(self):
        super().__init__("lidar_distance_test")

        defaults = {
            "command_topic": "/cmd_vel",
            "scan_topic": "/scan_front",
            "map_frame": "map",
            "base_frame": "base_link",
            "require_slam_tf": False,
            "target_distance_m": 0.50,
            "stopping_lead_m": 0.10,
            "settle_after_stop_s": 1.50,
            "command_speed_m_s": 0.04,
            "publish_rate_hz": 10.0,
            "maximum_duration_s": 45.0,
            "scan_timeout_s": 0.50,
            "central_wall_half_angle_rad": 0.105,
            "safety_half_angle_rad": 0.35,
            "minimum_front_clearance_m": 0.35,
            "minimum_initial_margin_m": 0.03,
            "maximum_lateral_deviation_m": 0.20,
            "maximum_heading_deviation_rad": 0.35,
            "stop_publish_duration_s": 1.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.command_topic = str(self.get_parameter("command_topic").value)
        self.scan_topic = str(self.get_parameter("scan_topic").value)
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.require_slam_tf = bool(
            self.get_parameter("require_slam_tf").value
        )
        self.target = float(self.get_parameter("target_distance_m").value)
        self.stopping_lead = float(
            self.get_parameter("stopping_lead_m").value
        )
        self.settle_after_stop = float(
            self.get_parameter("settle_after_stop_s").value
        )
        self.speed = float(self.get_parameter("command_speed_m_s").value)
        self.rate = float(self.get_parameter("publish_rate_hz").value)
        self.max_duration = float(self.get_parameter("maximum_duration_s").value)
        self.scan_timeout = float(self.get_parameter("scan_timeout_s").value)
        self.wall_half_angle = float(
            self.get_parameter("central_wall_half_angle_rad").value
        )
        self.safety_half_angle = float(
            self.get_parameter("safety_half_angle_rad").value
        )
        self.min_clearance = float(
            self.get_parameter("minimum_front_clearance_m").value
        )
        self.initial_margin = float(
            self.get_parameter("minimum_initial_margin_m").value
        )
        self.max_lateral = float(
            self.get_parameter("maximum_lateral_deviation_m").value
        )
        self.max_heading = float(
            self.get_parameter("maximum_heading_deviation_rad").value
        )
        self.stop_duration = float(
            self.get_parameter("stop_publish_duration_s").value
        )

        if self.target < 0.50:
            raise ValueError("target_distance_m deve ser pelo menos 0.50")
        if not 0.0 <= self.stopping_lead < self.target:
            raise ValueError("stopping_lead_m deve estar entre zero e o alvo")
        if self.settle_after_stop < 0.5:
            raise ValueError("settle_after_stop_s deve ser pelo menos 0.5")
        if self.speed <= 0.0 or self.speed > 0.08:
            raise ValueError("command_speed_m_s deve estar em (0, 0.08]")
        if self.rate < 5.0:
            raise ValueError("publish_rate_hz deve ser pelo menos 5 Hz")

        self.publisher = self.create_publisher(Twist, self.command_topic, 10)
        self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.on_scan,
            qos_profile_sensor_data,
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_service(Trigger, "/lidar_distance_test/start", self.on_start)
        self.create_service(Trigger, "/lidar_distance_test/stop", self.on_stop)
        self.create_service(Trigger, "/lidar_distance_test/status", self.on_status)
        self.create_timer(1.0 / self.rate, self.on_timer)

        self.state = "AGUARDANDO"
        self.detail = "Pronto; robô parado."
        self.last_scan_monotonic = None
        self.wall_distance = None
        self.front_clearance = None
        self.start_wall_distance = None
        self.start_pose = None
        self.start_monotonic = None
        self.lidar_displacement = 0.0
        self.global_displacement = None
        self.lateral_deviation = 0.0
        self.heading_deviation = 0.0
        self.brake_start_monotonic = None
        self.stop_until = 0.0
        self.get_logger().info(
            "Teste LiDAR pronto; servico /lidar_distance_test/start."
        )

    @staticmethod
    def normalize_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def yaw_from_quaternion(q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def ranges_in_sector(self, scan, half_angle):
        values = []
        angle = scan.angle_min
        for distance in scan.ranges:
            if (
                abs(self.normalize_angle(angle)) <= half_angle
                and math.isfinite(distance)
                and scan.range_min <= distance <= scan.range_max
            ):
                values.append(float(distance))
            angle += scan.angle_increment
        return values

    def on_scan(self, scan):
        central = self.ranges_in_sector(scan, self.wall_half_angle)
        safety = self.ranges_in_sector(scan, self.safety_half_angle)
        self.last_scan_monotonic = time.monotonic()
        self.wall_distance = statistics.median(central) if central else None
        self.front_clearance = min(safety) if safety else None

    def current_pose(self):
        transform = self.tf_buffer.lookup_transform(
            self.map_frame,
            self.base_frame,
            rclpy.time.Time(),
        )
        translation = transform.transform.translation
        yaw = self.yaw_from_quaternion(transform.transform.rotation)
        return float(translation.x), float(translation.y), yaw

    def scan_problem(self):
        if self.last_scan_monotonic is None:
            return "nenhum scan recebido"
        age = time.monotonic() - self.last_scan_monotonic
        if age > self.scan_timeout:
            return f"scan atrasado ({age:.2f} s)"
        if self.wall_distance is None:
            return "parede frontal central não detectada"
        if self.front_clearance is None:
            return "setor de segurança do LiDAR sem leitura válida"
        return None

    def publish_stop(self):
        self.publisher.publish(Twist())

    def finish(self, state, detail):
        self.state = state
        self.detail = detail
        self.stop_until = time.monotonic() + self.stop_duration
        self.publish_stop()
        log = self.get_logger().info if state == "CONCLUIDO" else self.get_logger().error
        log(f"TESTE 50 CM: {state}: {detail}")

    def slam_measurement_text(self):
        if self.global_displacement is None:
            return "SLAM indisponível"
        return f"SLAM mediu {self.global_displacement:.3f} m"

    def update_lidar_displacement(self):
        if self.start_wall_distance is None or self.wall_distance is None:
            return
        self.lidar_displacement = max(
            0.0,
            self.start_wall_distance - self.wall_distance,
        )

    def on_start(self, request, response):
        del request
        if self.state in ("MOVENDO", "FREANDO"):
            response.success = False
            response.message = "Teste já está em movimento."
            return response

        problem = self.scan_problem()
        if problem:
            response.success = False
            response.message = f"Não iniciado: {problem}."
            return response

        required = self.target + self.min_clearance + self.initial_margin
        if self.wall_distance < required:
            response.success = False
            response.message = (
                f"Não iniciado: parede a {self.wall_distance:.3f} m; "
                f"necessário pelo menos {required:.3f} m."
            )
            return response

        try:
            self.start_pose = self.current_pose()
        except TransformException as error:
            if self.require_slam_tf:
                response.success = False
                response.message = f"Não iniciado: TF map->base_link ausente: {error}"
                return response
            self.start_pose = None
            self.get_logger().warning(
                f"TF do SLAM indisponível; teste seguirá somente pelo LiDAR: {error}"
            )

        self.start_wall_distance = self.wall_distance
        self.start_monotonic = time.monotonic()
        self.lidar_displacement = 0.0
        self.global_displacement = 0.0 if self.start_pose is not None else None
        self.lateral_deviation = 0.0
        self.heading_deviation = 0.0
        self.brake_start_monotonic = None
        self.state = "MOVENDO"
        self.detail = "Avançando; referência obrigatória é a parede no LiDAR."
        response.success = True
        response.message = (
            f"Teste iniciado: alvo={self.target:.3f} m; "
            f"parede_inicial={self.start_wall_distance:.3f} m; "
            f"gatilho_de_parada={self.target - self.stopping_lead:.3f} m; "
            f"alvo_final={self.target:.3f} m; "
            f"velocidade_comandada={self.speed:.3f} m/s."
        )
        self.get_logger().warning("MOVIMENTO DE 50 CM INICIADO; mantenha a parada acessível.")
        return response

    def on_stop(self, request, response):
        del request
        was_moving = self.state in ("MOVENDO", "FREANDO")
        self.finish("CANCELADO", "parada solicitada pelo operador")
        response.success = True
        response.message = "Robô parado." if was_moving else "Comando de parada reenviado."
        return response

    def on_status(self, request, response):
        del request
        scan_age = (
            math.inf
            if self.last_scan_monotonic is None
            else time.monotonic() - self.last_scan_monotonic
        )
        wall = "-" if self.wall_distance is None else f"{self.wall_distance:.3f}"
        clearance = (
            "-" if self.front_clearance is None else f"{self.front_clearance:.3f}"
        )
        global_distance = (
            "-" if self.global_displacement is None
            else f"{self.global_displacement:.3f}"
        )
        response.success = self.state != "FALHA"
        response.message = (
            f"estado={self.state}; detalhe={self.detail}; "
            f"deslocamento_lidar={self.lidar_displacement:.3f} m; "
            f"gatilho_parada={self.target - self.stopping_lead:.3f} m; "
            f"deslocamento_global={global_distance} m; "
            f"desvio_lateral={self.lateral_deviation:.3f} m; "
            f"desvio_angular={self.heading_deviation:.3f} rad; "
            f"parede={wall} m; livre_frente={clearance} m; "
            f"idade_scan={scan_age:.3f} s"
        )
        return response

    def on_timer(self):
        now = time.monotonic()
        if self.state == "FREANDO":
            self.publish_stop()
            problem = self.scan_problem()
            if problem is None:
                self.update_lidar_displacement()
            if now - self.brake_start_monotonic >= self.settle_after_stop:
                if problem:
                    self.finish("FALHA", f"parou, mas não mediu o repouso: {problem}")
                else:
                    self.finish(
                        "CONCLUIDO",
                        f"distância final após repouso={self.lidar_displacement:.3f} m; "
                        f"{self.slam_measurement_text()}",
                    )
            return

        if self.state != "MOVENDO":
            if now < self.stop_until:
                self.publish_stop()
            return

        problem = self.scan_problem()
        if problem:
            self.finish("FALHA", problem)
            return
        if self.front_clearance <= self.min_clearance:
            self.finish(
                "FALHA",
                f"obstáculo a {self.front_clearance:.3f} m no setor frontal",
            )
            return

        if self.start_pose is not None:
            try:
                x, y, yaw = self.current_pose()
            except TransformException as error:
                if self.require_slam_tf:
                    self.finish("FALHA", f"TF map->base_link perdida: {error}")
                    return
                self.get_logger().warning(
                    f"TF do SLAM perdida; continuando somente pelo LiDAR: {error}"
                )
                self.start_pose = None
                self.global_displacement = None
            else:
                start_x, start_y, start_yaw = self.start_pose
                dx = x - start_x
                dy = y - start_y
                c = math.cos(start_yaw)
                s = math.sin(start_yaw)
                longitudinal = c * dx + s * dy
                lateral = -s * dx + c * dy
                self.global_displacement = max(0.0, longitudinal)
                self.lateral_deviation = lateral
                self.heading_deviation = self.normalize_angle(yaw - start_yaw)
        self.update_lidar_displacement()

        if abs(self.lateral_deviation) > self.max_lateral:
            self.finish(
                "FALHA",
                f"desvio lateral excessivo ({self.lateral_deviation:.3f} m)",
            )
            return
        if abs(self.heading_deviation) > self.max_heading:
            self.finish(
                "FALHA",
                f"desvio angular excessivo ({self.heading_deviation:.3f} rad)",
            )
            return
        trigger_distance = self.target - self.stopping_lead
        if self.lidar_displacement >= trigger_distance:
            self.state = "FREANDO"
            self.brake_start_monotonic = now
            self.detail = (
                f"Comando zero aos {self.lidar_displacement:.3f} m; "
                "medindo deslocamento residual."
            )
            self.publish_stop()
            self.get_logger().warning(
                f"FRENAGEM ANTECIPADA: LiDAR={self.lidar_displacement:.3f} m; "
                f"alvo final={self.target:.3f} m"
            )
            return
        if now - self.start_monotonic > self.max_duration:
            self.finish(
                "FALHA",
                f"tempo máximo excedido; LiDAR mediu {self.lidar_displacement:.3f} m",
            )
            return

        command = Twist()
        command.linear.x = self.speed
        self.publisher.publish(command)


def main(args=None):
    rclpy.init(args=args)
    node = LidarDistanceTest()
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
