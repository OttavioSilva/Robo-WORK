import math
import struct
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan, Temperature
from std_msgs.msg import Float32MultiArray, Int16MultiArray, Int64MultiArray, UInt16

try:
    import serial
except ImportError:
    serial = None


HEADER = b"\xA5\x5A"
TYPE_SCAN = 0x01
TYPE_ODOM = 0x02
TYPE_IMU = 0x03
PROTOCOL_VERSION = 1
MAX_PAYLOAD = 1024
SCAN_FIXED_PAYLOAD_SIZE = 19
SCAN_MIN_POINTS = 1
SCAN_MAX_POINTS = 360
ODOM_PAYLOAD_SIZE = 43
IMU_PAYLOAD_SIZE = 25


class BaseBridge(Node):
    def __init__(self):
        super().__init__("base_bridge")

        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("frame_id", "laser_raw")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("scan_topic", "/scan_raw")
        self.declare_parameter("imu_topic", "/imu/data_raw")
        self.declare_parameter("imu_temperature_topic", "/imu/temperature")
        self.declare_parameter("imu_frame_id", "imu_link")
        self.declare_parameter("reconnect_interval_s", 2.0)
        self.declare_parameter("command_timeout_s", 0.25)

        self.port = str(self.get_parameter("port").value)
        self.baud = int(self.get_parameter("baud").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.reconnect_interval = float(
            self.get_parameter("reconnect_interval_s").value
        )
        self.command_timeout = float(
            self.get_parameter("command_timeout_s").value
        )

        scan_topic = str(self.get_parameter("scan_topic").value)
        cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)
        imu_topic = str(self.get_parameter("imu_topic").value)
        imu_temperature_topic = str(
            self.get_parameter("imu_temperature_topic").value
        )
        self.imu_frame_id = str(self.get_parameter("imu_frame_id").value)

        self.scan_pub = self.create_publisher(LaserScan, scan_topic, 10)
        self.ticks_pub = self.create_publisher(Int64MultiArray, "/wheel_ticks", 10)
        self.speed_pub = self.create_publisher(
            Float32MultiArray, "/wheel_speeds", 10
        )
        self.pwm_pub = self.create_publisher(Int16MultiArray, "/motor_pwm", 10)
        self.status_pub = self.create_publisher(UInt16, "/base_status", 10)
        self.imu_pub = self.create_publisher(Imu, imu_topic, 20)
        self.temperature_pub = self.create_publisher(
            Temperature, imu_temperature_topic, 10
        )
        self.create_subscription(Twist, cmd_vel_topic, self.on_cmd_vel, 10)

        self.serial_port = None
        self.rx = bytearray()
        self.last_connect_attempt = 0.0
        self.last_cmd_time = 0.0
        self.stop_sent = True
        self.bad_checksum_count = 0
        self.invalid_frame_count = 0

        self.create_timer(0.005, self.poll_serial)
        self.create_timer(0.05, self.check_command_timeout)
        self.get_logger().info(
            f"Tradutor iniciado; aguardando Mega em {self.port} a {self.baud} baud"
        )

    def connect(self):
        if serial is None:
            self.get_logger().error(
                "Biblioteca pyserial ausente. Instale python3-serial."
            )
            return

        now = time.monotonic()
        if now - self.last_connect_attempt < self.reconnect_interval:
            return
        self.last_connect_attempt = now

        try:
            self.serial_port = serial.Serial(
                self.port,
                self.baud,
                timeout=0,
                write_timeout=0.1,
            )
            self.serial_port.reset_input_buffer()
            self.rx.clear()
            self.send_line("P")
            self.get_logger().info(f"Arduino conectado em {self.port}")
        except (OSError, serial.SerialException) as exc:
            self.serial_port = None
            self.get_logger().warning(f"Arduino ainda indisponivel: {exc}")

    def disconnect(self, reason):
        if self.serial_port is not None:
            try:
                self.serial_port.close()
            except Exception:
                pass
        self.serial_port = None
        self.rx.clear()
        self.get_logger().error(f"Conexao serial perdida: {reason}")

    def send_line(self, text):
        if self.serial_port is None:
            return False
        try:
            self.serial_port.write((text + "\n").encode("ascii"))
            return True
        except (OSError, serial.SerialException) as exc:
            self.disconnect(exc)
            return False

    def on_cmd_vel(self, msg):
        vx_mm_s = round(msg.linear.x * 1000.0)
        vy_mm_s = round(msg.linear.y * 1000.0)
        wz_mrad_s = round(msg.angular.z * 1000.0)
        if self.send_line(f"V,{vx_mm_s},{vy_mm_s},{wz_mrad_s}"):
            self.last_cmd_time = time.monotonic()
            self.stop_sent = False

    def check_command_timeout(self):
        if self.serial_port is None or self.stop_sent:
            return
        if time.monotonic() - self.last_cmd_time > self.command_timeout:
            self.send_line("P")
            self.stop_sent = True

    def poll_serial(self):
        if self.serial_port is None:
            self.connect()
            return

        try:
            waiting = self.serial_port.in_waiting
            if waiting:
                self.rx.extend(self.serial_port.read(min(waiting, 2048)))
                self.parse_frames()
        except (OSError, serial.SerialException) as exc:
            self.disconnect(exc)

    @staticmethod
    def payload_length_is_plausible(frame_type, payload_length):
        if payload_length > MAX_PAYLOAD:
            return False
        if frame_type == TYPE_SCAN:
            minimum = SCAN_FIXED_PAYLOAD_SIZE + 2 * SCAN_MIN_POINTS
            maximum = SCAN_FIXED_PAYLOAD_SIZE + 2 * SCAN_MAX_POINTS
            return (
                minimum <= payload_length <= maximum
                and (payload_length - SCAN_FIXED_PAYLOAD_SIZE) % 2 == 0
            )
        if frame_type == TYPE_ODOM:
            return payload_length == ODOM_PAYLOAD_SIZE
        if frame_type == TYPE_IMU:
            return payload_length == IMU_PAYLOAD_SIZE
        return False

    def resync_after_invalid_candidate(self):
        """Descarta o quadro ruim e preserva o proximo cabecalho possivel."""
        next_start = self.rx.find(HEADER, len(HEADER))
        if next_start >= 0:
            del self.rx[:next_start]
        elif self.rx[-1:] == HEADER[:1]:
            self.rx[:] = self.rx[-1:]
        else:
            self.rx.clear()

    def reject_frame(self, reason, checksum_error=False):
        self.invalid_frame_count += 1
        if checksum_error:
            self.bad_checksum_count += 1

        if self.invalid_frame_count == 1 or self.invalid_frame_count % 20 == 0:
            if checksum_error:
                description = "Quadro serial com checksum invalido"
            else:
                description = f"Quadro serial malformado: {reason}"
            self.get_logger().warning(
                f"{description} "
                f"(descartados_total={self.invalid_frame_count}, "
                f"checksum_total={self.bad_checksum_count})"
            )

        self.resync_after_invalid_candidate()

    def parse_frames(self):
        while True:
            start = self.rx.find(HEADER)
            if start < 0:
                if self.rx[-1:] == HEADER[:1]:
                    self.rx[:] = self.rx[-1:]
                else:
                    self.rx.clear()
                return
            if start:
                del self.rx[:start]
            if len(self.rx) < 5:
                return

            frame_type = self.rx[2]
            payload_length = struct.unpack_from("<H", self.rx, 3)[0]
            if not self.payload_length_is_plausible(
                frame_type, payload_length
            ):
                self.reject_frame("tipo ou tamanho impossivel")
                continue

            if len(self.rx) < 6:
                return
            if self.rx[5] != PROTOCOL_VERSION:
                self.reject_frame("versao de protocolo invalida")
                continue

            # O numero de pontos fica no inicio do payload do scan. Conferi-lo
            # antes de aguardar o quadro inteiro impede que um cabecalho falso
            # prenda o parser esperando centenas de bytes inexistentes.
            if frame_type == TYPE_SCAN and len(self.rx) >= 18:
                point_count = struct.unpack_from("<H", self.rx, 16)[0]
                expected_payload_length = (
                    SCAN_FIXED_PAYLOAD_SIZE + point_count * 2
                )
                if not SCAN_MIN_POINTS <= point_count <= SCAN_MAX_POINTS:
                    self.reject_frame("quantidade de pontos invalida")
                    continue
                if payload_length != expected_payload_length:
                    self.reject_frame("tamanho do scan inconsistente")
                    continue

            frame_length = 5 + payload_length + 2
            if len(self.rx) < frame_length:
                return

            frame = bytes(self.rx[:frame_length])
            received_checksum = struct.unpack_from("<H", frame, frame_length - 2)[0]
            calculated_checksum = sum(frame[2:-2]) & 0xFFFF
            if received_checksum != calculated_checksum:
                self.reject_frame("checksum", checksum_error=True)
                continue

            del self.rx[:frame_length]
            self.handle_frame(frame_type, frame[5:-2])

    def handle_frame(self, frame_type, payload):
        if not payload or payload[0] != PROTOCOL_VERSION:
            return
        if frame_type == TYPE_SCAN:
            self.publish_scan(payload)
        elif frame_type == TYPE_ODOM:
            self.publish_wheels(payload)
        elif frame_type == TYPE_IMU:
            self.publish_imu(payload)

    def publish_scan(self, payload):
        fixed_size = SCAN_FIXED_PAYLOAD_SIZE
        if len(payload) < fixed_size:
            return
        _, sequence, mega_ms, rpm10, count, angle_min_mdeg, inc_mdeg = struct.unpack_from(
            "<BIIHHiH", payload, 0
        )
        expected = fixed_size + count * 2
        if count == 0 or len(payload) != expected:
            return

        distances = struct.unpack_from(f"<{count}H", payload, fixed_size)
        angle_min = math.radians(angle_min_mdeg / 1000.0)
        angle_increment = math.radians(inc_mdeg / 1000.0)

        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.angle_min = angle_min
        msg.angle_increment = angle_increment
        msg.angle_max = angle_min + angle_increment * (count - 1)
        msg.range_min = 0.08
        msg.range_max = 6.0
        msg.scan_time = 60.0 / (rpm10 / 10.0) if rpm10 > 0 else 0.0
        msg.time_increment = msg.scan_time / count if count else 0.0
        msg.ranges = [d / 1000.0 if d > 0 else math.inf for d in distances]
        self.scan_pub.publish(msg)

    def publish_wheels(self, payload):
        expected = ODOM_PAYLOAD_SIZE
        if len(payload) != expected:
            return
        unpacked = struct.unpack("<BII4i4h4hH", payload)
        ticks = unpacked[3:7]
        speeds_mrad_s = unpacked[7:11]
        pwms = unpacked[11:15]
        status = unpacked[15]

        ticks_msg = Int64MultiArray()
        ticks_msg.data = list(ticks)  # ordem: FL, FR, RL, RR
        self.ticks_pub.publish(ticks_msg)

        speed_msg = Float32MultiArray()
        speed_msg.data = [value / 1000.0 for value in speeds_mrad_s]
        self.speed_pub.publish(speed_msg)

        pwm_msg = Int16MultiArray()
        pwm_msg.data = list(pwms)
        self.pwm_pub.publish(pwm_msg)

        status_msg = UInt16()
        status_msg.data = status
        self.status_pub.publish(status_msg)

    def publish_imu(self, payload):
        if len(payload) != IMU_PAYLOAD_SIZE:
            return

        unpacked = struct.unpack("<BII3h3hhH", payload)
        acc_mg = unpacked[3:6]
        gyro_mdps = unpacked[6:9]
        temperature_centi_c = unpacked[9]
        status = unpacked[10]
        if not status & 0x0001:
            return

        stamp = self.get_clock().now().to_msg()
        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = self.imu_frame_id

        # O MPU-6050 não fornece yaw absoluto; orientação não está disponível.
        msg.orientation_covariance[0] = -1.0

        deg_to_rad = math.pi / 180.0
        msg.angular_velocity.x = gyro_mdps[0] / 1000.0 * deg_to_rad
        msg.angular_velocity.y = gyro_mdps[1] / 1000.0 * deg_to_rad
        msg.angular_velocity.z = gyro_mdps[2] / 1000.0 * deg_to_rad
        msg.angular_velocity_covariance[0] = 0.0025
        msg.angular_velocity_covariance[4] = 0.0025
        msg.angular_velocity_covariance[8] = 0.0012

        gravity = 9.80665
        msg.linear_acceleration.x = acc_mg[0] / 1000.0 * gravity
        msg.linear_acceleration.y = acc_mg[1] / 1000.0 * gravity
        msg.linear_acceleration.z = acc_mg[2] / 1000.0 * gravity
        msg.linear_acceleration_covariance[0] = 0.10
        msg.linear_acceleration_covariance[4] = 0.10
        msg.linear_acceleration_covariance[8] = 0.10
        self.imu_pub.publish(msg)

        temp = Temperature()
        temp.header.stamp = stamp
        temp.header.frame_id = self.imu_frame_id
        temp.temperature = temperature_centi_c / 100.0
        temp.variance = 0.25
        self.temperature_pub.publish(temp)

    def destroy_node(self):
        if self.serial_port is not None:
            self.send_line("P")
            try:
                self.serial_port.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BaseBridge()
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
