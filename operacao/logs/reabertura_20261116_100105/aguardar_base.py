#!/usr/bin/env python3
"""Read-only preflight, no velocity publishers or authority requests."""
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


class Diagnostico:   # DIAG_BASE (28/11): so leitura
    TOPICOS = ('imu', 'raw', 'scan', 'odom')

    def __init__(self, node, buffer):
        from sensor_msgs.msg import Imu
        from diagnostic_msgs.msg import DiagnosticArray
        self.node, self.buffer, self.inicio = node, buffer, time.monotonic()
        self.dados = {k: {'n': 0, 'ultimo': None, 'buraco': 0.0, 'idade': None} for k in self.TOPICOS}
        self.ponte = {}
        self.subs = [node.create_subscription(tipo, topico, self.contar(k), qos_profile_sensor_data)
                     for k, tipo, topico in (('imu', Imu, '/imu/data'), ('raw', LaserScan, '/scan_raw'),
                                             ('scan', LaserScan, '/scan_front'), ('odom', Odometry, '/odom'))]
        self.subs.append(node.create_subscription(DiagnosticArray, '/diagnostics', self.da_ponte, 10))

    def contar(self, k):
        def cb(msg):
            d, agora = self.dados[k], time.monotonic()
            if d['ultimo'] is not None:
                d['buraco'] = max(d['buraco'], agora - d['ultimo'])
            d['n'] += 1
            d['ultimo'] = agora
            s = msg.header.stamp
            d['idade'] = self.node.get_clock().now().nanoseconds / 1e9 - (s.sec + s.nanosec * 1e-9)
        return cb

    def da_ponte(self, msg):
        for item in msg.status:
            for kv in item.values:
                if kv.key in ('lidar_scan_hz', 'valid_scan_bins', 'published_scans'):
                    self.ponte[kv.key] = kv.value

    def tem_tf(self, pai, filho):
        try:
            s = self.buffer.lookup_transform(pai, filho, rclpy.time.Time()).header.stamp
            return -.1 <= self.node.get_clock().now().nanoseconds / 1e9 - (s.sec + s.nanosec * 1e-9) <= 1.
        except Exception:
            return False

    def causa(self, tem_mapa, odom_base, map_odom):
        d, agora = self.dados, time.monotonic()
        mudo = {k: not d[k]['n'] or agora - d[k]['ultimo'] > 1.5 for k in self.TOPICOS}
        if mudo['imu'] and mudo['raw'] and not self.ponte:
            return ('a ponte nao entrega nada (base/Mega/USB)',
                    'confira energia da base e o cabo USB na mesma porta (ls /dev/serial/by-path/); Parar Nav2 e subir de novo')
        if mudo['raw']:
            return ('LiDAR sem scan (/scan_raw), ponte viva',
                    'veja se o LiDAR esta girando; confira cabo e alimentacao dele; desligue a base 10 s, ligue e suba de novo')
        if mudo['scan']:
            return ('filtro do LiDAR nao entrega /scan_front', 'Parar Nav2 e subir de novo; veja scan_filter no base.log')
        if mudo['imu']:
            return ('IMU sem dados (/imu/data)', 'confira o cabo do BNO055; desligue a base 10 s, ligue e suba de novo')
        if mudo['odom'] or not odom_base:
            return ('odometria sem /odom ou sem TF odom->base_link', 'veja command_imu_odometry no base.log; subir de novo')
        atrasados = [k for k in ('raw', 'scan', 'odom') if not -.1 <= d[k]['idade'] <= 1.]
        if atrasados:
            return ('horario das mensagens fora da janela: %s' % ', '.join(atrasados),
                    'dados atrasados ou relogio mudou; confira carga do notebook (uptime) e subir de novo')
        if not tem_mapa:
            return ('mapa nao chegou (/map)', 'veja map_server no amcl.log')
        if not map_odom:
            return ('AMCL nao publica TF map->odom', 'veja amcl.log; confira a caixa START e subir de novo')
        return ('dados chegam, mas com falhas intermitentes (ver maior buraco acima)',
                'se o buraco do scan passar de 1 s, tratar como falha do LiDAR/cabo')

    def imprimir(self, tem_mapa):
        dur = time.monotonic() - self.inicio
        partes = []
        for k in self.TOPICOS:
            d = self.dados[k]
            partes.append('%s=0 msgs' % k if not d['n'] else '%s=%d msgs (%.1f Hz, buraco max %.1f s, idade %.2f s)'
                          % (k, d['n'], d['n'] / dur, d['buraco'], d['idade']))
        ob, mo = self.tem_tf('odom', 'base_link'), self.tem_tf('map', 'odom')
        print('!!! DIAG_BASE em %.0f s: %s' % (dur, ' | '.join(partes)))
        print('!!! DIAG_BASE ponte: %s | TF odom->base=%s map->odom=%s mapa=%s' % (self.ponte or 'sem diagnostico', ob, mo, tem_mapa))
        causa, solucao = self.causa(tem_mapa, ob, mo)
        print('!!! DIAG_BASE CAUSA: %s' % causa)
        print('!!! DIAG_BASE SOLUCAO: %s' % solucao, flush=True)


def main():
    rclpy.init()
    node = Node('preflight_fita_sem_movimento')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    seen = {}
    def receive(key):
        def callback(msg):
            if key == 'map' and (not msg.info.width or not msg.info.height):
                return
            if key != 'map':
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                age = node.get_clock().now().nanoseconds / 1e9 - stamp
                if not -.1 <= age <= 1.:
                    return
            seen[key] = time.monotonic()
        return callback
    map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    subscriptions = [node.create_subscription(OccupancyGrid, '/map', receive('map'), map_qos),
                     node.create_subscription(Odometry, '/odom', receive('odom'), qos_profile_sensor_data),
                     node.create_subscription(LaserScan, '/scan_front', receive('scan'), qos_profile_sensor_data)]
    forbidden = {'controller_server', 'planner_server', 'bt_navigator',
                 'alinhador_passagem', 'arbitro_nav_principal'}
    diag = Diagnostico(node, buffer)   # DIAG_BASE
    started = time.monotonic()
    stable_since = None
    reason = 'aguardando descoberta e dados'
    accepted = False
    try:
        while time.monotonic() - started < 20:
            rclpy.spin_once(node, timeout_sec=.1)
            now = time.monotonic()
            duplicates = forbidden.intersection(node.get_node_names())
            if duplicates:
                reason = 'navegação já ativa: ' + ', '.join(sorted(duplicates))
                break
            fresh = ('map' in seen and all(k in seen and now-seen[k] < 1. for k in ('odom', 'scan')))
            tf_ok = False
            try:
                transform = buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
                stamp = transform.header.stamp.sec + transform.header.stamp.nanosec / 1e9
                tf_ok = -.1 <= node.get_clock().now().nanoseconds / 1e9 - stamp <= 1.
            except Exception:
                pass
            if now-started >= 3 and fresh and tf_ok:
                stable_since = stable_since or now
                if now-stable_since >= 2:
                    accepted = True
                    break
            else:
                stable_since = None
            reason = f'mapa={"map" in seen}, odom/scan recentes={fresh}, TF map/base recente={tf_ok}'
        if not accepted:
            if not reason.startswith('navega'):
                diag.imprimir('map' in seen)   # DIAG_BASE
            raise RuntimeError('RECUSADO: '+reason+'. Não iniciar outra base ou Nav2 automaticamente.')
        print('Base/TF disponíveis e descoberta persistente sem Nav2 anterior. Nenhuma velocidade publicada.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
