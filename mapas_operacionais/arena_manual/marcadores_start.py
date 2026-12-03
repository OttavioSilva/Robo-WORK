#!/usr/bin/env python3
"""Mostra START/FINISH (caixa 1 e 2) de ~/mapas/pontos.yaml no RViz (topico /station_manager/markers). Rele o arquivo a cada 1 s."""
import math, os, yaml, rclpy
from visualization_msgs.msg import Marker, MarkerArray
ARQ = os.path.expanduser('~/mapas/pontos.yaml')
COR = {'START': (0.1, 0.5, 1.0), 'FINISH': (1.0, 0.3, 0.8), 'START_2': (0.1, 0.8, 0.9), 'FINISH_2': (0.9, 0.6, 1.0)}
rclpy.init(); n = rclpy.create_node('marcadores_start'); pub = n.create_publisher(MarkerArray, '/station_manager/markers', 10)
def pub_tudo():
    try:
        p = yaml.safe_load(open(ARQ))['pontos']
    except Exception:
        return
    arr = MarkerArray(); m0 = Marker(); m0.action = Marker.DELETEALL; arr.markers.append(m0)
    for i, (k, v) in enumerate(sorted(p.items())):
        c = COR.get(k, (1.0, 1.0, 1.0)); dy = 0.18 if k.startswith('FINISH') else 0.0
        for j, tipo in enumerate((Marker.ARROW, Marker.TEXT_VIEW_FACING)):
            m = Marker(); m.header.frame_id = 'map'; m.header.stamp = n.get_clock().now().to_msg()
            m.ns, m.id, m.type, m.action = 'pontos', 2 * i + j, tipo, Marker.ADD
            m.pose.position.x, m.pose.position.y = float(v['x']), float(v['y'])
            if tipo == Marker.ARROW:
                m.pose.orientation.z, m.pose.orientation.w = math.sin(v['yaw'] / 2), math.cos(v['yaw'] / 2)
                m.scale.x, m.scale.y, m.scale.z = 0.4, 0.06, 0.06; m.pose.position.z = 0.05 + dy
            else:
                m.text = k; m.scale.z = 0.15; m.pose.position.y += 0.2 + dy; m.pose.position.z = 0.3
            m.color.r, m.color.g, m.color.b, m.color.a = c[0], c[1], c[2], 1.0
            arr.markers.append(m)
    pub.publish(arr)
n.create_timer(1.0, pub_tudo); pub_tudo()
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
