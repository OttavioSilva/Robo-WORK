#!/usr/bin/env python3
"""MAPA_MANUAL: publica WS/SH/PP do service_areas como MarkerArray (/estacoes/marcadores) para o RViz."""
import math, os, yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

ARQ = os.path.expanduser('~/mapas/service_areas.yaml')
COR = {'WS': (0.1, 0.7, 0.2), 'SH': (0.1, 0.3, 0.9), 'PP': (1.0, 0.55, 0.0)}


def quat(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


class Marcadores(Node):
    def __init__(self):
        super().__init__('marcadores_estacoes')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, '/estacoes/marcadores', qos)
        self.create_timer(2.0, self.publicar)

    def publicar(self):
        areas = (yaml.safe_load(open(ARQ)) or {}).get('service_areas') or {}
        arr, i = MarkerArray(), 0
        for nome, a in areas.items():
            r, g, b = COR.get(nome[:2], (0.8, 0.8, 0.8))
            ap, fc = a['aproximacao'], a.get('face', a['aproximacao'])
            for tipo in ('texto', 'seta', 'face'):
                m = Marker()
                m.header.frame_id = 'map'
                m.ns, m.id = tipo, i
                m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 1.0
                if tipo == 'texto':
                    m.type = Marker.TEXT_VIEW_FACING
                    m.pose.position.x, m.pose.position.y, m.pose.position.z = fc['x'], fc['y'], 0.4
                    m.scale.z = 0.25
                    m.text = nome
                elif tipo == 'seta':
                    m.type = Marker.ARROW
                    m.pose.position.x, m.pose.position.y = ap['x'], ap['y']
                    m.pose.orientation.z, m.pose.orientation.w = quat(ap['yaw'])
                    m.scale.x, m.scale.y, m.scale.z = 0.35, 0.06, 0.06
                else:
                    m.type = Marker.CUBE
                    m.pose.position.x, m.pose.position.y = fc['x'], fc['y']
                    m.pose.orientation.z, m.pose.orientation.w = quat(fc['yaw'] + math.pi / 2)
                    m.scale.x, m.scale.y, m.scale.z = 0.8, 0.03, 0.05
                arr.markers.append(m)
            i += 1
        self.pub.publish(arr)


def main():
    rclpy.init()
    rclpy.spin(Marcadores())


if __name__ == '__main__':
    main()
