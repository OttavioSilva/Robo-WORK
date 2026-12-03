#!/usr/bin/env python3
"""ANDAR_E_MAPEAR (26/11 noite): anda reto ate DIST m (para antes se a frente < FOLGA), volta ao ponto de partida
de re, e grava cada scan com a pose da /odom em leituras.json (para montar o mapa de teste).
Comandos em /cmd_vel_nav (passam pelo suavizador e Collision Monitor). Uso: andar_e_mapear.py [DIST]"""
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

DIST = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
FOLGA = 0.35          # m do para-choque
V_FRENTE, V_RE = 0.12, -0.10
LX, LY, PARACHOQUE = 0.33, 0.005, 0.375

rclpy.init()
n = rclpy.create_node('andar_e_mapear')
pub = n.create_publisher(TwistStamped, '/cmd_vel_nav', 10)
odom = [None]
leituras = []
frente = [None]


def ao_odom(m):
    q = m.pose.pose.orientation
    odom[0] = (m.pose.pose.position.x, m.pose.pose.position.y,
               math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def ao_scan(m):
    if odom[0] is None:
        return
    fr = []
    for i, r in enumerate(m.ranges):
        a = m.angle_min + i * m.angle_increment
        if math.isfinite(r) and r > 0.15 and abs(a) < math.radians(25):
            x, y = LX + r * math.cos(a), LY + r * math.sin(a)
            if abs(y) < 0.36:
                fr.append(x - PARACHOQUE)
    frente[0] = min(fr) if fr else None
    leituras.append({'pose': odom[0], 'a0': m.angle_min, 'da': m.angle_increment,
                     'r': [r if math.isfinite(r) else None for r in m.ranges]})


n.create_subscription(Odometry, '/odom', ao_odom, 20)
n.create_subscription(LaserScan, '/scan_front', ao_scan, qos_profile_sensor_data)


def mandar(vx):
    t = TwistStamped()
    t.header.stamp = n.get_clock().now().to_msg()
    t.header.frame_id = 'base_link'
    t.twist.linear.x = float(vx)
    pub.publish(t)


def esperar(s):
    fim = time.monotonic() + s
    while time.monotonic() < fim:
        rclpy.spin_once(n, timeout_sec=0.05)


def dist(p0):
    return math.hypot(odom[0][0] - p0[0], odom[0][1] - p0[1])


try:
    esperar(2.0)
    if odom[0] is None:
        sys.exit('sem /odom')
    p0 = odom[0]
    print('partida odom %.3f %.3f %.1f graus | frente livre %s m' % (p0[0], p0[1], math.degrees(p0[2]), frente[0]))
    t0 = time.monotonic()
    while dist(p0) < DIST and time.monotonic() - t0 < 30:
        if frente[0] is not None and frente[0] < FOLGA:
            print('parei: frente a %.2f m do para-choque' % frente[0])
            break
        mandar(V_FRENTE)
        esperar(0.1)
    for _ in range(10):
        mandar(0.0)
        esperar(0.1)
    ida = dist(p0)
    print('andei %.2f m para frente (%.1f s)' % (ida, time.monotonic() - t0))
    esperar(1.5)
    t0 = time.monotonic()
    while dist(p0) > 0.03 and time.monotonic() - t0 < 40:
        mandar(V_RE)
        esperar(0.1)
    for _ in range(10):
        mandar(0.0)
        esperar(0.1)
    print('voltei: falta %.2f m para o ponto de partida, yaw %.1f graus' % (dist(p0), math.degrees(odom[0][2] - p0[2])))
finally:
    for _ in range(5):
        mandar(0.0)
        time.sleep(0.05)
    json.dump({'p0': p0 if odom[0] else None, 'leituras': leituras},
              open('/home/marcos/mapas/teste_bancada/leituras.json', 'w'))
    print('%d scans gravados' % len(leituras))
    n.destroy_node()
    rclpy.shutdown()
