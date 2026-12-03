#!/usr/bin/env python3
"""TESTAR_PEGA (27/11): com o robo de frente para a mesa (ate ~60 cm): alinha pela reta do LiDAR, chega a FOLGA,
le o cubo pela camera (dominio 42) e so pede a pegada se ele estiver na janela da garra. Uso: testar_pega.py [folga_m]"""
import math
import sys
import time

sys.path.insert(0, __import__('os').path.dirname(__file__))
import rclpy
from geometry_msgs.msg import Point, TwistStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from alinhar_simples import alinhar, medir_reta
from avanco_fino import avancar
from missao_identificar import olhar
from pegar_cubo_missao import definir_apoio, pegar

FOLGA = float(sys.argv[1]) if len(sys.argv) > 1 else 0.05
JX, JY = (0.415, 0.490), (-0.10 - 0.029, 0.092 - 0.029)   # janela x (alcance) e y (curso da plataforma)

rclpy.init()
no = rclpy.create_node('testar_pega')
pub = no.create_publisher(TwistStamped, '/cmd_vel', 10)
scans = []
no.create_subscription(LaserScan, '/scan_front', scans.append, qos_profile_sensor_data)


def mandar(vx=0.0, vy=0.0):
    m = TwistStamped()
    m.header.stamp = no.get_clock().now().to_msg()
    m.header.frame_id = 'base_link'
    m.twist.linear.x, m.twist.linear.y = float(vx), float(vy)
    pub.publish(m)


def medir():
    scans.clear()
    fim = time.monotonic() + 1.2
    while time.monotonic() < fim:
        rclpy.spin_once(no, timeout_sec=0.05)
    return medir_reta(scans)


def pulso(vx=0.0, vy=0.0, s=0.3):
    fim = time.monotonic() + s
    try:
        while time.monotonic() < fim:
            mandar(vx, vy)
            time.sleep(0.04)
    finally:
        for _ in range(6):
            mandar()
            time.sleep(0.04)


def cubo_visto(seg=3.0):
    """Ultima posicao do cubo (x, y em robo_base) em /cubo_visto, dominio 42."""
    from rclpy.executors import SingleThreadedExecutor
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=42)
    n = rclpy.create_node('testar_pega_cubo', context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(n)
    v = []
    n.create_subscription(Point, '/cubo_visto', lambda m: v.append((m.x, m.y)), 10)
    fim = time.monotonic() + seg
    while time.monotonic() < fim:
        ex.spin_once(timeout_sec=0.1)
    ex.shutdown()
    n.destroy_node()
    rclpy.shutdown(context=ctx)
    if not v:
        return None
    v = v[-10:]
    return sorted(p[0] for p in v)[len(v) // 2], sorted(p[1] for p in v)[len(v) // 2]


try:
    alinhar(no, pub, scans)
    # aproximacao: pulsos a 0,10 m/s ate ~12 cm (o avancar fino so atua de 6 a 16 cm)
    for i in range(12):
        m = medir()
        if m is None:
            print('nao vejo a face; paro')
            break
        print('folga %.1f cm, angulo %.1f graus' % (100 * m[1], math.degrees(m[0])))
        if m[1] <= 0.14:
            break
        pulso(vx=0.10, s=min(0.6, max(0.15, (m[1] - 0.12) / 0.10)))
    alinhar(no, pub, scans)
    avancar(no, pub, 0.0, scans, folga_alvo=FOLGA, pulsos_max=6)
    definir_apoio(42, 0.05)
    vistos, _ = olhar(42, [-1], 4.0)
    print('tags vistas: %s' % dict(vistos))
    c = cubo_visto()
    if c is None:
        sys.exit('camera nao deu a posicao do cubo (/cubo_visto)')
    x, y = c
    print('cubo em x=%.3f y=%.3f | janela x %.3f-%.3f, y %.3f..%.3f' % (x, y, JX[0], JX[1], JY[0], JY[1]))
    if not JX[0] <= x <= JX[1]:
        sys.exit('cubo FORA do alcance em x (%.0f cm %s): aproxime o cubo da borda da mesa' % (
            100 * abs(x - (JX[0] if x < JX[0] else JX[1])), 'perto demais' if x < JX[0] else 'longe demais'))
    if not JY[0] <= y <= JY[1]:
        d = y - (JY[1] if y > JY[1] else JY[0])
        print('cubo fora do curso lateral: deslizo %.1f cm para %s' % (100 * abs(d), 'esq' if d > 0 else 'dir'))
        pulso(vy=math.copysign(0.08, d), s=min(1.5, abs(d) / 0.06 + 0.1))
    cubo = max(vistos, key=vistos.get) if vistos else int(sys.exit('sem ID do cubo'))
    print('PEGANDO cubo %d' % cubo)
    print('resultado:', pegar(42, cubo, 2, timeout=25.0, total=40.0))
finally:
    mandar()
    no.destroy_node()
    rclpy.shutdown()
