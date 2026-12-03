#!/usr/bin/env python3
"""RELOC_MESAS (26/11): corrige o AMCL pelas faces das mesas cadastradas, durante o trajeto.

O Delta-2D (cortes de chao, alcance curto) deixa o AMCL 30-40 cm fora entre as mesas; ao encostar, a face medida
corrigia (CORRIGE_POSE_MESA), mas so no fim. Aqui, sempre que QUALQUER mesa de ~/mapas/service_areas.yaml aparece
inteira na frente do robo (30 cm a 1,5 m, as 2 pontas, largura da mesa +-12 cm), a face medida diz onde o robo esta:
  - a face vista (no mapa, pela pose atual) tem de cair a <= 0,50 m e 20 graus de UMA face cadastrada (unica);
  - 3 medidas coerentes (5 cm / 3 graus) em <= 2 s, com o robo quase sem girar;
  - correcao entre 6 cm (ou 3 graus) e 50 cm (ou 20 graus) -> /initialpose com covariancia pequena; 5 s de espera.
Parametro ativo (true). Nao mexe no robo.
"""
import math
import os
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from face_ws import candidatos_face  # noqa: E402

LASER = (0.33, 0.005)
ARQ = os.path.expanduser('~/mapas/service_areas.yaml')


def ang(a):
    return math.atan2(math.sin(a), math.cos(a))


def pose_pela_face(face, dist, a_face, centro):
    """Igual ao pose_pela_face do alinhador (centro medido)."""
    fy = face['yaw']; ux, uy = math.cos(fy), math.sin(fy); d = dist * math.cos(a_face)
    return (face['x'] - d * ux + centro * uy, face['y'] - d * uy - centro * ux, ang(fy - a_face))


def face_no_mapa(m, pose):
    """Centro da face vista (base_link) -> mapa; yaw = direcao robo->mesa no mapa."""
    a = m['ang']; c, s = math.cos(a), math.sin(a)
    d = m['dist'] * c
    bx, by = d * c - m['centro'] * s, d * s + m['centro'] * c
    cp, sp = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + cp * bx - sp * by, pose[1] + sp * bx + cp * by, ang(pose[2] + a)


def casar(m, pose, faces, tol_d=0.50, tol_a=math.radians(20), tol_larg=0.12):
    """-> (nome, face) da unica face cadastrada compativel, ou None."""
    fx, fy, fyaw = face_no_mapa(m, pose)
    ok = []
    for n, f in faces.items():
        if abs(m['span'] - f.get('largura_medida', 0.8)) > tol_larg:
            continue
        d = math.hypot(f['x'] - fx, f['y'] - fy)
        if d <= tol_d and abs(ang(f['yaw'] - fyaw)) <= tol_a:
            ok.append((d, n, f))
    ok.sort(key=lambda v: v[0])
    if not ok or (len(ok) > 1 and ok[1][0] - ok[0][0] < 0.35):
        return None
    return ok[0][1], ok[0][2]


class Reloc(Node):
    def __init__(self):
        super().__init__('reloc_mesas')
        self.declare_parameter('ativo', True)
        self.faces, self.mt = {}, None
        self.pose, self.wz, self.meds, self.ultima = None, 0.0, [], 0.0
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.ao_amcl, 10)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'wz', m.twist.twist.angular.z), 10)
        self.create_subscription(LaserScan, '/scan_front', self.ao_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.t_scan = 0.0
        self.get_logger().info('RELOC_MESAS pronto (faces de %s)' % ARQ)

    def ler_faces(self):
        try:
            mt = os.path.getmtime(ARQ)
        except OSError:
            return
        if mt != self.mt:
            self.mt = mt
            a = (yaml.safe_load(open(ARQ)) or {}).get('service_areas') or {}
            self.faces = {n: v['face'] for n, v in a.items() if 'x' in (v.get('face') or {})}

    def ao_amcl(self, m):
        p = m.pose.pose
        self.pose = (p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w))

    def ao_scan(self, s):
        agora = time.monotonic()
        if not self.get_parameter('ativo').value or self.pose is None or agora - self.t_scan < 0.3:
            return
        self.t_scan = agora
        if abs(self.wz) > 0.08 or agora - self.ultima < 5.0:
            self.meds.clear()
            return
        self.ler_faces()
        pts, a = [], s.angle_min
        for r in s.ranges:
            if math.isfinite(r) and 0.1 < r < 1.6:
                pts.append((LASER[0] + r * math.cos(a), LASER[1] + r * math.sin(a)))
            a += s.angle_increment
        cands = [m for m in candidatos_face(pts, x_min=0.30, x_max=1.50) if m['centro'] is not None]
        achou = None
        for m in cands:
            c = casar(m, self.pose, self.faces)
            if c:
                achou = (m, c)
                break
        if not achou:
            return
        m, (nome, face) = achou
        nova = pose_pela_face(face, m['dist'], m['ang'], m['centro'])
        self.meds = [v for v in self.meds if agora - v[0] <= 2.0 and v[1] == nome] + [(agora, nome, nova)]
        if len(self.meds) < 3:
            return
        ps = [v[2] for v in self.meds[-3:]]
        if max(math.hypot(p[0] - ps[-1][0], p[1] - ps[-1][1]) for p in ps) > 0.05 or \
                max(abs(ang(p[2] - ps[-1][2])) for p in ps) > math.radians(3):
            return
        x = sum(p[0] for p in ps) / 3; y = sum(p[1] for p in ps) / 3
        yaw = math.atan2(sum(math.sin(p[2]) for p in ps), sum(math.cos(p[2]) for p in ps))
        dd = math.hypot(x - self.pose[0], y - self.pose[1]); da = abs(ang(yaw - self.pose[2]))
        txt = '%s: AMCL (%.2f, %.2f, %.0f) -> (%.2f, %.2f, %.0f): %.0f cm, %.1f graus' % (
            nome, self.pose[0], self.pose[1], math.degrees(self.pose[2]), x, y, math.degrees(yaw), dd * 100, math.degrees(da))
        self.meds.clear()
        if dd < 0.06 and da < math.radians(3):
            return
        if dd > 0.50 or da > math.radians(20):
            self.get_logger().warn('RELOC_MESAS: NAO corrijo (grande demais) ' + txt)
            return
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.04 ** 2
        msg.pose.covariance[35] = math.radians(3) ** 2
        self.pub.publish(msg)
        self.ultima = agora
        self.get_logger().warn('RELOC_MESAS: corrigido ' + txt)


def main():
    rclpy.init()
    no = Reloc()
    try:
        rclpy.spin(no)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
