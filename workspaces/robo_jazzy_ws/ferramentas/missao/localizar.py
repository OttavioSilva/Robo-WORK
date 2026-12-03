#!/usr/bin/env python3
"""LOCALIZAR (27/11): acha o robo no mapa da arena pelo LiDAR e encaixa o AMCL (um "2D Pose Estimate" automatico).

  1. confere a pose atual do AMCL; se o encaixe ja e bom, nao faz nada;
  2. procura no mapa INTEIRO (todos os rumos), com o corpo fora das paredes e o raio sem atravessar parede;
  3. na duvida (encaixe fraco ou dois lugares parecidos) e com --girar, gira 90 graus parado (so se o
     circulo do giro estiver livre), junta o que o LiDAR viu nos varios rumos (pela /odom) e procura de novo;
  4. publica /initialpose so quando um lugar ganha com folga.

Uso: localizar.py [--girar] [--so-olhar] [--forcar] [--perto]    (--perto: so +-0,8 m da pose atual / do clique no RViz)
Saida: linha final "LOCALIZAR: OK|DUVIDA|FALHOU ..." e codigo 0|2|1.
"""
import argparse
import math
import os
import subprocess
import sys
import time

import numpy as np
import yaml
from PIL import Image

BOM = 0.80        # encaixe da pose atual a partir do qual nao mexe
ACEITA = 0.75     # encaixe minimo para publicar
FOLGA = 0.06      # o 1o precisa ganhar do 2o lugar (distinto) por isto
LX, LY = 0.330, 0.005


class Mapa:
    def __init__(self, pasta):
        m = yaml.safe_load(open(os.path.join(pasta, 'arena.yaml')))
        self.r = m['resolution']
        self.ox, self.oy = m['origin'][:2]
        img = np.array(Image.open(os.path.join(pasta, m['image'])).convert('L'))[::-1]
        self.occ = img < 90
        self.livre = img > 250
        D = np.full(self.occ.shape, 9.0)
        D[self.occ] = 0
        for k in range(1, 9):
            g = D <= k - 1
            n = g.copy()
            n[1:] |= g[:-1]
            n[:-1] |= g[1:]
            n[:, 1:] |= g[:, :-1]
            n[:, :-1] |= g[:, 1:]
            D[(D > k) & n] = k
        self.D = D
        self.peso = np.exp(-(D / 1.5) ** 2)
        self.B = np.array([(x, y) for x in np.arange(-0.19, 0.36, 0.05) for y in np.arange(-0.29, 0.30, 0.05)])

    def ij(self, X, Y):
        i = ((X - self.ox) / self.r).astype(int).clip(0, self.occ.shape[1] - 1)
        j = ((Y - self.oy) / self.r).astype(int).clip(0, self.occ.shape[0] - 1)
        return j, i

    def nota(self, x, y, th, P, O):
        """-> (encaixe 0..1, nota continua). P: pontos no referencial do robo; O: origem do raio de cada ponto."""
        c, s = math.cos(th), math.sin(th)
        if self.occ[self.ij(x + c * self.B[:, 0] - s * self.B[:, 1], y + s * self.B[:, 0] + c * self.B[:, 1])].any():
            return 0.0, 0.0
        X, Y = x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1]
        qx, qy = x + c * O[:, 0] - s * O[:, 1], y + s * O[:, 0] + c * O[:, 1]
        d = self.D[self.ij(X, Y)].copy()
        atravessa = np.zeros(len(P), bool)
        for f in (0.2, 0.35, 0.5, 0.62, 0.74, 0.84):
            atravessa |= self.occ[self.ij(qx + f * (X - qx), qy + f * (Y - qy))]
        d[atravessa] = 9.0
        return float((d <= 2).mean()), float(np.exp(-(d / 1.5) ** 2).mean())

    def procurar(self, P, O, centro=None, raio=0.8):
        """busca grossa (so a nota dos pontos) + refino dos melhores com as restricoes. -> [(nota, enc, x, y, th)]"""
        j, i = np.nonzero(self.livre)
        passo = 3   # 15 cm
        m = (j % passo == 0) & (i % passo == 0)
        xs = self.ox + (i[m] + 0.5) * self.r
        ys = self.oy + (j[m] + 0.5) * self.r
        if centro is not None:
            m = np.hypot(xs - centro[0], ys - centro[1]) <= raio
            xs, ys = xs[m], ys[m]
        sub = P[::max(1, len(P) // 120)]
        cand = []
        for g in range(0, 360, 5):
            th = math.radians(g)
            c, s = math.cos(th), math.sin(th)
            X = xs[:, None] + c * sub[:, 0] - s * sub[:, 1]
            Y = ys[:, None] + s * sub[:, 0] + c * sub[:, 1]
            v = self.peso[self.ij(X, Y)].mean(axis=1)
            for k in np.argsort(v)[-40:]:
                cand.append((float(v[k]), float(xs[k]), float(ys[k]), th))
        cand.sort(reverse=True)
        res = []
        for _, x, y, th in cand[:250]:
            if any(math.hypot(x - r[2], y - r[3]) < 0.25 and abs(ang(th - r[4])) < math.radians(12) for r in res):
                continue
            best = (0.0, 0.0, x, y, th)
            for passo_xy, passo_t, n in ((0.06, 3.0, 1), (0.025, 1.0, 1)):
                _, _, bx, by, bt = best
                for dt in np.arange(-n - 1, n + 2) * math.radians(passo_t):
                    for dx in np.arange(-n - 1, n + 2) * passo_xy:
                        for dy in np.arange(-n - 1, n + 2) * passo_xy:
                            e, v = self.nota(bx + dx, by + dy, bt + dt, P, O)
                            if v > best[0]:
                                best = (v, e, bx + dx, by + dy, bt + dt)
            if best[0] > 0:
                res.append(best)
            if len(res) >= 25:
                break
        res.sort(reverse=True)
        return res


def ang(a):
    return math.atan2(math.sin(a), math.cos(a))


def decidir(res):
    """-> (melhor, segundo distinto ou None, ok)."""
    if not res:
        return None, None, False
    a = res[0]
    b = next((r for r in res[1:] if math.hypot(r[2] - a[2], r[3] - a[3]) > 0.35 or abs(ang(r[4] - a[4])) > 0.35), None)
    ok = a[1] >= ACEITA and (b is None or a[0] - b[0] >= FOLGA)
    return a, b, ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--girar', action='store_true')
    ap.add_argument('--so-olhar', action='store_true')
    ap.add_argument('--forcar', action='store_true', help='procura mesmo com encaixe atual bom')
    ap.add_argument('--perto', action='store_true')
    ap.add_argument('--mapa', default=None)
    ap.add_argument('--bom', type=float, default=BOM, help='nao mexe se o encaixe atual for >= isto')
    a = ap.parse_args()
    pasta = a.mapa
    if pasta is None:   # o mapa com que o map_server subiu
        r = subprocess.run(['pgrep', '-af', 'localizacao_amcl.launch.py'], capture_output=True, text=True).stdout
        import re
        m = re.search(r'mapa:=(\S+)/arena\.yaml', r)
        pasta = m.group(1) if m else os.path.expanduser('~/mapas/arena_manual')
    mapa = Mapa(pasta)

    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener
    rclpy.init()
    no = rclpy.create_node('localizar')
    buf = Buffer()
    TransformListener(buf, no)
    scans, odom = [], [None]

    def ao_odom(m):
        q = m.pose.pose.orientation
        odom[0] = (m.pose.pose.position.x, m.pose.pose.position.y, math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z))
    no.create_subscription(LaserScan, '/scan_front', scans.append, qos_profile_sensor_data)
    no.create_subscription(Odometry, '/odom', ao_odom, 20)
    pub_pose = no.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    pub_vel = no.create_publisher(TwistStamped, '/cmd_vel', 10)

    def spin(s):
        t = time.time()
        while time.time() - t < s:
            rclpy.spin_once(no, timeout_sec=0.05)

    def pontos():
        scans.clear()
        spin(1.8)
        P = []
        for m in scans[-8:]:
            for i, d in enumerate(m.ranges):
                if math.isfinite(d) and 0.15 < d < 4.5:
                    q = m.angle_min + i * m.angle_increment
                    P.append((LX + d * math.cos(q), LY + d * math.sin(q)))
        return np.array(P[::2])

    def pose_amcl():
        try:
            t = buf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
        except Exception:  # noqa: BLE001
            return None
        q = t.rotation
        return t.translation.x, t.translation.y, math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)

    def mandar(wz):
        m = TwistStamped()
        m.header.stamp = no.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.angular.z = float(wz)
        pub_vel.publish(m)

    def girar90():
        spin(0.3)
        P = pontos()
        # circulo do giro: nada a menos de 0,53 m do centro (quina a 0,50)
        perto = np.hypot(P[:, 0], P[:, 1])
        fora_corpo = ~((P[:, 0] > -0.23) & (P[:, 0] < 0.39) & (np.abs(P[:, 1]) < 0.34))
        if (perto[fora_corpo] < 0.53).sum() > 3:
            print('LOCALIZAR: nao giro: ha algo a %.2f m do centro (preciso 0,53)' % perto[fora_corpo].min())
            return False
        y0 = odom[0][2]
        t = time.time()
        try:
            while time.time() - t < 12 and abs(ang(odom[0][2] - y0)) < math.radians(85):
                mandar(0.30)
                rclpy.spin_once(no, timeout_sec=0.02)
                time.sleep(0.03)
                s = scans[-1] if scans else None
                if s is not None:   # algo entrou no circulo durante o giro: para
                    n_perto = 0
                    for i, d in enumerate(s.ranges):
                        if math.isfinite(d) and d > 0.15:
                            q = s.angle_min + i * s.angle_increment
                            x, y = LX + d * math.cos(q), d * math.sin(q)
                            n_perto += (math.hypot(x, y) < 0.50 and not (-0.23 < x < 0.39 and abs(y) < 0.34))
                    if n_perto > 3:
                        print('LOCALIZAR: parei o giro: algo entrou no circulo')
                        return False
        finally:
            for _ in range(8):
                mandar(0.0)
                time.sleep(0.03)
        return True

    try:
        spin(2.5)
        P = pontos()
        if len(P) < 60 or odom[0] is None:
            print('LOCALIZAR: FALHOU sem scan/odom (%d pontos)' % len(P))
            return 1
        O = np.tile((LX, LY), (len(P), 1))
        atual = pose_amcl()
        if atual:
            e = mapa.nota(*atual, P, O)[0]
            print('LOCALIZAR: pose atual (%.2f, %.2f, %.0f g) encaixe %.2f' % (
                atual[0], atual[1], math.degrees(atual[2]), e))
            if e >= a.bom and not a.forcar:
                print('LOCALIZAR: OK ja esta encaixado')
                return 0
        base = odom[0]                      # referencial das vistas acumuladas
        vistas_P, vistas_O = [P], [O]
        for volta in range(4):
            P, O = np.vstack(vistas_P), np.vstack(vistas_O)
            agora = odom[0]
            centro = (atual[0], atual[1]) if (a.perto and atual) else None
            res = mapa.procurar(P, O, centro)   # no referencial da pose "base"
            m, s2, ok = decidir(res)
            for r in res[:3]:
                print('LOCALIZAR:   candidato (%.2f, %.2f, %.0f g) encaixe %.2f nota %.3f' % (
                    r[2], r[3], math.degrees(ang(r[4])), r[1], r[0]))
            if ok or not a.girar or volta == 3:
                break
            print('LOCALIZAR: duvida: giro 90 graus e olho de novo (%d/3)' % (volta + 1))
            if not girar90():
                break
            Pn = pontos()
            # leva os pontos novos para o referencial "base" pela odometria
            dx, dy = odom[0][0] - base[0], odom[0][1] - base[1]
            c, s_ = math.cos(base[2]), math.sin(base[2])
            tx, ty, th = c * dx + s_ * dy, -s_ * dx + c * dy, ang(odom[0][2] - base[2])
            R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
            vistas_P.append(Pn @ R.T + (tx, ty))
            vistas_O.append(np.tile(R @ (LX, LY) + (tx, ty), (len(Pn), 1)))
        if m is None:
            print('LOCALIZAR: FALHOU nenhum lugar compativel no mapa')
            return 1
        # pose AGORA = pose base achada + o que andou/girou desde a base (odom)
        dx, dy = odom[0][0] - base[0], odom[0][1] - base[1]
        c, s_ = math.cos(base[2]), math.sin(base[2])
        tx, ty, th = c * dx + s_ * dy, -s_ * dx + c * dy, ang(odom[0][2] - base[2])
        x = m[2] + math.cos(m[4]) * tx - math.sin(m[4]) * ty
        y = m[3] + math.sin(m[4]) * tx + math.cos(m[4]) * ty
        rumo = ang(m[4] + th)
        desc = '(%.2f, %.2f, %.0f g) encaixe %.2f' % (x, y, math.degrees(rumo), m[1])
        if not ok:
            print('LOCALIZAR: DUVIDA melhor %s; 2o lugar %s. Nao mudei o AMCL.' % (
                desc, '(%.2f, %.2f, %.0f g)' % (s2[2], s2[3], math.degrees(ang(s2[4]))) if s2 else '-'))
            return 2
        if a.so_olhar:
            print('LOCALIZAR: OK (so olhei) estou em ' + desc)
            return 0
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(rumo / 2), math.cos(rumo / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.02
        msg.pose.covariance[35] = 0.02
        for _ in range(10):
            spin(0.1)
        pub_pose.publish(msg)
        spin(2.0)
        print('LOCALIZAR: OK AMCL encaixado em ' + desc)
        return 0
    finally:
        mandar(0.0)
        no.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
