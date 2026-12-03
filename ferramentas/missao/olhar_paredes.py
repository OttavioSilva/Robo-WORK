#!/usr/bin/env python3
"""OLHAR_PAREDES (27/11): so CALCULA (nao move nada). Para cada reta da rota, simula no mapa o que o LiDAR veria
com o robo virado para 0/90/180/270 graus e diz com qual rumo ele se localiza melhor andando (mecanum anda de lado).
Nota = pontos de parede na direcao MAIS FRACA (x ou y): 0 = so ve parede de um lado, nao sabe onde esta no outro.
Uso: olhar_paredes.py WS09 WS10 [mais pontos...]"""
import math
import os
import sys

import numpy as np
import yaml

sys.path.insert(0, os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts'))
import rota_retas as RR  # noqa: E402

PASTA = os.path.expanduser('~/mapas/arena_manual')
PONTOS = {'WS10': (2.88, 6.93, 0.0), 'WS09': (4.28, 6.93, math.pi), 'WS06': (3.15, 5.44, -math.pi / 2),
          'START1': (0.882, 5.326, 0.0), 'START2': (0.15, 4.13, 0.0)}
LIDAR_X = 0.33
# (limite do angulo em graus, alcance em m): filtro de chao atual (frente livre, lados 1,15, traseira 1,05)
ALCANCE = ((60, 3.7), (130, 1.15), (181, 1.05))


class Mapa:
    def __init__(self, pasta):
        y = yaml.safe_load(open(os.path.join(pasta, 'arena.yaml')))
        f = open(os.path.join(pasta, y['image']), 'rb')
        assert f.readline().strip() == b'P5'
        v = []
        while len(v) < 3:
            ln = f.readline()
            if not ln.startswith(b'#'):
                v += ln.split()
        self.w, self.h = int(v[0]), int(v[1])
        img = np.frombuffer(f.read(self.w * self.h), np.uint8).reshape(self.h, self.w)[::-1]
        self.dados = np.where(img < 90, 100, np.where(img > 220, 0, -1)).ravel()
        self.res, self.ox, self.oy = y['resolution'], y['origin'][0], y['origin'][1]
        self.c, self.s, self.limiar = 1.0, 0.0, 65
        self.occ = self.dados.reshape(self.h, self.w) >= 65


def ver(m, x, y, yaw, alcance=ALCANCE):
    """(pontos que informam x, pontos que informam y) vistos da pose."""
    lx, ly = x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw)
    graus = np.arange(-180, 180, 2)
    dist = np.arange(0.15, 3.7, 0.025)
    maximo = np.array([next(r for lim, r in alcance if abs(a) < lim) for a in graus])
    ang = yaw + np.radians(graus)
    i = ((lx + np.outer(np.cos(ang), dist) - m.ox) / m.res).astype(int)
    j = ((ly + np.outer(np.sin(ang), dist) - m.oy) / m.res).astype(int)
    dentro = (i >= 1) & (i < m.w - 1) & (j >= 1) & (j < m.h - 1)
    occ = np.zeros(i.shape, bool)
    occ[dentro] = m.occ[j[dentro], i[dentro]]
    nx = ny = 0
    for r in range(len(graus)):
        k = np.flatnonzero(occ[r])
        if not len(k) or dist[k[0]] > maximo[r]:
            continue
        a, b = i[r, k[0]], j[r, k[0]]
        viz = m.occ[b - 1:b + 2, a - 1:a + 2]
        if viz.shape != (3, 3):
            continue
        # face vertical (informa x): muda ao longo de x; face horizontal informa y
        gx = abs(int(viz[:, 2].sum()) - int(viz[:, 0].sum()))
        gy = abs(int(viz[2, :].sum()) - int(viz[0, :].sum()))
        nx += gx > gy
        ny += gy > gx
    return nx, ny


def main():
    nomes = sys.argv[1:] or ['WS09', 'WS10']
    m = Mapa(PASTA)
    for a, b in zip(nomes, nomes[1:]):
        ini, fim = PONTOS[a], PONTOS[b]
        plano = None
        for margem in (0.04, 0.02):
            plano = RR.plano_retas(m, ini, fim, margem=margem, limite_s=20.0)
            if plano:
                break
        print('\n== %s -> %s: %s' % (a, b, RR.descrever(plano) if plano else 'SEM ROTA DE RETAS'))
        if not plano:
            continue
        g = RR.Grade(m, 0.02)
        x, y, yaw = ini
        for p in plano:
            if p[0] == 'girar':
                yaw = p[1]
                continue
            tx, ty = p[1], p[2]
            d = math.hypot(tx - x, ty - y)
            if d > 0.2:
                am = [(x + (tx - x) * t, y + (ty - y) * t) for t in np.linspace(0, 1, max(2, int(d / 0.15) + 1))]
                print('reta (%.2f, %.2f)->(%.2f, %.2f), %.2f m; rumo do plano %.0f' % (x, y, tx, ty, d, math.degrees(yaw)))
                for k in range(4):
                    r = k * math.pi / 2
                    cabe = all(bool(g.ok(g.livre_rumo(k), *q)) for q in am)
                    notas = [min(ver(m, q[0], q[1], r)) for q in am]
                    marca = ' <- plano' if abs(RR._ang(r - yaw)) < 0.3 else ''
                    print('   olhando %4.0f: pior %2d  media %4.1f  cegos %d/%d  %s%s' % (
                        math.degrees(RR._ang(r)), min(notas), np.mean(notas), sum(n < 4 for n in notas), len(am),
                        'cabe' if cabe else 'NAO CABE', marca))
            x, y = tx, ty


if __name__ == '__main__':
    main()
