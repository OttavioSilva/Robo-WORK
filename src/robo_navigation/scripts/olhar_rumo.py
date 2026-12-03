"""OLHAR_PAREDES (27/11): troca o rumo de cada reta da ROTA_RETAS para o que deixa o LiDAR ver mais parede nas
DUAS direcoes (mecanum anda de lado). Nao muda os pontos da rota. Re so em reta curta; o rumo da ultima reta
(chegada na mesa) fica como no plano. So troca de rumo onde o giro cabe."""
import math

import numpy as np

import rota_retas as RR

LIDAR_X = 0.33
ALCANCE = ((60, 3.7), (130, 1.15), (181, 1.05))   # filtro de chao: frente, lados, traseira
PESO_LADO, PESO_RE, PESO_GIRO = 0.15, 0.25, 0.20
RE_MAX = 0.6


def ver(occ, res, ox, oy, x, y, yaw):
    """(pontos de parede que informam x, que informam y) vistos do robo nessa pose."""
    h, w = occ.shape
    lx, ly = x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw)
    graus = np.arange(-180, 180, 2)
    dist = np.arange(0.15, 3.7, 0.025)
    maximo = np.array([next(r for lim, r in ALCANCE if abs(a) < lim) for a in graus])
    ang = yaw + np.radians(graus)
    i = ((lx + np.outer(np.cos(ang), dist) - ox) / res).astype(int)
    j = ((ly + np.outer(np.sin(ang), dist) - oy) / res).astype(int)
    dentro = (i >= 1) & (i < w - 1) & (j >= 1) & (j < h - 1)
    bate = np.zeros(i.shape, bool)
    bate[dentro] = occ[j[dentro], i[dentro]]
    nx = ny = 0
    for r in range(len(graus)):
        k = np.flatnonzero(bate[r])
        if not len(k) or dist[k[0]] > maximo[r]:
            continue
        a, b = i[r, k[0]], j[r, k[0]]
        viz = occ[b - 1:b + 2, a - 1:a + 2].astype(int)
        gx = abs(viz[:, 2].sum() - viz[:, 0].sum())   # face vertical informa x
        gy = abs(viz[2, :].sum() - viz[0, :].sum())
        nx += gx > gy
        ny += gy > gx
    return int(nx), int(ny)


def _k(yaw):
    return int(round(yaw / (math.pi / 2))) % 4


def aplicar(mapa, inicio, plano, margem=0.02):
    """Plano novo (mesmo formato) ou o proprio plano se algo nao fechar."""
    g = RR.Grade(mapa, margem)
    occ = (np.asarray(mapa.dados, np.int16).reshape(mapa.h, mapa.w) >= 65)
    x, y, yaw = inicio
    retas, fim = [], None
    for p in plano:
        if p[0] == 'girar':
            yaw = fim = p[1]
        else:
            retas.append(((x, y), (p[1], p[2]), yaw))
            x, y, fim = p[1], p[2], None
    if len(retas) < 2:
        return plano
    k0 = _k(inicio[2])
    custos = {k0: (0.0, [])}   # rumo atual -> (custo, rumos escolhidos)
    for n, (a, b, plan_yaw) in enumerate(retas):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        pts = [(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
               for t in np.linspace(0, 1, max(2, int(d / 0.15) + 1))]
        curso = math.atan2(b[1] - a[1], b[0] - a[0])
        novo = {}
        for k in range(4):
            r = k * math.pi / 2
            do_plano = k == _k(plan_yaw)
            if n == len(retas) - 1 and not do_plano:
                continue
            rel = abs(RR._ang(curso - r))
            re = rel > math.radians(135)
            lado = math.radians(45) < rel <= math.radians(135)
            if not do_plano and ((re and d > RE_MAX) or not all(g.ok(g.livre_rumo(k), *q) for q in pts)):
                continue
            nota = np.mean([min(min(ver(occ, mapa.res, mapa.ox, mapa.oy, q[0], q[1], r)), 15) / 15 for q in pts])
            custo = d * (1.0 - nota + PESO_LADO * lado + PESO_RE * re)
            for ka, (c, esc) in custos.items():
                quartos = min((k - ka) % 4, (ka - k) % 4)
                planejado = do_plano and (n == 0 or ka == _k(retas[n - 1][2]))
                if quartos and not planejado and not g.ok(g.livre_giro(), *a):
                    continue
                total = c + custo + PESO_GIRO * quartos
                if k not in novo or total < novo[k][0]:
                    novo[k] = (total, esc + [k])
        if not novo:
            return plano
        custos = novo
    escolha = min(custos.values())[1]
    saida, ka = [], k0
    for (a, b, plan_yaw), k in zip(retas, escolha):
        if k != ka:
            saida.append(('girar', RR._ang(k * math.pi / 2)))
            ka = k
        saida.append(('mover', b[0], b[1]))
    if fim is not None:
        saida.append(('girar', fim))
    return saida
