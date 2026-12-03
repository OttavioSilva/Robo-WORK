"""RETAS_DESVIO (28/11/2026): objetos vistos pelo LiDAR que nao estao no mapa, para a ROTA_RETAS contornar.

Funcoes puras (numpy), testaveis sem ROS. Um "objeto" e uma celula do mapa:
  - LIVRE no mapa e a mais de `dist_parede` de qualquer celula ocupada (erro de pose nao vira objeto);
  - vista em pelo menos `min_scans` scans diferentes, com o robo parado.
Nada e gravado entre destinos (sem memoria que cerque o robo).
"""
import math
import time

import numpy as np

import rota_retas as RR


def celulas_de_um_scan(mapa, pts_base, pose, alcance=2.5, dist_parede=0.15):
    """{(i, j)} das celulas de objeto de um scan. pts_base no base_link; pose = (x, y, yaw) no mapa."""
    if not len(pts_base):
        return set()
    p = np.asarray(pts_base, dtype=float).reshape(-1, 2)
    x0, x1, y0, y1 = RR.CORPO
    corpo = (p[:, 0] >= x0) & (p[:, 0] <= x1) & (p[:, 1] >= y0) & (p[:, 1] <= y1)
    p = p[~corpo & (np.hypot(p[:, 0], p[:, 1]) <= alcance)]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    mx = pose[0] + c * p[:, 0] - s * p[:, 1]
    my = pose[1] + s * p[:, 0] + c * p[:, 1]
    i = np.floor((mx - mapa.ox) / mapa.res).astype(int)
    j = np.floor((my - mapa.oy) / mapa.res).astype(int)
    d = np.asarray(mapa.dados, dtype=np.int16).reshape(mapa.h, mapa.w)
    n = int(math.ceil(dist_parede / mapa.res))
    achados = set()
    for a, b in set(zip(i.tolist(), j.tolist())):
        if not (0 <= a < mapa.w and 0 <= b < mapa.h) or d[b, a] < 0:
            continue
        if any(d[b + v, a + u] >= mapa.limiar
               for u in range(-n, n + 1) for v in range(-n, n + 1)
               if u * u + v * v <= n * n and 0 <= a + u < mapa.w and 0 <= b + v < mapa.h):
            continue
        achados.add((a, b))
    return achados


def confirmar(conjuntos, min_scans=2):
    """celulas presentes (ou com vizinha) em >= min_scans dos scans: o ponto de um poste fino pula de celula."""
    todas = set().union(*conjuntos) if conjuntos else set()
    return {(a, b) for a, b in todas
            if sum(any((a + u, b + v) in s for u in (-1, 0, 1) for v in (-1, 0, 1)) for s in conjuntos) >= min_scans}


def _dados(mapa, celulas, base, dilatar):
    d = base.reshape(mapa.h, mapa.w)
    for a, b in celulas:
        d[max(0, b - dilatar):b + dilatar + 1, max(0, a - dilatar):a + dilatar + 1] = 100
    return d.ravel().tolist()


def com_objetos(mapa, celulas, dilatar=1):
    """Copia do mapa com os objetos (engordados `dilatar` celulas: folga extra e vale no ocupado_firme)."""
    base = np.array(mapa.dados, dtype=np.int16)
    return _copia(mapa, _dados(mapa, celulas, base, dilatar))


def so_objetos(mapa, celulas, dilatar=1):
    base = np.zeros(mapa.w * mapa.h, dtype=np.int16)
    return _copia(mapa, _dados(mapa, celulas, base, dilatar))


def _copia(mapa, dados):
    yaw = math.atan2(mapa.s, mapa.c)
    return type(mapa)(mapa.res, mapa.w, mapa.h, mapa.ox, mapa.oy, yaw, dados, limiar_ocupado=mapa.limiar)


def plano_cruza(mapa, celulas, plano, pose, margem=0.02):
    """O que resta do plano bate em algum OBJETO? (so os objetos: a parede do mapa nao conta aqui)."""
    if not celulas:
        return False
    g = RR.Grade(so_objetos(mapa, celulas), margem)
    pos, k = (pose[0], pose[1]), round(pose[2] / (math.pi / 2)) % 4
    giro = None
    for q in plano:
        if q[0] == 'girar':
            k = round(q[1] / (math.pi / 2)) % 4
            giro = g.livre_giro() if giro is None else giro
            if not g.ok(giro, *pos):
                return True
        else:
            if not g.reta_livre(k, pos, (q[1], q[2])):
                return True
            pos = (q[1], q[2])
    return False


# ---------------- RETAS_DESVIO2 (28/11) ----------------
def manter_perto(mapa, celulas, pose, raio=3.0):   # MEMORIA_TRECHO (28/11): 0,8 -> 3,0 (BTT2: esquecia o bloqueio total e ia e voltava)
    """Das celulas antigas ficam so as perto do robo (zona que o LiDAR pode nao rever); longe vale o scan novo:
    o erro de pose acumulava objetos fantasmas (c05: 52 celulas, sem rota)."""
    return {(i, j) for i, j in celulas
            if math.hypot(mapa.ox + (i + .5) * mapa.res - pose[0], mapa.oy + (j + .5) * mapa.res - pose[1]) <= raio}


def ineditas(novas, antigas):
    """novas sem as coladas (1 celula) nas ja conhecidas: o ponto que pula de celula nao e objeto novo."""
    return {(a, b) for a, b in novas
            if not any((a + u, b + v) in antigas for u in (-1, 0, 1) for v in (-1, 0, 1))}


def picar(plano, inicio, pedaco=1.2):   # DESVIO_RAPIDO (28/11): 0,6 -> 1,2 (BTT2: 245 s por trecho)
    """cada reta em pedacos <= `pedaco`, para olhar de novo e corrigir o desvio lateral entre eles."""
    saida, pos = [], (inicio[0], inicio[1])
    for q in plano:
        if q[0] != 'mover':
            saida.append(q)
            continue
        n = max(1, int(math.ceil(math.hypot(q[1] - pos[0], q[2] - pos[1]) / pedaco - 1e-6)))
        for k in range(1, n + 1):
            saida.append(('mover', pos[0] + (q[1] - pos[0]) * k / n, pos[1] + (q[2] - pos[1]) * k / n))
        pos = (q[1], q[2])
    return saida


# ---------------- RETAS_DESVIO3 (28/11) ----------------
def planejar(mapa, celulas, inicio, goal, pose_livre=None, limite_s=8.0, folga_ini=0.20, total_s=12.0):
    """-> (plano, descricao da tentativa) ou (None, None). Com objetos, tenta em ordem:
    folgada -> fina (passo 2,5 cm: a janela entre mureta e caixa pode ter 7 cm) -> celula sem engordar ->
    saindo do aperto (vai ate o ponto livre mais perto, no rumo atual, e planeja de la)."""
    fim = time.monotonic() + total_s
    resta = lambda lim: max(0.2, min(lim, fim - time.monotonic()))
    tentativas = (('normal', 1, 0.05), ('fina', 1, 0.025), ('sem engordar', 0, 0.025))
    for nome, dil, passo in tentativas:
        m = com_objetos(mapa, celulas, dil)
        g = RR.Grade(m, 0.02)
        p = RR.plano_retas(m, inicio, goal, pose_livre=pose_livre, margem=0.02, passo=passo, grade=g,
                           limite_s=resta(limite_s))
        if p:
            return p, nome
    k = round(inicio[2] / (math.pi / 2)) % 4
    livre = g.livre_rumo(k)   # g e m: os da ultima tentativa (sem engordar)
    if g.ok(livre, *inicio[:2]):
        return None, None
    passos = np.arange(-folga_ini, folga_ini + 1e-9, 0.025)
    perto = sorted(((float(u), float(v)) for u in passos for v in passos), key=lambda q: math.hypot(*q))
    tentados = []
    for u, v in perto:
        S = (inicio[0] + u, inicio[1] + v)
        if len(tentados) >= 6 or time.monotonic() > fim:
            break
        if not g.ok(livre, *S) or any(math.hypot(S[0] - a, S[1] - b) < 0.06 for a, b in tentados):
            continue
        tentados.append(S)
        p = RR.plano_retas(m, (S[0], S[1], inicio[2]), goal, pose_livre=pose_livre, margem=0.02, passo=0.025,
                           grade=g, limite_s=resta(2.0))
        if p:
            return [('mover', S[0], S[1])] + p, 'saindo do aperto (%.0f cm)' % (100 * math.hypot(u, v))
    return None, None
