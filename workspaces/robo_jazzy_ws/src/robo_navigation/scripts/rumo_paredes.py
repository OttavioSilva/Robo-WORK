"""RUMO_PAREDES (28/11): angulo do robo em relacao as paredes, so pelo LiDAR (as paredes da arena sao retas
nos eixos do mapa). Nao depende do AMCL, que no fim da sim errou ate 6 graus. Funcao pura (numpy), sem ROS."""
import math

import numpy as np


def desvio(pts_base, passo=8, vao=0.12, comp_min=0.15, erro_reta=0.015, n_min=25, concentra=0.6,
           alcance=3.5):
    """pts_base: pontos (x, y) em base_link na ordem do scan. Devolve o giro (rad, +- 45 graus) que alinha o
    robo com o eixo das paredes mais proximo, ou None se nao houver retas suficientes e concordantes."""
    p = np.asarray([q for q in pts_base if math.hypot(q[0], q[1]) <= alcance], dtype=float)
    ang, peso = [], []
    for i in range(0, len(p) - passo, 2):
        s = p[i:i + passo + 1]
        if np.hypot(*np.diff(s, axis=0).T).max() > vao:
            continue
        c = s - s.mean(0)
        val, vec = np.linalg.eigh(c.T @ c / len(s))
        proj = c @ vec[:, 1]
        comp = proj.max() - proj.min()
        if comp < comp_min or math.sqrt(max(val[0], 0.0)) > erro_reta:
            continue
        ang.append(math.atan2(vec[1, 1], vec[0, 1]))
        peso.append(comp)
    if len(ang) < n_min:
        return None
    ang, peso = np.array(ang), np.array(peso)
    # moda (histograma de 1 grau, modulo 90) e media so dos segmentos a ate 5 graus dela
    m = np.mod(ang + math.pi / 4, math.pi / 2) - math.pi / 4
    h, bordas = np.histogram(np.degrees(m), bins=90, range=(-45, 45), weights=peso)
    h = h + np.roll(h, 1) + np.roll(h, -1)
    k = int(np.argmax(h))
    moda = math.radians((bordas[k] + bordas[k + 1]) / 2)
    d = np.mod(m - moda + math.pi / 4, math.pi / 2) - math.pi / 4
    dentro = np.abs(d) <= math.radians(5.0)
    if peso[dentro].sum() < concentra * peso.sum():
        return None
    return float(moda + np.average(d[dentro], weights=peso[dentro]))
