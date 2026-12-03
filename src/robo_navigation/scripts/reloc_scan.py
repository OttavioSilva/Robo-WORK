"""RELOC_SCAN (26/11/2026): relocalizacao por casamento do scan com o mapa, com o robo PARADO.

Na sim BTT1 (arena grande, Delta-2D) o erro do AMCL cresceu trecho a trecho (12 -> 21 -> 36 -> 64 cm) e o robo
girou raspando a SH03 / a parede do meio. Com o robo parado numa esquina da rota de retas, procura em volta da
pose atual (+-raio, +-ang) a pose em que os pontos do scan caem mais perto das paredes do mapa (campo de
distancia). So corrige se a melhora for clara e o encaixe bom; em corredor ambiguo a melhora e pequena e nada muda.

corrigir(mapa, pose, pts_base) -> dict(pose=(x, y, yaw), ganho, encaixe, n, desloc, dyaw) ou None
Funcoes puras (numpy + scipy), testaveis sem ROS.
"""
import math

import numpy as np

_CAMPO = {}


def campo_distancia(mapa):
    """distancia (m) de cada celula ate a celula ocupada mais proxima (cache por mapa)."""
    ck = (id(mapa.dados), mapa.w, mapa.h)
    d = _CAMPO.get(ck)
    if d is None:
        from scipy.ndimage import distance_transform_edt
        g = np.asarray(mapa.dados, dtype=np.int16).reshape(mapa.h, mapa.w)
        ocup = g >= mapa.limiar
        d = distance_transform_edt(~ocup) * mapa.res
        _CAMPO.clear()
        _CAMPO[ck] = d
    return d


def _pontuar(d, mapa, px, py, sigma):
    """px, py: [..., n] em metros no mapa -> soma de exp(-d^2/2s^2) e fracao de pontos a < 5 cm."""
    i = np.floor((px - mapa.ox) / mapa.res).astype(np.int64)
    j = np.floor((py - mapa.oy) / mapa.res).astype(np.int64)
    fora = (i < 0) | (j < 0) | (i >= mapa.w) | (j >= mapa.h)
    i = np.clip(i, 0, mapa.w - 1)
    j = np.clip(j, 0, mapa.h - 1)
    dist = np.where(fora, 1.0, d[j, i])
    return np.exp(-dist * dist / (2 * sigma * sigma)).sum(-1), (dist < 0.05).mean(-1)


def corrigir(mapa, pose, pts_base, raio=0.40, passo=0.04, ang=math.radians(9), passo_a=math.radians(1.5),   # BORDA_ANG: 6->9
             sigma=0.05, alcance=3.5, ganho_min=1.15, encaixe_min=0.45, desloc_min=0.04, dyaw_min=math.radians(1.5),
             n_min=60):
    if abs(mapa.s) > 1e-6 or mapa.c < 0:
        return None   # mapa girado: nao suportado (o da arena nao e)
    p = np.asarray([q for q in pts_base if math.hypot(q[0], q[1]) <= alcance], dtype=float)
    if len(p) < n_min:
        return None
    longe = int((np.hypot(p[:, 0], p[:, 1]) > 0.8).sum())   # BORDA_ANG (27/11): colado na mesa = um plano so
    if len(p) > 400:   # sub-amostra uniforme (velocidade)
        p = p[np.linspace(0, len(p) - 1, 400).astype(int)]
    d = campo_distancia(mapa)
    x0, y0, a0 = pose
    melhor = None
    da = np.arange(-ang, ang + 1e-9, passo_a)
    dxy = np.arange(-raio, raio + 1e-9, passo)
    DX, DY = np.meshgrid(dxy, dxy, indexing='ij')
    DX, DY = DX.ravel()[:, None], DY.ravel()[:, None]
    atual = None
    for a in da:
        c, s = math.cos(a0 + a), math.sin(a0 + a)
        wx = x0 + c * p[:, 0] - s * p[:, 1]
        wy = y0 + s * p[:, 0] + c * p[:, 1]
        sc, enc = _pontuar(d, mapa, wx[None, :] + DX, wy[None, :] + DY, sigma)
        k = int(np.argmax(sc))
        if melhor is None or sc[k] > melhor[0]:
            melhor = (float(sc[k]), float(enc[k]), float(DX[k, 0]), float(DY[k, 0]), float(a))
        if abs(a) < passo_a / 2:
            k0 = int(np.argmin(DX[:, 0] ** 2 + DY[:, 0] ** 2))
            atual = (float(sc[k0]), float(enc[k0]))
    if melhor is None or atual is None:
        return None
    sc, enc, dx, dy, a = melhor
    ganho = sc / max(atual[0], 1e-6)
    res = dict(pose=(x0 + dx, y0 + dy, math.atan2(math.sin(a0 + a), math.cos(a0 + a))), ganho=ganho,
               encaixe=enc, encaixe_atual=atual[1], n=len(p), desloc=math.hypot(dx, dy), dyaw=a)
    # na borda da busca = talvez ainda mais longe: nao confia
    res['longe'] = longe
    if abs(dx) >= raio - 1e-6 or abs(dy) >= raio - 1e-6 or abs(a) >= ang - passo_a / 2:   # BORDA_ANG: angulo tambem
        res['motivo'] = 'borda da busca'
        return res
    if longe < 40:
        res['motivo'] = 'poucos pontos longe (%d): colado numa face' % longe
        return res
    if ganho < ganho_min or enc < encaixe_min:
        res['motivo'] = 'melhora pequena ou encaixe ruim'
        return res
    if res['desloc'] < desloc_min and abs(a) < dyaw_min:
        res['motivo'] = 'ja esta certo'
        return res
    res['motivo'] = None
    return res
