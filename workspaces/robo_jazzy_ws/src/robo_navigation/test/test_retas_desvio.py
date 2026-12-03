"""RETAS_DESVIO: logica pura no mapa manual da arena (sem ROS)."""
import math
import os
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import alinhador_passagem as A   # noqa: E402
import retas_desvio as RD        # noqa: E402
import rota_retas as RR          # noqa: E402

PASTA = os.path.expanduser('~/mapas/arena_manual')
# reta livre no vao oeste-central da arena (WS07 -> sul), rumo -90 graus
INI, FIM = (1.80, 7.00, -math.pi / 2), (1.80, 5.40, -math.pi / 2)


@pytest.fixture(scope='module')
def mapa():
    m = yaml.safe_load(open(PASTA + '/arena.yaml'))
    with open(os.path.join(PASTA, m['image']), 'rb') as f:
        assert f.readline().strip() == b'P5'
        linha = f.readline()
        while linha.startswith(b'#'):
            linha = f.readline()
        w, h = map(int, linha.split())
        f.readline()
        img = np.frombuffer(f.read(w * h), np.uint8).reshape(h, w)[::-1]
    occ = (255 - img.astype(float)) / 255 if not m.get('negate') else img / 255
    d = np.where(occ > m['occupied_thresh'], 100, np.where(occ < m['free_thresh'], 0, -1))
    return A.Mapa(m['resolution'], w, h, m['origin'][0], m['origin'][1], 0.0, d.ravel().tolist())


def poste(x, y, pose, lado=0.05):
    """pontos no base_link de um poste visto da pose."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    out = []
    for dx in np.linspace(-lado / 2, lado / 2, 3):
        for dy in np.linspace(-lado / 2, lado / 2, 3):
            ex, ey = x + dx - pose[0], y + dy - pose[1]
            out.append((c * ex + s * ey, -s * ex + c * ey))
    return out


def plano(mapa, celulas):
    m = RD.com_objetos(mapa, celulas) if celulas else mapa
    return RR.plano_retas(m, INI, FIM, pose_livre=A.pose_livre, margem=0.02, grade=RR.Grade(m, 0.02), limite_s=8.0)


def test_poste_no_caminho_e_contornado(mapa):
    livre = plano(mapa, set())
    assert livre
    cel = RD.celulas_de_um_scan(mapa, poste(1.80, 6.20, INI), INI)
    assert cel
    assert RD.plano_cruza(mapa, cel, livre, INI)
    novo = plano(mapa, cel)
    assert novo and not RD.plano_cruza(mapa, cel, novo, INI)


def test_poste_de_lado_nao_muda(mapa):
    cel = RD.celulas_de_um_scan(mapa, poste(0.90, 6.20, INI), INI)
    assert cel and not RD.plano_cruza(mapa, cel, plano(mapa, set()), INI)


def test_barreira_total_nao_inventa_rota_por_ela(mapa):
    pts = [p for x in np.arange(0.0, 7.2, 0.04) for p in poste(x, 6.20, INI)]
    cel = RD.celulas_de_um_scan(mapa, pts, INI, alcance=9.0)
    p = plano(mapa, cel)
    assert p is None or not RD.plano_cruza(mapa, cel, p, INI)


@pytest.mark.parametrize('dx,dyaw', [(0.08, 0.0), (-0.08, 0.0), (0.0, math.radians(3))])
def test_parede_com_erro_de_pose_nao_vira_objeto(mapa, dx, dyaw):
    paredes = [(mapa.ox + (i + .5) * mapa.res, mapa.oy + (j + .5) * mapa.res)
               for j in range(mapa.h) for i in range(mapa.w) if mapa.dados[j * mapa.w + i] >= mapa.limiar]
    c, s = math.cos(INI[2]), math.sin(INI[2])
    pts = [(c * (x - INI[0]) + s * (y - INI[1]), -s * (x - INI[0]) + c * (y - INI[1])) for x, y in paredes]
    errada = (INI[0] + dx, INI[1], INI[2] + dyaw)
    assert len(RD.celulas_de_um_scan(mapa, pts, errada, alcance=2.0)) == 0


def test_confirmar_pede_dois_scans():
    assert RD.confirmar([{(10, 10)}, set(), set()]) == set()
    assert RD.confirmar([{(10, 10)}, {(11, 10)}, set()]) == {(10, 10), (11, 10)}


def test_v2_picar_ineditas_e_perto(mapa):
    p = RD.picar([('mover', 2.0, 4.0), ('girar', 1.57), ('mover', 2.0, 5.0)], (0.0, 4.0, 0.0))
    movs = [q for q in p if q[0] == 'mover']
    assert movs[-1] == ('mover', 2.0, 5.0) and len(movs) == 6
    assert RD.ineditas({(5, 5), (9, 9)}, {(4, 4)}) == {(9, 9)}
    perto = (int((1.8 - mapa.ox) / mapa.res), int((6.8 - mapa.oy) / mapa.res))
    longe = (perto[0], perto[1] - 40)
    assert RD.manter_perto(mapa, {perto, longe}, INI) == {perto}
