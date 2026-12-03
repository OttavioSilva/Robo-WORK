"""Mundo Gazebo da arena principal a partir da planta cotada (arena_cotada.png, 23/11) e das estacoes.

Frame = frame map do arena.yaml manual: origem no canto interno sudoeste, x leste, y norte. Paredes de 0,16 m.
As paredes e mesas ficam altas (0,30 m) so para cortar o feixe do gpu_lidar (Z 0,12 m).
"""
import math
import os
import yaml

EST = os.path.expanduser('~/mapas/arena_manual/estacoes_arena.yaml')
ESTACIONAMENTO = (-20.0, -20.0)
# BARREIRAS (25/11): retangulos solidos que fecham uma passagem (tamanho e surpresa na prova: 3 chutes)
BARREIRAS = {'P': (0.80, 0.05), 'M': (1.20, 0.05), 'G': (2.00, 0.05)}   # BARREIRA_FINA (25/11): placas de 5 cm em pe
CAIXA = (0.16, 0.30)   # CAIXAS_30x16 (28/11): obstaculo real; yaw 0 = 30 cm ao longo de y
N_CAIXA = 4
N_BARREIRA = 2   # modelos de cada tamanho no mundo
H = 0.30
W = 0.16
LX, LY = 7.16, 9.528

# (x0, x1, y0, y1) em metros
PAREDES = [
    (-W, LX + W, -W, 0.0),                 # sul
    (-W, LX + W, LY, LY + W),              # norte
    (LX, LX + W, 0.0, LY),                 # leste
    (-W, 0.0, 0.0, 3.59),                  # oeste, abaixo do START
    (-W, 0.0, 5.938, LY),                  # oeste, acima do START
    (0.0, 0.51, 3.43, 3.59),               # toco sul do START
    (0.0, 0.51, 5.938, 6.098),             # toco norte do START
    (-W, 1.36, 4.684, 4.844),              # parede do meio, oeste (1520 externo)
    (5.64, LX, 4.684, 4.844),              # parede do meio, leste (1520)
    (4.40, 4.56, LY - 1.0, LY),            # toco norte, a DIREITA da SH03 (TOCOS_REAIS 25/11: era 2,75-2,91; editor da arena)
    (4.40, 4.56, 0.0, 1.0),                # toco sul, a DIREITA da SH01 (TOCOS_REAIS 25/11: era 2,81-2,97)
    (2.825, 4.335, 6.368, 6.528),          # parede sob WS09/WS10
    (2.825, 4.335, 3.0, 3.16),             # parede sobre WS03/WS04
]

# ARENA_FUSION (25/11): SIM_ARENA=fusion usa a arena de teste (~/mapas/arena_fusion, arena_cotada-3.pdf)
if os.environ.get('SIM_ARENA') == 'fusion':
    EST = os.path.expanduser('~/mapas/arena_fusion/estacoes_arena.yaml')
    _f = yaml.safe_load(open(EST))
    LX, LY = _f['LX'], _f['LY']
    PAREDES = [tuple(p) for p in _f['paredes']]


def _box(nome, x, y, yaw, sx, sy, sz, cor):
    return f'''
    <model name="{nome}"><static>true</static>
      <pose>{x:.4f} {y:.4f} {sz / 2:.4f} 0 0 {yaw:.5f}</pose>
      <link name="l">
        <collision name="c"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          <material><ambient>{cor}</ambient><diffuse>{cor}</diffuse></material></visual>
      </link>
    </model>'''


def mesas():
    """[(nome, cx, cy, yaw, prof, larg)] uma por mesa fisica (WS09/WS10 dividem a mesma)."""
    est = yaml.safe_load(open(EST))['estacoes']
    vistas, out = set(), []
    for n, e in est.items():
        c = tuple(round(v, 3) for v in e['centro'])
        if c in vistas:
            continue
        vistas.add(c)
        yaw = e['aproximacao'][2]
        if 'prof' in e:   # ARENA_FUSION
            out.append((n, c[0], c[1], yaw, e['prof'], e['larg']))
            continue
        larg = 0.77 if n.startswith('SH') else (0.76 if n in ('WS05', 'WS06') or n.startswith('PP') else 0.8)
        prof = 0.45 if n in ('WS05', 'WS06') else 0.5
        out.append((n, c[0], c[1], yaw, prof, larg))
    return out


def poligonos():
    """Retangulos (lista de 4 vertices) de paredes e mesas para medir folga na verdade."""
    polys = [[(a, c), (b, c), (b, d), (a, d)] for a, b, c, d in PAREDES]
    for _, cx, cy, yaw, prof, larg in mesas():
        polys.append(retangulo(cx, cy, yaw, prof, larg))
    return polys


def retangulo(cx, cy, yaw, sx, sy):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + c * dx - s * dy, cy + s * dx + c * dy)
            for dx, dy in ((sx / 2, sy / 2), (-sx / 2, sy / 2), (-sx / 2, -sy / 2), (sx / 2, -sy / 2))]


def mundo_sdf(robo, n_obst=3):
    import sys
    sys.path.insert(0, os.path.expanduser('~/sim_encosto'))
    import mundo as base
    paredes = ''.join(_box('parede_%d' % i, (a + b) / 2, (c + d) / 2, 0.0, b - a, d - c, H, '0.15 0.4 0.85 1')
                      for i, (a, b, c, d) in enumerate(PAREDES))
    cores = {'WS': '0.1 0.65 0.25 1', 'SH': '0.1 0.2 0.55 1', 'PP': '0.95 0.55 0.1 1', 'ME': '0.1 0.65 0.25 1'}   # ARENA_FUSION: ME(SA)
    tabs = ''.join(_box('mesa_%s' % n, cx, cy, yaw, prof, larg, H, cores[n[:2]])
                   for n, cx, cy, yaw, prof, larg in mesas())
    # obstaculo da regra: >= 5x5x40 cm
    obst = ''.join(_box('obst_%d' % i, ESTACIONAMENTO[0] - i, ESTACIONAMENTO[1], 0.0, 0.05, 0.05, 0.40,
                        '0.9 0.1 0.1 1') for i in range(n_obst))
    barr = ''.join(_box('barreira_%s%d' % (t, i), ESTACIONAMENTO[0] + 5 + 3 * i, ESTACIONAMENTO[1] - 3 * k, 0.0,
                        sx, sy, H, '0.55 0.3 0.75 1')
                   for k, (t, (sx, sy)) in enumerate(sorted(BARREIRAS.items())) for i in range(N_BARREIRA))
    barr += ''.join(_box('caixa_%d' % i, ESTACIONAMENTO[0] - 2 * i, ESTACIONAMENTO[1] + 4, 0.0, CAIXA[0], CAIXA[1], 0.40,
                         '0.9 0.45 0.05 1') for i in range(N_CAIXA))
    return base.mundo_sdf({}, robo=robo, n_obst=0).replace(
        '<model name="robo">', paredes + tabs + obst + barr + '\n    <model name="robo">', 1)
