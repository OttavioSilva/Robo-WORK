"""TREINO_PEGADA (26/11): correcao da pegada aprendida com tentativas avaliadas por quem testa.

Cada tentativa vira uma linha de config/treino_pegada.csv:
  mesa_cm, x, y (onde a camera viu o cubo, robo_base, m), dx, dy, dz (correcao usada, m),
  erro_x, erro_y, erro_z (o que a pessoa viu, m), resultado (pegou / errou), hora.

Convencao do erro (o que a GARRA fez em relacao ao cubo):
  erro_x > 0 : passou do cubo (foi mais longe do robo)      < 0 : ficou curta
  erro_y > 0 : foi para a ESQUERDA do cubo (+y do robo)       < 0 : direita
  erro_z > 0 : fechou ALTA demais                             < 0 : desceu demais

A correcao certa naquela tentativa era usada - erro. Para um cubo novo: media ponderada dessas
correcoes certas, so da mesma mesa, peso maior para as tentativas perto (gaussiana de SIGMA m) e
recentes. Com poucas amostras por perto, puxa para o PADRAO (como uma amostra fraca).
Sem ROS: da para testar e usar em qualquer lugar.
"""

import csv
import math
import time
from pathlib import Path

ARQ = Path(__file__).resolve().parent.parent / 'config' / 'treino_pegada.csv'
CAMPOS = ['mesa_cm', 'x', 'y', 'dx', 'dy', 'dz', 'erro_x', 'erro_y', 'erro_z', 'resultado', 'hora']
SIGMA = 0.03          # m: tentativas a ~3 cm pesam ~0,37 de uma no mesmo lugar
PESO_Y = 0.3          # o lado (y) conta 30%: a plataforma resolve o lado, o erro depende mais do x
PESO_PADRAO = 0.15    # "amostra" do padrao; manda quando nao ha tentativa por perto
ESQUECER = 0.97       # cada tentativa mais nova da mesma mesa multiplica o peso das antigas
PADRAO = (0.0, 0.0, 0.020)   # dz +2 cm: o que funcionou na mesa de 5 cm (26/11)
LIMITE = (0.06, 0.04, 0.04)  # |dx|, |dy|, |dz| maximos


def carregar(arq=ARQ):
    try:
        with open(arq, newline='') as f:
            linhas = list(csv.DictReader(f))
    except FileNotFoundError:
        return []
    out = []
    for r in linhas:
        try:
            out.append({k: (r[k] if k in ('resultado', 'hora') else float(r[k])) for k in CAMPOS})
        except (KeyError, ValueError):
            continue
    return out


def registrar(amostra, arq=ARQ):
    novo = not Path(arq).exists()
    Path(arq).parent.mkdir(parents=True, exist_ok=True)
    amostra = dict(amostra)
    amostra.setdefault('hora', time.strftime('%Y-%m-%d %H:%M:%S'))
    with open(arq, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=CAMPOS)
        if novo:
            w.writeheader()
        w.writerow({k: amostra.get(k, '') for k in CAMPOS})


def desfazer_ultima(arq=ARQ):
    linhas = carregar(arq)
    if not linhas:
        return None
    ultima = linhas.pop()
    with open(arq, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=CAMPOS)
        w.writeheader()
        for r in linhas:
            w.writerow(r)
    return ultima


MESMO_LUGAR = 0.015   # APRENDE_JA (26/11): tentativa a menos disso (x, e 30% do y) = mesmo lugar


def correcao(mesa_cm, x, y, amostras=None):
    """(dx, dy, dz, n_perto) para o cubo visto em (x, y) na mesa de mesa_cm cm."""
    if amostras is None:
        amostras = carregar()
    da_mesa = [a for a in amostras if abs(a['mesa_cm'] - mesa_cm) < 0.5]
    # APRENDE_JA (26/11): no mesmo lugar, a ultima tentativa manda inteira (antes era diluida com as antigas e o
    # padrao, e a garra voltava quase ao mesmo ponto depois de um erro registrado).
    for a in reversed(da_mesa):
        if math.hypot(a['x'] - x, PESO_Y * (a['y'] - y)) <= MESMO_LUGAR:
            c = (a['dx'] - a['erro_x'], a['dy'] - a['erro_y'], a['dz'] - a['erro_z'])
            c = [max(-lim, min(lim, v)) for v, lim in zip(c, LIMITE)]
            return c[0], c[1], c[2], 9.0
    soma = [PESO_PADRAO * v for v in PADRAO]
    peso_total, perto = PESO_PADRAO, 0.0
    for idade, a in enumerate(reversed(da_mesa)):
        d = math.hypot(a['x'] - x, PESO_Y * (a['y'] - y))
        w = math.exp(-(d / SIGMA) ** 2) * ESQUECER ** idade
        certo = (a['dx'] - a['erro_x'], a['dy'] - a['erro_y'], a['dz'] - a['erro_z'])
        soma = [s + w * c for s, c in zip(soma, certo)]
        peso_total += w
        perto += math.exp(-(d / SIGMA) ** 2)
    corr = [max(-lim, min(lim, s / peso_total)) for s, lim in zip(soma, LIMITE)]
    return corr[0], corr[1], corr[2], round(perto, 2)
