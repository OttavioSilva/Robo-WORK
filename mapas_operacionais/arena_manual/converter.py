#!/usr/bin/env python3
"""MAPA_MANUAL (24/11): estacoes_arena.yaml (medidas reais) -> service_areas + pontos (START)."""
import math, sys, yaml
from pathlib import Path
D = Path(__file__).parent
lado = sys.argv[1] if len(sys.argv) > 1 else 'cima'
# START: robo de frente (+x) no meio da caixa START. Caixas: y 4.844-5.938 (cima) e 3.590-4.684 (baixo).
START = {'cima': (0.30, 5.391, 0.0), 'baixo': (0.30, 4.137, 0.0)}[lado]
ALT = {'WS': 0.10, 'SH': 0.05, 'PP': 0.15}
TIPO = {'WS': 'workstation', 'SH': 'shelf', 'PP': 'precision'}
est = yaml.safe_load(open(D / 'estacoes_arena.yaml'))['estacoes']
areas = {}
for n, e in est.items():
    ax, ay, yaw = e['aproximacao']
    d = math.hypot(e['centro'][0] - ax, e['centro'][1] - ay) - 0.25
    areas[n] = dict(type=TIPO[n[:2]], table=dict(width=0.8, depth=0.5, height=ALT[n[:2]]),
                    face=dict(x=round(ax + d * math.cos(yaw), 3), y=round(ay + d * math.sin(yaw), 3), yaw=yaw),
                    aproximacao=dict(x=ax, y=ay, yaw=yaw))
with open(D / 'arena_manual_service_areas.yaml', 'w') as f:
    f.write('# MAPA_MANUAL: gerado de estacoes_arena.yaml (medidas reais). Frame map do arena.yaml.\n')
    yaml.safe_dump(dict(frame='map', service_areas=areas), f, sort_keys=False)
p = dict(x=START[0], y=START[1], yaw=START[2])
with open(D / 'arena_manual_pontos.yaml', 'w') as f:
    f.write('# MAPA_MANUAL: START/FINISH na caixa START de %s (frame map do arena.yaml).\n' % lado)
    yaml.safe_dump(dict(pontos=dict(START=p, FINISH=dict(p))), f)
print('START (%s): x=%.3f y=%.3f yaw=%.3f; %d mesas' % (lado, *START, len(areas)))
