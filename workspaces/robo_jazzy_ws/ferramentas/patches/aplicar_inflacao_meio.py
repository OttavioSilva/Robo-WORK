#!/usr/bin/env python3
"""INFLACAO_MEIO (26/11/2026) - nav2_params.yaml (global): 0,80/2,5 -> 0,70/5,0.

NavFn offline no mapa manual (arena.pgm) em 7 trechos do log de 26/11: 0,80/2,5 = 29,3 m no total (reproduz o log:
WS04->WS03 4,12 m x 4,1 m no robo), folga do corpo media 23,5 cm, minima 15,0. 0,70/5,0 = 26,9 m (-8%), media 23,3,
minima 14,4. 0,55/5,0 (antes do INFLACAO_SUAVE) = 25,1 m mas minima 9,8 cm. Mudou yaml -> colcon build.
Uso: python3 aplicar_inflacao_meio.py [--arquivo copia.yaml] [--desfazer]"""
import os, sys, yaml
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _patch_texto import rodar
ARQ = os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/config/nav2_params.yaml')
TROCAS = [
    ("        inflation_radius: 0.80  # INFLACAO_SUAVE (25/11): era 0.55\n"
     "        cost_scaling_factor: 2.5  # INFLACAO_SUAVE: era 5.0\n",
     "        inflation_radius: 0.70  # INFLACAO_MEIO (26/11): era 0.80 (INFLACAO_SUAVE 25/11; antes 0.55)\n"
     "        cost_scaling_factor: 5.0  # INFLACAO_MEIO: era 2.5\n"),
]
def conferir(velho, novo):
    a, b = yaml.safe_load(velho), yaml.safe_load(novo)
    ia = a['global_costmap']['global_costmap']['ros__parameters']['inflation_layer']
    ib = b['global_costmap']['global_costmap']['ros__parameters']['inflation_layer']
    assert (ib['inflation_radius'], ib['cost_scaling_factor']) == (0.70, 5.0), ib
    ia.update(ib); assert a == b, 'mudou outra chave'
if __name__ == '__main__':
    rodar('inflacao_meio', 'INFLACAO_MEIO (26/11)', ARQ, TROCAS, conferir=conferir, doc=__doc__)
