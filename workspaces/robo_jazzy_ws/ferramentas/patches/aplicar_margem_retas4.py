#!/usr/bin/env python3
"""MARGEM_RETAS4 (27/11/2026) - alinhador: rota de retas com margem de 4 cm (2 cm so se nao houver rota).

Sim 27/11 12:35 (missao de hoje): folga min 2,5 cm na WS09 e 3,3 na WS10 (AMCL derivou ate 28 cm).
As retas eram planejadas com o corpo + 2 cm. Teste no mapa manual, 256 rotas (todos os pares de areas):
2 cm: pior folga 2,7 cm, 5% piores 6,5; 4 cm (+2 de reserva): 256/256 rotas, pior 6,3 cm, 5% piores 8,5,
nenhuma precisou dos 2 cm. 8 cm: 46 rotas caem para 2 cm (pior volta a 2,7).
Desligar: ros2 param set /alinhador_passagem retas_margem 0.02
Uso: python3 aplicar_margem_retas4.py [--arquivo copia.py] [--desfazer]"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _patch_texto import rodar
ARQ = os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts/alinhador_passagem.py')
TROCAS = [
    ("            self.declare_parameter('giro_final_alinhador', True)  # v3.32 GIRO_FINAL nas mesas\n",
     "            self.declare_parameter('giro_final_alinhador', True)  # v3.32 GIRO_FINAL nas mesas\n"
     "            self.declare_parameter('retas_margem', 0.04)   # MARGEM_RETAS4 (27/11): era 0.02 fixo\n"),
    ("                for margem in (0.02,):",
     "                for margem in sorted({float(self.p('retas_margem')), 0.02}, reverse=True):   # MARGEM_RETAS4"),
]
if __name__ == '__main__':
    rodar('margem_retas4', 'MARGEM_RETAS4', ARQ, TROCAS, doc=__doc__)
