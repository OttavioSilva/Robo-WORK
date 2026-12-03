#!/usr/bin/env python3
"""QUINA_MARGEM (26/11/2026) - alinhador_passagem.py: margem do giro com a quina 6 -> 10 cm.

MANOBRA_FOLGA (12/11) anda o minimo + 6 cm antes de girar com a quina. No mapa manual + AMCL o CORRIGE_POSE_MESA
corrigiu a pose em 15-35 cm (WS03 34,6; WS04 34,7/16,9; WS05 15,8/30,4): 6 cm nao cobre esse erro e o robo
parou com a frente a 0-2 cm da quina (WS04->WS05). Margem padrao vira 0,10 (continua 'se houver folga').
Em execucao: ros2 param set /alinhador_passagem manobra_margem 0.06
Uso: python3 aplicar_quina_margem.py [--arquivo copia.py] [--desfazer]"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _patch_texto import rodar
ARQ = os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts/alinhador_passagem.py')
TROCAS = [
    ("            self.declare_parameter('manobra_margem', 0.06)   # MANOBRA_FOLGA (12/11): 0 = como antes\n",
     "            self.declare_parameter('manobra_margem', 0.10)   # MANOBRA_FOLGA (12/11): 0 = como antes; QUINA_MARGEM (26/11): era 0.06\n"),
]
if __name__ == '__main__':
    rodar('quina_margem', 'QUINA_MARGEM (26/11)', ARQ, TROCAS, doc=__doc__)
