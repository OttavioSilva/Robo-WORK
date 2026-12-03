#!/usr/bin/env python3
"""ROTA_PENSAR_CONVERGE (27/11/2026) - alinhador: ROTA_PENSAR para quando o replanejamento nao encurta.

Log 27/11 11:43: 3 tentativas (8 s parado): 4,8 -> 4,2 -> 4,2 -> 4,2 m e ficou com a longa mesmo.
Agora: tentativa que nao encurta >= 0,2 m encerra (ali: 2 tentativas, ~5 s). Desligar: rota_pensar_converge false.
Uso: python3 aplicar_rota_pensar_converge.py [--arquivo copia.py] [--desfazer]"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _patch_texto import rodar
ARQ = os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts/alinhador_passagem.py')
TROCAS = [
    ("            self.declare_parameter('rota_pensar_s', 2.0)       # ROTA_PENSAR (27/11): s parado por tentativa; 0 = como antes\n",
     "            self.declare_parameter('rota_pensar_s', 2.0)       # ROTA_PENSAR (27/11): s parado por tentativa; 0 = como antes\n"
     "            self.declare_parameter('rota_pensar_converge', True)   # ROTA_PENSAR_CONVERGE (27/11): para se nao encurtar 0,2 m\n"),
    ("                        if novo_c and _comp_rota(novo_c) < _comp_rota(pontos):\n"
     "                            pontos = novo_c\n"
     "                            self.get_logger().info('ROTA_PENSAR: achei um caminho de %.1f m' % _comp_rota(pontos))\n",
     "                        encurtou = bool(novo_c) and _comp_rota(novo_c) < _comp_rota(pontos) - 0.2\n"
     "                        if novo_c and _comp_rota(novo_c) < _comp_rota(pontos):\n"
     "                            pontos = novo_c\n"
     "                            self.get_logger().info('ROTA_PENSAR: achei um caminho de %.1f m' % _comp_rota(pontos))\n"
     "                        if not encurtou and self.p('rota_pensar_converge'):   # ROTA_PENSAR_CONVERGE\n"
     "                            self.get_logger().info('ROTA_PENSAR_CONVERGE: o replanejamento nao encurtou: paro de pensar')\n"
     "                            break\n"),
]
if __name__ == '__main__':
    rodar('rota_pensar_converge', 'ROTA_PENSAR_CONVERGE', ARQ, TROCAS, doc=__doc__)
