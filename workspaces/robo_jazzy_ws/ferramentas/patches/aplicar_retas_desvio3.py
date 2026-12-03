#!/usr/bin/env python3
"""RETAS_DESVIO3 (28/11/2026) - com objetos, quem planeja e retas_desvio.planejar: busca fina (janela de 7 cm entre
mureta e caixa era pulada pelo passo de 10 cm), celula sem engordar e saida do aperto, teto de 12 s.
So age com retas_desvio ligado e objetos vistos. Desfazer este antes do 2 e do 1.
Uso: aplicar_retas_desvio3.py [--arquivo copia.py] [--desfazer]"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _patch_texto import rodar

ARQ = os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts/alinhador_passagem.py')
TROCAS = [
    ("                for margem in (0.02,):",
     "                if usar_desvio and objs:   # RETAS_DESVIO3 (28/11)\n"
     "                    plano, como = RD.planejar(mapa_fixo, objs, pm, (gx, gy, gyaw), pose_livre=pose_livre,\n"
     "                                              limite_s=float(self.p('retas_limite_s')))\n"
     "                    self.get_logger().info('RETAS_DESVIO3: %s: tentativa %s' % (n, como))\n"
     "                for margem in (() if usar_desvio and objs else (0.02,)):"),
    ("                m0 = RD.com_objetos(mapa_fixo, objs, dilatar=0)\n"
     "                plano = RR.plano_retas(m0, pm, (gx, gy, gyaw), pose_livre=pose_livre, margem=0.02,\n"
     "                                       limite_s=float(self.p('retas_limite_s')), grade=RR.Grade(m0, 0.02))\n"
     "                if plano:\n"
     "                    mapa = m0\n"
     "                elif desvio < int(self.p('retas_desvio_max')):\n",
     "                if desvio < int(self.p('retas_desvio_max')):   # RETAS_DESVIO3: planejar ja tentou sem engordar\n"),
]
if __name__ == '__main__':
    rodar('retas_desvio3', '# RETAS_DESVIO3 (28/11)', ARQ, TROCAS, doc=__doc__)
