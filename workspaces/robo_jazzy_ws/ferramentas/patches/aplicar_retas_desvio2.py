#!/usr/bin/env python3
"""RETAS_DESVIO2 (28/11/2026) - sobre o RETAS_DESVIO, depois das caixas 30x16 na simulacao (c01/c05 colisao, c03 raspou):
  1. retas em pedacos de 60 cm, olhando de novo entre eles;
  2. celulas antigas so valem a <= 80 cm do robo (sem fantasmas acumulados); celula colada em conhecida nao e nova;
  3. desvio lateral > 5 cm e corrigido ANTES de avancar;
  4. sem rota com objetos: tenta sem engordar a celula; depois recua 25 cm para o lado mais folgado e replaneja.
So age com retas_desvio ligado. Desfazer este ANTES do aplicar_retas_desvio.py.
Uso: aplicar_retas_desvio2.py [--arquivo copia.py] [--desfazer]"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _patch_texto import rodar

ARQ = os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts/alinhador_passagem.py')
TROCAS = [
    ("            self.declare_parameter('retas_desvio_max', 2)\n",
     "            self.declare_parameter('retas_desvio_max', 4)   # RETAS_DESVIO2 (28/11): era 2\n"),
    ("                    objs = set(objs) | self._objetos_vistos(mapa_fixo)\n",
     "                    objs = RD.manter_perto(mapa_fixo, objs, pm) | self._objetos_vistos(mapa_fixo)   # RETAS_DESVIO2\n"),
    ("            if not plano:\n"
     "                self.get_logger().info('ROTA_RETAS: sem rota de retas ate %s: sigo como antes (Nav2)' % area)\n",
     "            if not plano and usar_desvio and objs:   # RETAS_DESVIO2\n"
     "                self.get_logger().info('RETAS_DESVIO2: %s: sem rota de (%.2f, %.2f, %.0f g) com as celulas %s' % (\n"
     "                    n, pm[0], pm[1], math.degrees(pm[2]), sorted(objs)))\n"
     "                m0 = RD.com_objetos(mapa_fixo, objs, dilatar=0)\n"
     "                plano = RR.plano_retas(m0, pm, (gx, gy, gyaw), pose_livre=pose_livre, margem=0.02,\n"
     "                                       limite_s=float(self.p('retas_limite_s')), grade=RR.Grade(m0, 0.02))\n"
     "                if plano:\n"
     "                    mapa = m0\n"
     "                elif desvio < int(self.p('retas_desvio_max')):\n"
     "                    sc = self._sensores(idade_scan=2.0)[1]\n"
     "                    if sc is not None:\n"
     "                        lado = max(('tras', 'esq', 'dir'), key=lambda d: folga_direcao(sc[1], d, 0.02))\n"
     "                        if self._andar_reto(lado, min(0.25, folga_direcao(sc[1], lado, 0.02) - 0.10),\n"
     "                                            '%s (RETAS_DESVIO2 recuo)' % n) > 0.05:\n"
     "                            return self._rota_retas(goal, area, desvio + 1, objs)\n"
     "            if not plano:\n"
     "                self.get_logger().info('ROTA_RETAS: sem rota de retas ate %s: sigo como antes (Nav2)' % area)\n"),
    ("            for k, passo in enumerate(plano):\n"
     "                if k > 0 and passo[0] == 'mover':\n",
     "            if usar_desvio:\n"
     "                plano = RD.picar(plano, pm)   # RETAS_DESVIO2\n"
     "            for k, passo in enumerate(plano):\n"
     "                if k > 0 and passo[0] == 'mover':\n"),
    ("                        novos = self._objetos_vistos(mapa_fixo) - objs\n",
     "                        novos = RD.ineditas(self._objetos_vistos(mapa_fixo), objs)   # RETAS_DESVIO2\n"),
    ("                    eixos = sorted(('f', 'l'), key=lambda e: -abs(fx if e == 'f' else ly))\n",
     "                    eixos = sorted(('f', 'l'), key=lambda e: -abs(fx if e == 'f' else ly))\n"
     "                    if usar_desvio and abs(fx if eixos[1] == 'f' else ly) > 0.05:   # RETAS_DESVIO2: desvio primeiro\n"
     "                        eixos.reverse()\n"),
]
if __name__ == '__main__':
    rodar('retas_desvio2', '# RETAS_DESVIO2 (28/11)', ARQ, TROCAS, doc=__doc__)
