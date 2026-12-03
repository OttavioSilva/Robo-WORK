#!/usr/bin/env python3
"""PLANNER_LIVRE_V2 (26/11/2026) - alinhador_passagem.py: rota longa so com motivo.

Log manual_delta_20261126_120652 (nav2_b): WS04->WS05 o PLANNER_LIVRE aceitou 9x o caminho do planner de 5,2-5,8 m
contra 2,8-3,1 m do mapa ("ele ve o que barra o curto"), sem conferir se algo barrava. O caminho longo saiu pela
quina da ilha WS03/WS04: frente 0-2 cm, quina_dir, DWB sem trajetoria e REINSISTIR 8/8 no mesmo lugar. WS04->WS03:
4,1 m contra 2,7 m. Agora o caminho longo do planner so fica se o obstacle_layer global tiver >= 3 celulas de
objeto novo (livre no mapa, longe de parede) a < 35 cm da rota curta; senao vai pela rota do mapa (ROTA_MAPA).
Depois de 2 falhas no mesmo goal usando o caminho longo, tambem troca para a rota do mapa.
Desligar em execucao: ros2 param set /alinhador_passagem planner_livre_v2 false
Uso: python3 aplicar_planner_livre_v2.py [--arquivo copia.py] [--desfazer]"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _patch_texto import rodar
ARQ = os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts/alinhador_passagem.py')
TROCAS = [
    ("            self.declare_parameter('planner_livre', True)       # PLANNER_LIVRE (25/11)\n",
     "            self.declare_parameter('planner_livre', True)       # PLANNER_LIVRE (25/11)\n"
     "            self.declare_parameter('planner_livre_v2', True)    # PLANNER_LIVRE_V2 (26/11): longo so com objeto na rota curta\n"),
    ("                if rota is not None and pontos is not None and self.p('planner_livre') and \\\n"
     "                        _comp_rota(pontos) > 1.3 * _comp_rota(rota) + 0.5:   # PLANNER_LIVRE (25/11)\n"
     "                    self.get_logger().info('PLANNER_LIVRE: fico com o caminho do planner (%.1f m; o mais curto do mapa '\n"
     "                                           'tem %.1f m): ele ve o que barra o curto' % (_comp_rota(pontos), _comp_rota(rota)))\n"
     "                if rota is not None and (pontos is None or (not self.p('planner_livre') and   # PLANNER_LIVRE\n",
     "                livre_v2 = False   # PLANNER_LIVRE_V2 (26/11)\n"
     "                if rota is not None and pontos is not None and self.p('planner_livre') and \\\n"
     "                        _comp_rota(pontos) > 1.3 * _comp_rota(rota) + 0.5:   # PLANNER_LIVRE (25/11)\n"
     "                    chave_v2 = (round(gx, 1), round(gy, 1))\n"
     "                    falhas_v2 = getattr(self, 'livre_v2_falhas', {}).get(chave_v2, 0)\n"
     "                    barra = obstaculo_novo_na_rota(mapa, self._obs_global(), rota) if self.p('planner_livre_v2') else [1, 1, 1]\n"
     "                    if self.p('planner_livre_v2') and (len(barra) < 3 or falhas_v2 >= 2):\n"
     "                        livre_v2 = True\n"
     "                        self.get_logger().info('PLANNER_LIVRE_V2: planner %.1f m x mapa %.1f m; %s: vou pela rota '\n"
     "                                               'do mapa' % (_comp_rota(pontos), _comp_rota(rota),\n"
     "                                                            'nada novo na rota curta' if len(barra) < 3 else\n"
     "                                                            'o longo ja falhou %d vezes' % falhas_v2))\n"
     "                    else:\n"
     "                        if self.p('planner_livre_v2'):\n"
     "                            self.livre_v2_falhas = getattr(self, 'livre_v2_falhas', {})\n"
     "                            self.livre_v2_falhas[chave_v2] = falhas_v2 + 1   # conta tentativa com o longo\n"
     "                        self.get_logger().info('PLANNER_LIVRE: fico com o caminho do planner (%.1f m; o mais curto do mapa '\n"
     "                                               'tem %.1f m): ele ve o que barra o curto (%d celula(s) de objeto)' % (\n"
     "                                                   _comp_rota(pontos), _comp_rota(rota), len(barra)))\n"
     "                if rota is not None and (pontos is None or livre_v2 or (not self.p('planner_livre') and   # PLANNER_LIVRE\n"),
]
if __name__ == '__main__':
    rodar('planner_livre_v2', 'PLANNER_LIVRE_V2 (26/11)', ARQ, TROCAS, doc=__doc__)
