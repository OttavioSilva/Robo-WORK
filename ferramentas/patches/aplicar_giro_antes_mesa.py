#!/usr/bin/env python3
"""GIRO_ANTES_MESA (27/11/2026) - alinhador: gira para a mesa ANTES de chegar nela, nao colado nela.

Log 27/11 11:27 (WS10) e 11:29 (WS06): sem ROTA_RETAS, o GOAL FINAL leva o Nav2 ao ponto da mesa com o
rumo do caminho (-134 / -29 graus x 0 / -90 da mesa); la o giro nao cabe: 'a quina pegaria' 3x, Collision
Monitor travou, recuo 13 cm, giro (WS10: 16 s da chegada ao encosto). E o 'chega de lado, encosta, afasta e gira'.
Agora: se o rumo de chegada difere >= 40 graus do da mesa e o robo esta a >= 0,70 m, o Nav2 vai ate um ponto
0,35 m ANTES do ponto da mesa (no eixo da mesa, longe dela), o robo gira ali (giro seguro, com espaco) e
entra transladando os 35 cm. Ponto de pre-giro com parede do mapa a < 0,46 m ou falha -> como antes.
Desligar: ros2 param set /alinhador_passagem giro_antes_mesa false
Uso: python3 aplicar_giro_antes_mesa.py [--arquivo copia.py] [--desfazer]"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _patch_texto import rodar
ARQ = os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts/alinhador_passagem.py')
TROCAS = [
    ("            self.declare_parameter('giro_final_alinhador', True)  # v3.32 GIRO_FINAL nas mesas\n",
     "            self.declare_parameter('giro_final_alinhador', True)  # v3.32 GIRO_FINAL nas mesas\n"
     "            self.declare_parameter('giro_antes_mesa', True)   # GIRO_ANTES_MESA (27/11): gira 0,35 m antes da mesa\n"
     "            self.declare_parameter('giro_antes_mesa_d', 0.35)\n"),
    ("                        alvo = self._pose(gx, gy, yaw_c) if yaw_c is not None else goal\n"
     "                        resultado = self._navegar(alvo, 'GOAL FINAL', vigia_final, aceitar_perto=True)\n",
     "                        alvo = self._pose(gx, gy, yaw_c) if yaw_c is not None else goal\n"
     "                        resultado = None\n"
     "                        pre_m = self._ponto_giro_antes_mesa(gx, gy, gyaw, yaw_c)   # GIRO_ANTES_MESA\n"
     "                        if pre_m is not None:\n"
     "                            r_pre = self._navegar(self._pose(pre_m[0], pre_m[1], yaw_c), 'GIRO_ANTES_MESA',\n"
     "                                                  vigia_final, aceitar_perto=True)\n"
     "                            if r_pre == 'ok' and self._girar_seguro(gyaw, 'GIRO_ANTES_MESA', tempo_max=25.0, movs_max=3):\n"
     "                                d_pre = float(self.p('giro_antes_mesa_d')) + 0.15\n"
     "                                self._deslocar_ate(gx, gy, 'GIRO_ANTES_MESA', tol=0.04, passo_max=d_pre)\n"
     "                                self.get_logger().info('GIRO_ANTES_MESA: girei longe da mesa e entrei transladando')\n"
     "                                resultado = 'ok'\n"
     "                            elif r_pre not in ('ok', 'falha'):\n"
     "                                resultado = r_pre\n"
     "                            else:\n"
     "                                self.get_logger().warn('GIRO_ANTES_MESA: nao deu (%s): sigo como antes' % r_pre)\n"
     "                        if resultado is None:\n"
     "                            resultado = self._navegar(alvo, 'GOAL FINAL', vigia_final, aceitar_perto=True)\n"),
    ("        def _giro_final(self, x, y, yaw, nome):\n",
     "        def _ponto_giro_antes_mesa(self, gx, gy, gyaw, yaw_c):\n"
     "            \"\"\"GIRO_ANTES_MESA (27/11): ponto 0,35 m antes do ponto da mesa (eixo da mesa) se o giro la seria grande.\"\"\"\n"
     "            if not self.p('giro_antes_mesa') or yaw_c is None:\n"
     "                return None\n"
     "            dif = abs(_ang(yaw_c - gyaw))\n"
     "            pm, mapa = self._pose_mapa_yaw(), self._mapa()\n"
     "            if dif < math.radians(40.0) or pm is None or mapa is None or math.hypot(gx - pm[0], gy - pm[1]) < 0.70:\n"
     "                return None\n"
     "            d = float(self.p('giro_antes_mesa_d'))\n"
     "            px, py = gx - d * math.cos(gyaw), gy - d * math.sin(gyaw)\n"
     "            r = 0.46   # giro no lugar: circulo ~0,50 m (CLAUDE.md); o giro seguro anda o resto\n"
     "            for i in range(-9, 10):\n"
     "                for j in range(-9, 10):\n"
     "                    qx, qy = px + 0.05 * i, py + 0.05 * j\n"
     "                    if math.hypot(qx - px, qy - py) <= r and mapa.estado(qx, qy) == 1:\n"
     "                        self.get_logger().info('GIRO_ANTES_MESA: parede a < %.0f cm do ponto (%.2f, %.2f): como antes'\n"
     "                                               % (100 * r, px, py))\n"
     "                        return None\n"
     "            self.get_logger().info('GIRO_ANTES_MESA: chegada a %.0f graus da mesa: giro em (%.2f, %.2f), %.0f cm antes'\n"
     "                                   % (math.degrees(dif), px, py, 100 * d))\n"
     "            return px, py\n\n"
     "        def _giro_final(self, x, y, yaw, nome):\n"),
]
if __name__ == '__main__':
    rodar('giro_antes_mesa', 'GIRO_ANTES_MESA', ARQ, TROCAS, doc=__doc__)
