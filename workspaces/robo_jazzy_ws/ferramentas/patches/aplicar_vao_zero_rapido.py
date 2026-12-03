#!/usr/bin/env python3
"""VAO_ZERO_RAPIDO (26/11/2026) - alinhador_passagem.py: "passagem de 0,00 m" sem esperar parado.

Log 26/11: 'PASSAGEM_IMPOSSIVEL ... passagem de 0.00 m' 5x, ~3,5 s parado cada (2 replanejamentos com sleep 1,5 s).
Largura 0 = caminho cruzando celula ocupada do mapa (mapa x localizacao). Com MEMORIA_BARREIRA o codigo nem limpa
os costmaps nesse caso, entao a espera de 1,5 s nao serve para nada. Nos logs de 25-26/11 o replanejamento resolveu
4 de ~21 episodios de 0,00 m: fica 1 replanejamento imediato (sem sleep). Vaos reais (>= 5 cm) seguem como antes.
Desligar: ros2 param set /alinhador_passagem vao_zero_rapido false
Uso: python3 aplicar_vao_zero_rapido.py [--arquivo copia.py] [--desfazer]"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _patch_texto import rodar
ARQ = os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts/alinhador_passagem.py')
TROCAS = [
    ("            self.declare_parameter('passagem_replanejar_max', 2)      # PASSAGEM_IMPOSSIVEL; MEMORIA_BARREIRA: era 5\n",
     "            self.declare_parameter('passagem_replanejar_max', 2)      # PASSAGEM_IMPOSSIVEL; MEMORIA_BARREIRA: era 5\n"
     "            self.declare_parameter('vao_zero_rapido', True)   # VAO_ZERO_RAPIDO (26/11): vao 0 m = 1 replanejamento sem espera\n"),
    ("            for k in range(int(self.p('passagem_replanejar_max'))):\n"
     "                self.get_logger().warn('PASSAGEM_IMPOSSIVEL %d: passagem de %.2f m no mapa em (%.2f, %.2f) (o robo tem '\n"
     "                                       '0,65 m): mapa e costmap discordam; limpo os costmaps e replanejo' % (\n"
     "                                           k + 1, info['largura_mapa'], info['entrada'][0], info['entrada'][1]))\n"
     "                if not (self.p('memoria_barreira') and info['largura_mapa'] < 0.05):   # MEMORIA_BARREIRA\n"
     "                    self._limpar_costmaps(so_local=bool(self.p('memoria_barreira')))\n"
     "                time.sleep(1.5)\n",
     "            vao_zero = bool(self.p('vao_zero_rapido')) and info['largura_mapa'] < 0.05   # VAO_ZERO_RAPIDO\n"
     "            n_rep = 1 if vao_zero else int(self.p('passagem_replanejar_max'))\n"
     "            for k in range(n_rep):\n"
     "                self.get_logger().warn('PASSAGEM_IMPOSSIVEL %d: passagem de %.2f m no mapa em (%.2f, %.2f) (o robo tem '\n"
     "                                       '0,65 m): mapa e costmap discordam; %s' % (\n"
     "                                           k + 1, info['largura_mapa'], info['entrada'][0], info['entrada'][1],\n"
     "                                           'VAO_ZERO_RAPIDO: replanejo 1x sem esperar' if vao_zero else\n"
     "                                           'limpo os costmaps e replanejo'))\n"
     "                if not (self.p('memoria_barreira') and info['largura_mapa'] < 0.05):   # MEMORIA_BARREIRA\n"
     "                    self._limpar_costmaps(so_local=bool(self.p('memoria_barreira')))\n"
     "                    time.sleep(1.5)\n"
     "                elif not vao_zero:\n"
     "                    time.sleep(1.5)\n"),
    ("            self.get_logger().warn('PASSAGEM_IMPOSSIVEL: continua depois de %d replanejamentos: sem preparo/travessia, '\n"
     "                                   'sigo com o Nav2' % int(self.p('passagem_replanejar_max')))\n",
     "            self.get_logger().warn('PASSAGEM_IMPOSSIVEL: continua depois de %d replanejamentos: sem preparo/travessia, '\n"
     "                                   'sigo com o Nav2' % n_rep)   # VAO_ZERO_RAPIDO\n"),
]
if __name__ == '__main__':
    rodar('vao_zero_rapido', 'VAO_ZERO_RAPIDO (26/11)', ARQ, TROCAS, doc=__doc__)
