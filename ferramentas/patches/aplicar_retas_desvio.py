#!/usr/bin/env python3
"""RETAS_DESVIO (28/11/2026): a ROTA_RETAS planeja com os objetos que o LiDAR ve fora do mapa.

Antes de planejar (parado): 5 scans, objetos confirmados em 2. Antes de cada reta: olha de novo e replaneja se um
objeto novo corta o resto. Reta que para curta: olha de novo e replaneja. No maximo `retas_desvio_max` (2).
Sem rota com os objetos -> Nav2, como antes. Nada e lembrado entre destinos.
DESLIGADO por padrao. Liga com RETAS_DESVIO=1 no ambiente antes de subir, ou
  ros2 param set /alinhador_passagem retas_desvio true
Usa scripts/retas_desvio.py. Uso: aplicar_retas_desvio.py [--arquivo copia.py] [--desfazer]"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _patch_texto import rodar

ARQ = os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts/alinhador_passagem.py')
TROCAS = [
    ("            self.declare_parameter('rota_retas', True)",
     "            self.declare_parameter('retas_desvio', os.environ.get('RETAS_DESVIO') == '1')   # RETAS_DESVIO (28/11)\n"
     "            self.declare_parameter('retas_desvio_max', 2)\n"
     "            self.declare_parameter('rota_retas', True)"),
    ("        def _rota_retas(self, goal, area):\n",
     "        def _objetos_vistos(self, mapa, n_scans=5, limite=2.0):   # RETAS_DESVIO (28/11): robo parado\n"
     "            import retas_desvio as RD\n"
     "            vistos, conjuntos, t0 = set(), [], time.monotonic()\n"
     "            while len(conjuntos) < n_scans and time.monotonic() - t0 < limite:\n"
     "                with self.lock:\n"
     "                    sc = self.scan\n"
     "                if sc is not None and sc[0] not in vistos and sc[0] > t0:\n"
     "                    vistos.add(sc[0])\n"
     "                    pm = self._pose_mapa_yaw()\n"
     "                    if pm is not None:\n"
     "                        conjuntos.append(RD.celulas_de_um_scan(mapa, sc[1], pm))\n"
     "                time.sleep(0.03)\n"
     "            return RD.confirmar(conjuntos)\n"
     "\n"
     "        def _rota_retas(self, goal, area, desvio=0, objs=frozenset()):\n"),
    ("            try:\n"
     "                t0 = time.monotonic()\n"
     "                plano = None\n"
     "                for margem in (0.02,):",
     "            usar_desvio = bool(self.p('retas_desvio'))   # RETAS_DESVIO\n"
     "            mapa_fixo = mapa\n"
     "            try:\n"
     "                grade = None\n"
     "                if usar_desvio:\n"
     "                    import retas_desvio as RD\n"
     "                    time.sleep(0.4)\n"
     "                    objs = set(objs) | self._objetos_vistos(mapa_fixo)\n"
     "                    if objs:\n"
     "                        mapa = RD.com_objetos(mapa_fixo, objs)\n"
     "                        grade = RR.Grade(mapa, 0.02)   # grade propria: o cache do mapa fixo nao serve\n"
     "                        self.get_logger().info('RETAS_DESVIO: %s: planejando com %d celula(s) de objeto' % (n, len(objs)))\n"
     "                t0 = time.monotonic()\n"
     "                plano = None\n"
     "                for margem in (0.02,):"),
    ("                                           limite_s=float(self.p('retas_limite_s')))\n"
     "                    if plano:\n",
     "                                           limite_s=float(self.p('retas_limite_s')), grade=grade)\n"
     "                    if plano:\n"),
    ("                    self._amcl_parado('%s passo %d' % (n, k + 1))   # RELOC_ESQUINA: so antes de andar (pos giro/esquina)\n",
     "                    self._amcl_parado('%s passo %d' % (n, k + 1))   # RELOC_ESQUINA: so antes de andar (pos giro/esquina)\n"
     "                    if usar_desvio and desvio < int(self.p('retas_desvio_max')):   # RETAS_DESVIO: olha antes de andar\n"
     "                        novos = self._objetos_vistos(mapa_fixo) - objs\n"
     "                        pm = self._pose_mapa_yaw()\n"
     "                        if novos and pm is not None and RD.plano_cruza(mapa_fixo, novos, plano[k:], pm):\n"
     "                            self.get_logger().warn('RETAS_DESVIO: %s passo %d: objeto novo no caminho: replanejo (%d)' % (\n"
     "                                n, k + 1, desvio + 1))\n"
     "                            return self._rota_retas(goal, area, desvio + 1, objs | novos)\n"),
    ("                if erro is None or erro > 0.10:\n",
     "                if erro is None or erro > 0.10:\n"
     "                    if usar_desvio and erro is not None and desvio < int(self.p('retas_desvio_max')):   # RETAS_DESVIO\n"
     "                        self.get_logger().warn('RETAS_DESVIO: %s passo %d parou a %.0f cm: olho de novo e replanejo (%d)' % (\n"
     "                            n, k + 1, erro * 100, desvio + 1))\n"
     "                        return self._rota_retas(goal, area, desvio + 1, objs)\n"),
]
if __name__ == '__main__':
    rodar('retas_desvio', '# RETAS_DESVIO (28/11)', ARQ, TROCAS, doc=__doc__)
