#!/usr/bin/env python3
"""RETAS_RAPIDO (26/11/2026) - rota_retas.py: mesma resposta, sem o robo parado pensando.

Log 26/11: entre "SAIDA_CAIXA: confiro" e a decisao do ROTA_RETAS passaram 3-23 s (mediana ~10 s); em 7 de 9 idas
a resposta foi "sem rota de retas". Perfil offline (arena.pgm): 1,5 milhao de chamadas a Grade.ok() vindas de
reta_livre(), a mesma reta testada milhares de vezes. Agora reta_livre, nas retas paralelas aos eixos (todas
as do plano), confere a faixa da grade por soma acumulada em O(1); a grade tambem fica em cache por mapa. Teto de tempo `limite_s` (padrao 1,5 s): estourou, devolve o
melhor plano ja conferido (todos sao validos) ou None -> Nav2, como antes.
Uso: python3 aplicar_retas_rapido.py [--arquivo copia.py] [--desfazer]"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _patch_texto import rodar
ARQ = os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts/rota_retas.py')
TROCAS = [
    ("    def reta_livre(self, k, a, b):\n"
     "        g = self.livre_rumo(k)\n"
     "        n = max(2, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / (self.res / 2))))\n"
     "        return all(self.ok(g, a[0] + (b[0] - a[0]) * t / n, a[1] + (b[1] - a[1]) * t / n) for t in range(n + 1))\n",
     "    def reta_livre(self, k, a, b):\n"
     "        # RETAS_RAPIDO (26/11): reta nos eixos = faixa de uma linha/coluna da grade -> soma acumulada O(1).\n"
     "        # Mesmas celulas que a amostragem a cada res/2; qualquer duvida de arredondamento cai no metodo antigo.\n"
     "        g = self.livre_rumo(k)\n"
     "        n = max(2, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / (self.res / 2))))\n"
     "        pa = (a[0], a[1])\n"
     "        pb = (a[0] + (b[0] - a[0]) * n / n, a[1] + (b[1] - a[1]) * n / n)\n"
     "        ia, ja = self.cel(*pa)\n"
     "        ib, jb = self.cel(*pb)\n"
     "        h, w = g.shape\n"
     "        if b[0] == a[0] or b[1] == a[1]:\n"
     "            if not (0 <= min(ia, ib) and max(ia, ib) < w and 0 <= min(ja, jb) and max(ja, jb) < h):\n"
     "                return False\n"
     "            acc = self.__dict__.setdefault('_acc_reta', {})\n"
     "            if k not in acc:\n"
     "                bl = (~g).astype(np.int32)\n"
     "                acc[k] = (np.pad(bl, ((0, 0), (1, 0))).cumsum(1), np.pad(bl, ((1, 0), (0, 0))).cumsum(0))\n"
     "            lin, col = acc[k]\n"
     "            if ja == jb:\n"
     "                i0, i1 = min(ia, ib), max(ia, ib)\n"
     "                return bool(lin[ja, i1 + 1] - lin[ja, i0] == 0)\n"
     "            if ia == ib:\n"
     "                j0, j1 = min(ja, jb), max(ja, jb)\n"
     "                return bool(col[j1 + 1, ia] - col[j0, ia] == 0)\n"
     "        return all(self.ok(g, a[0] + (b[0] - a[0]) * t / n, a[1] + (b[1] - a[1]) * t / n) for t in range(n + 1))\n"),
    ("def plano_retas(mapa, inicio, goal, margem=0.04, passo=0.05, tol_ang=math.radians(8), pose_livre=None,\n"
     "                grade=None):\n",
     "_GRADE_CACHE = {}   # RETAS_RAPIDO (26/11): grade por mapa (id + tamanho), reaproveitada entre goals\n\n\n"
     "def plano_retas(mapa, inicio, goal, margem=0.04, passo=0.05, tol_ang=math.radians(8), pose_livre=None,\n"
     "                grade=None, limite_s=1.5):\n"),
    ("    g = grade or Grade(mapa, margem)\n",
     "    import time as _t\n"
     "    fim_t = _t.monotonic() + limite_s if limite_s and limite_s > 0 else None   # RETAS_RAPIDO\n"
     "    if grade is None:\n"
     "        ck = (id(mapa.dados), mapa.w, mapa.h, margem)\n"
     "        grade = _GRADE_CACHE.get(ck)\n"
     "        if grade is None:\n"
     "            _GRADE_CACHE.clear()\n"
     "            grade = _GRADE_CACHE[ck] = Grade(mapa, margem)\n"
     "    g = grade\n"),
    ("        for meio in _caminhos(S0, E, passo):\n",
     "        for meio in _caminhos(S0, E, passo):\n"
     "            if fim_t is not None and _t.monotonic() > fim_t:   # RETAS_RAPIDO: teto de tempo\n"
     "                return None if melhor is None else melhor[1]\n"),
]
if __name__ == '__main__':
    rodar('retas_rapido', 'RETAS_RAPIDO (26/11)', ARQ, TROCAS, doc=__doc__)
