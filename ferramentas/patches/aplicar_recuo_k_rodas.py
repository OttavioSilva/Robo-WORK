#!/usr/bin/env python3
"""RECUO_K_RODAS (26/11/2026) - alinhador_passagem.py (Encosto): k inicial do RECUO_LATERAL das rodas novas.

O k 0,5 (avanco por metro de deslize) e de 09/11 (rodas antigas). Rodas novas (19/11) deslizam quase reto. Log
26/11 12:21 WS05: centro +39 cm, previu avanco de 19 cm e recuou de 19 para 36 cm; os deslizes mediram -3,6/-1,5/-0,1
cm de avanco (k batia no piso 0,20). O recuo afastou a face ate 0,77 m (face partida, 28 s no encosto).
Agora k comeca 0,15 e o piso e 0,05 (o teto 1,5 e a medicao a cada deslize continuam).
Uso: python3 aplicar_recuo_k_rodas.py [--arquivo copia.py] [--desfazer]"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _patch_texto import rodar
ARQ = os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts/alinhador_passagem.py')
TROCAS = [
    ("        self.k_lat = 0.5               # avanco por metro de lado (medido a cada deslize)\n",
     "        self.k_lat = 0.15              # avanco por metro de lado (medido a cada deslize)  RECUO_K_RODAS (26/11): era 0.5\n"),
    ("                    self.k_lat = min(1.5, max(0.2, (self.lat_ini[0] - folga) / dc))\n",
     "                    self.k_lat = min(1.5, max(0.05, (self.lat_ini[0] - folga) / dc))   # RECUO_K_RODAS: piso era 0.2\n"),
]
if __name__ == '__main__':
    rodar('recuo_k_rodas', 'RECUO_K_RODAS (26/11)', ARQ, TROCAS, doc=__doc__)
