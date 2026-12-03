#!/usr/bin/env python3
"""ENCOSTO_TOL_COERENTE (27/11/2026) - Encosto: o aborto 'nao consegui alinhar' usa a mesma tolerancia do giro.

Sim 27/11 13:0x (WS06): ENCOSTO_RAPIDO (26/11) poe tol_giro 4 graus / tol_lat 3 cm, mas o aborto final ficou com
3,0 graus / 4 cm fixos. Com 3-4 graus o robo nao gira (dentro da tolerancia) e aborta (fora do limite fixo):
5 medicoes 'girar +2,9..+3,2' sem girar -> 'FALHOU nao consegui alinhar (3.2 graus, centro -2.9 cm)'.
Agora: aborta so acima de max(3 graus, tol_giro) e de max(4 cm, tol_lat + 1 cm) (sem ENCOSTO_RAPIDO: igual a antes).
Uso: python3 aplicar_encosto_tol_coerente.py [--arquivo copia.py] [--desfazer]"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _patch_texto import rodar
ARQ = os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts/alinhador_passagem.py')
TROCAS = [
    ("            elif abs(ang) > math.radians(3.0) or (centro is not None and abs(centro) > 0.04):\n"
     "                self.abortar('nao consegui alinhar com a mesa",
     "            elif abs(ang) > max(math.radians(3.0), self.tol_giro) or (\n"
     "                    centro is not None and abs(centro) > max(0.04, self.tol_lat + 0.01)):   # ENCOSTO_TOL_COERENTE (27/11)\n"
     "                self.abortar('nao consegui alinhar com a mesa"),
]
if __name__ == '__main__':
    rodar('encosto_tol_coerente', 'ENCOSTO_TOL_COERENTE', ARQ, TROCAS, doc=__doc__)
