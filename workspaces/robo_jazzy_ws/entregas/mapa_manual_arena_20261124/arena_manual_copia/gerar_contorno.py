#!/usr/bin/env python3
"""MESA_CONTORNO (24/11/2026): arena.pgm -> arena_contorno.pgm: preto so na BORDA (10 cm), miolo livre.

Arena 24/11: o AMCL escorregou 23-28 cm para DENTRO das mesas da parede oeste (WS07/WS08), com encaixe
alto: ponto do scan dentro do bloco preto conta como perfeito. So com a borda, ponto 20 cm dentro da mesa
fica a 10+ cm do preto mais proximo e e penalizado. A borda (lethal) continua fechando a mesa para o planner.
Uso: python3 gerar_contorno.py [--borda 2]   (celulas de 5 cm; o arena.pgm nao muda)
"""
import argparse, os
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
ap = argparse.ArgumentParser(); ap.add_argument('--borda', type=int, default=2); a = ap.parse_args()
d = os.path.dirname(os.path.abspath(__file__))
im = np.array(Image.open(os.path.join(d, 'arena.pgm')).convert('L'))
occ = im < 100
miolo = occ & (distance_transform_edt(occ) > a.borda)
out = im.copy(); out[miolo] = 254
Image.fromarray(out).save(os.path.join(d, 'arena_contorno.pgm'))
y = open(os.path.join(d, 'arena.yaml')).read().replace('image: arena.pgm', 'image: arena_contorno.pgm')
open(os.path.join(d, 'arena_contorno.yaml'), 'w').write('# MESA_CONTORNO (24/11): gerado por gerar_contorno.py de arena.pgm\n' + y)
print('pretos: %d -> %d (miolo liberado: %d celulas)' % (occ.sum(), (out < 100).sum(), miolo.sum()))
