#!/usr/bin/env python3
"""CALIBRAR_AUTO (28/11): calibra a pose da webcam sem janela: UM cubo parado em posicao medida.
Uso: calibrar_auto.py X_cm Y_cm [--mesa-cm 0] [--so-olhar]
  X = da BORDA DIANTEIRA ate o meio do cubo; Y = do centro, esquerda positivo; mesa = altura do apoio do cubo."""
import argparse
import json
import math
import sys
import time

import numpy as np

import calibrar_camera as K
from calibrar_camera import cc

ap = argparse.ArgumentParser()
ap.add_argument('x', type=float)
ap.add_argument('y', type=float)
ap.add_argument('--mesa-cm', type=float, default=0.0)
ap.add_argument('--so-olhar', action='store_true')
a = ap.parse_args()
mesa = a.mesa_cm / 100.0
cam = cc.abrir_camera(cc.achar_webcam())
ok, f = cam.read()
if not ok:
    sys.exit('nao abriu a camera')
det = cc.DetectorTags(*cc.carregar_calibracao(f.shape[1], f.shape[0]))
cal, vistos, fim = K.Calibracao(), {}, time.time() + 8
while time.time() < fim:
    ok, f = cam.read()
    if not ok:
        continue
    tags = [t for t in det.detectar(f) if t[0] not in (256, 11)]
    cal.adicionar(tags)
    for t in tags:
        vistos.setdefault(t[0], []).append(t[1])
cam.release()
if len(vistos) != 1:
    sys.exit('preciso ver EXATAMENTE um cubo (vi os IDs %s)' % sorted(vistos))
est = cal.estimar()
if est is None:
    sys.exit('poucas leituras ou cubo inclinado: deixe o cubo deitado, etiqueta para cima')
incl, rol, alt = est
m = dict(cal.montagem, inclinacao=round(incl, 2), z=round(alt + mesa, 4))
cantos = np.median(np.array(next(iter(vistos.values()))), 0).astype(np.float32)


def medir(m):
    return cc.centro_pelo_pixel(cantos, det.K, det.dist, cc.rotacao_camera(m),
                                np.array([m['x'], m['y'], m['z']]), mesa)


antes = medir(dict(cc.MONTAGEM_CALIBRADA or cc.MONTAGEM))
p = medir(m)
if p is None:
    sys.exit('cubo acima do horizonte: confira a camera')
m['x'] += cc.para_robo_base(a.x / 100) - float(p[0])
m['y'] += a.y / 100 - float(p[1])
p = medir(m)
if antes is not None:
    print('calibracao ANTIGA dizia: frente %.1f cm, lado %.1f cm' % (cc.da_borda(antes[0]) * 100, antes[1] * 100))
print('nova: inclinacao %.1f graus, altura %.1f cm, rolagem %+.1f graus; cubo em frente %.1f, lado %.1f cm' % (
    incl, m['z'] * 100, rol, cc.da_borda(p[0]) * 100, p[1] * 100))
if abs(rol) > 5:
    print('AVISO: a imagem esta torta %.0f graus: endireite a camera' % rol)
if not 20 <= incl <= 70 or not 0.35 <= m['z'] <= 0.75:
    sys.exit('NAO SALVEI: inclinacao/altura fora do possivel (o cubo esta mesmo na mesa informada?)')
if a.so_olhar:
    sys.exit(print('(so olhei, nada salvo)'))
cc.ARQ_MONTAGEM.parent.mkdir(parents=True, exist_ok=True)
cc.ARQ_MONTAGEM.write_text(json.dumps(m, indent=2))
print('SALVO em', cc.ARQ_MONTAGEM)
