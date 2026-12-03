#!/usr/bin/env python3
"""SH03_COLADA (27/11/2026) - ~/mapas/arena_manual/arena.pgm: SH03 encostada na parede norte.

A planta (arena_cotada.png) tinha 88 mm entre a SH03 e a parede; na arena real ela e colada (Marcos, 27/11).
A fresta de ~10 cm no mapa virou "passagem de 0,40 m" para a WS09 (11:29: 2 travessias, ~55 s, FALHOU).
Preenche as celulas livres entre o topo da estante e a parede (x 3,89-4,49, y 9,40-9,50: 20 celulas).
Encosto na SH03 nao muda: celulas novas a 12 cm do canto do robo encostado (face 10 cm, parede 16 cm).
Marca: arquivo arena.pgm.sh03_colada (o pgm nao tem onde escrever). Reiniciar a stack (map_server/AMCL) depois.
Uso: python3 aplicar_sh03_colada.py [--arquivo copia.pgm] [--desfazer]"""
import argparse, datetime, glob, os, re, shutil, sys
ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument('--arquivo', default=os.path.expanduser('~/mapas/arena_manual/arena.pgm'))
ap.add_argument('--desfazer', action='store_true')
a = ap.parse_args(); marca = a.arquivo + '.sh03_colada'
if a.desfazer:
    baks = sorted(glob.glob(a.arquivo + '.bak_sh03_colada_*'))
    if not os.path.exists(marca) or not baks: sys.exit('SH03_COLADA nao esta aplicado: nada feito')
    shutil.copy2(baks[-1], a.arquivo); os.remove(marca); print('desfeito: voltou', baks[-1]); sys.exit()
if os.path.exists(marca): sys.exit('SH03_COLADA ja aplicado (marca %s): nada feito' % marca)
b = open(a.arquivo, 'rb').read(); t = re.findall(rb'\S+', b[:200]); w, h = int(t[1]), int(t[2])
cab, d = b[:len(b) - w * h], bytearray(b[len(b) - w * h:])
res, ox, oy = 0.05, -0.66, -0.66
row = lambda y: h - 1 - int((y - oy) / res)
jb, jw = row(9.37), row(9.52)
cols = [i for i in range(w) if d[jb * w + i] < 100 and 3.5 < ox + (i + .5) * res < 4.5]
mud = [(j, i) for j in range(jw + 1, jb) for i in cols if d[j * w + i] >= 100]
if len(mud) != 20 or jb - jw != 3: sys.exit('ERRO: esperava 20 celulas em 2 linhas, achei %d (%d linhas): mapa diferente?' % (len(mud), jb - jw - 1))
for j, i in mud: d[j * w + i] = 0
antes = b[len(b) - w * h:]; dif = sum(1 for x, y in zip(antes, d) if x != y)
assert dif == 20, dif
bak = a.arquivo + '.bak_sh03_colada_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
shutil.copy2(a.arquivo, bak); open(a.arquivo, 'wb').write(cab + bytes(d)); open(marca, 'w').write('SH03_COLADA 27/11: 20 celulas x 3.89-4.49 y 9.40-9.50\n')
print('backup:', bak); print('gravado:', a.arquivo, '(%d celulas)' % dif)
