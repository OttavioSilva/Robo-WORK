#!/usr/bin/env python3
"""OLHAR_PAREDES (27/11): liga scripts/olhar_rumo.py na ROTA_RETAS do alinhador (parametro olhar_paredes).
Uso: aplicar_olhar_paredes.py [--arquivo copia] [--desfazer]. Reiniciar o Nav2 para valer."""
import argparse
import glob
import os
import shutil
import sys
import time

MARCA = '# OLHAR_PAREDES (27/11)'
DECL = "            self.declare_parameter('retas_limite_s', 8.0)"
LOG = "            self.get_logger().info('ROTA_RETAS: %s (%.1f s): %s' % (area, time.monotonic() - t0, RR.descrever(plano)))\n"
NOVO = """            if self.p('olhar_paredes'):   # OLHAR_PAREDES (27/11)
                try:
                    import olhar_rumo
                    novo = olhar_rumo.aplicar(mapa, pm, plano)
                    if novo != plano:
                        plano = novo
                        self.get_logger().info('OLHAR_PAREDES: %s: %s' % (area, RR.descrever(plano)))
                except Exception as exc:
                    self.get_logger().warn('OLHAR_PAREDES: falhou (%s): uso o plano original' % exc)
"""

ap = argparse.ArgumentParser()
ap.add_argument('--arquivo', default=os.path.expanduser(
    '~/robo_jazzy_ws/src/robo_navigation/scripts/alinhador_passagem.py'))
ap.add_argument('--desfazer', action='store_true')
a = ap.parse_args()
if a.desfazer:
    b = sorted(glob.glob(a.arquivo + '.bak_olhar_paredes_*'))
    if not b:
        sys.exit('sem backup')
    shutil.copy2(b[-1], a.arquivo)
    sys.exit(print('restaurado de', b[-1]))
t = open(a.arquivo).read()
if MARCA in t:
    sys.exit('ja aplicado')
decl = [ln for ln in t.splitlines(True) if ln.startswith(DECL)]
if len(decl) != 1 or t.count(LOG) != 1:
    sys.exit('trecho esperado nao encontrado; nada mudado')
n = t.replace(decl[0], decl[0] + "            self.declare_parameter('olhar_paredes', True)       " + MARCA + '\n')
n = n.replace(LOG, LOG + NOVO)
compile(n, a.arquivo, 'exec')
shutil.copy2(a.arquivo, a.arquivo + '.bak_olhar_paredes_' + time.strftime('%Y%m%d_%H%M%S'))
open(a.arquivo, 'w').write(n)
print('aplicado em', a.arquivo)
