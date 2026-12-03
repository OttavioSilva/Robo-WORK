#!/usr/bin/env python3
"""PORTA_DIRETA (28/11/2026): base ligada direto no notebook (sem hub), porta usb-0:3.
Uso: python3 aplicar_porta_direta.py [--arquivo YAML] [--desfazer]"""
import argparse, datetime, glob, os, re, shutil, sys
import yaml
MARCA = 'PORTA_DIRETA'
NOVA = '/dev/serial/by-path/pci-0000:00:14.0-usb-0:3:1.0-port0'
ap = argparse.ArgumentParser()
ap.add_argument('--arquivo', default=os.path.expanduser('~/robo_jazzy_ws/src/robo_hardware/config/hardware.yaml'))
ap.add_argument('--desfazer', action='store_true')
a = ap.parse_args(); p = os.path.realpath(a.arquivo)
if a.desfazer:
    b = sorted(glob.glob(p + '.bak_porta_direta_*'))
    if not b: sys.exit('sem backup')
    shutil.copy2(b[-1], p); print('voltou', b[-1]); sys.exit()
txt = open(p).read()
if MARCA in txt: sys.exit('ja aplicado. Nada feito.')
m = re.findall(r'^    serial_port: (\S+)\n', txt, re.M)
if len(m) != 1: sys.exit('!!! esperava exatamente 1 serial_port. Nada gravado.')
novo = txt.replace(f'    serial_port: {m[0]}\n', f'    # {MARCA} (28/11): era {m[0]}\n    serial_port: {NOVA}\n')
x, y = yaml.safe_load(txt), yaml.safe_load(novo)
q = y['robo_hardware']['ros__parameters']; assert q['serial_port'] == NOVA
q['serial_port'] = m[0]; assert x == y, 'mudou mais que serial_port'
bak = f'{p}.bak_porta_direta_{datetime.datetime.now():%Y%m%d_%H%M%S}'
shutil.copy2(p, bak); open(p, 'w').write(novo); print('gravado', p, 'backup', bak)
