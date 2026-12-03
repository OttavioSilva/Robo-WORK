#!/usr/bin/env python3
"""GARRA_MAX (28/11): braco no limite dos servos e missao com cubo de qualquer numero (id 0 no yaml).

- vel_juntas 0,75 -> 1,0 rad/s (servo mais lento: 1,05); vel_reta 0,06 -> 0,10 m/s; pausa da pinca 0,4 -> 0,2 s;
- na pegada por varredura, id 0 = o cubo que a camera mais vir (ignora as etiquetas 11 e 256 do robo);
- a entrega do id 0 usa o slot do cubo que esta guardado.

Precisa do GARRA_RAPIDA_VARREDURA. Uso: aplicar_garra_max.py [--desfazer] [--casa DIR]. Reiniciar a tela :8092.
"""
import argparse
import glob
import os
import shutil
import sys
import time

import yaml

MARCA = 'GARRA_MAX'
WEB = 'robo_work_teste/garra/scripts/varredura_web.py'
CFG = 'robo_work_teste/garra/garra_coleta/config/varredura.yaml'
MIS = 'robo_jazzy_ws/ferramentas/missao/missao_tarefa_garra.py'
TROCAS = {
    WEB: [("        time.sleep(0.4)\n\n    def mover_plat", "        time.sleep(0.2)   # GARRA_MAX\n\n    def mover_plat")],
    CFG: [('vel_juntas: 0.75\n', 'vel_juntas: 1.0   # GARRA_MAX\n'), ('vel_reta: 0.06\n', 'vel_reta: 0.1\n')],
    MIS: [
        ("                if not cubo:\n                    cubo = max(vistos, key=vistos.get) if vistos else -1\n"
         "                if vistos[cubo] < 3:\n",
         "                if not cubo:   # GARRA_MAX: qualquer numero (menos as etiquetas do proprio robo)\n"
         "                    vistos = {k: v for k, v in vistos.items() if k not in (11, 256)}\n"
         "                    cubo = max(vistos, key=vistos.get) if vistos else -1\n"
         "                if vistos.get(cubo, 0) < 3:\n"),
        ("            else:\n                slot = slots_cubo.pop(cubo, None)\n",
         "            else:\n"
         "                if not cubo and slots_cubo:   # GARRA_MAX\n"
         "                    cubo = next(iter(slots_cubo))\n"
         "                slot = slots_cubo.pop(cubo, None)\n"),
    ],
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--casa', default=os.path.expanduser('~'))
    ap.add_argument('--desfazer', action='store_true')
    a = ap.parse_args()
    arqs = {r: os.path.join(a.casa, r) for r in TROCAS}
    if a.desfazer:
        baks = {r: sorted(glob.glob(f + '.bak_garramax_*')) for r, f in arqs.items()}
        if not all(baks.values()):
            sys.exit('RECUSADO: sem backup para desfazer')
        for r, f in arqs.items():
            shutil.copy2(baks[r][-1], f)
            print('restaurado', f)
        return
    textos = {r: open(f, encoding='utf-8').read() for r, f in arqs.items()}
    if any(MARCA in t for t in textos.values()):
        print('Ja aplicado (%s). Nada feito.' % MARCA)
        return
    novos = dict(textos)
    for r, lista in TROCAS.items():
        for velho, novo in lista:
            if novos[r].count(velho) != 1:
                sys.exit('RECUSADO: %s: esperava 1 ocorrencia de %r' % (r, velho[:70]))
            novos[r] = novos[r].replace(velho, novo)
        if r.endswith('.py'):
            compile(novos[r], r, 'exec')
    x, y = yaml.safe_load(textos[CFG]), yaml.safe_load(novos[CFG])
    assert {k for k in y if x.get(k) != y[k]} == {'vel_juntas', 'vel_reta'}
    data = time.strftime('%Y%m%d_%H%M%S')
    for r, f in arqs.items():
        shutil.copy2(f, f + '.bak_garramax_' + data)
        open(f, 'w', encoding='utf-8').write(novos[r])
        print('aplicado', f)


if __name__ == '__main__':
    main()
