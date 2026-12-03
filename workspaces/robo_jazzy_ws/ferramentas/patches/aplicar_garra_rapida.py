#!/usr/bin/env python3
"""GARRA_RAPIDA_VARREDURA (28/11): pegada por varredura mais rapida e sem verificacao, alturas novas das mesas.

- braco 50% mais rapido (vel_juntas 0,5 -> 0,75 rad/s; vel_reta 0,04 -> 0,06 m/s);
- sem conferir pela camera se pegou: considera pego e guarda no slot;
- esperas menores (camera 1,2 -> 0,6 s; missao 5 -> 1,5 s para identificar);
- slot livre mais perto do lado em que a plataforma esta (menos curso);
- solta o cubo 2 cm acima do ponto de deixar (folga_deixar);
- log com o tempo de cada etapa;
- alturas das mesas (cm) na arena oficial.

Uso: aplicar_garra_rapida.py [--desfazer] [--casa DIR]. Depois: reiniciar a tela :8092 e subir o Nav2 de novo.
"""
import argparse
import glob
import os
import re
import shutil
import sys
import time

import yaml

MARCA = 'GARRA_RAPIDA_VARREDURA'
ALTURAS = {'WS01': 5, 'WS02': 10, 'WS03': 15, 'WS04': 15, 'WS05': 10, 'WS06': 10, 'WS07': 5, 'WS08': 10,
           'WS09': 15, 'WS10': 15, 'PP01': 10, 'PP02': 10, 'SH01': 5, 'SH02': 5, 'SH03': 5, 'SH04': 5}
WEB = 'robo_work_teste/garra/scripts/varredura_web.py'
CFG = 'robo_work_teste/garra/garra_coleta/config/varredura.yaml'
GV = 'robo_jazzy_ws/ferramentas/missao/garra_varredura.py'
MIS = 'robo_jazzy_ws/ferramentas/missao/missao_tarefa_garra.py'
AREAS = ['mapas/arena_manual/arena_manual_service_areas.yaml', 'mapas/service_areas.yaml']

TROCAS = {
    WEB: [
        ("    def slot_livre(self):\n        for i, v in enumerate(self.cfg['ocupados']):\n            if v is None:\n                return i\n",
         "    def slot_livre(self):\n"
         "        # GARRA_RAPIDA_VARREDURA: entre os livres, o mais perto de onde a plataforma esta\n"
         "        livres = [i for i, v in enumerate(self.cfg['ocupados']) if v is None]\n"
         "        if livres:\n"
         "            y = self.r.plat\n"
         "            if y is None:\n"
         "                return livres[0]\n"
         "            s = yaml.safe_load(open(SLOTS))['slots']\n"
         "            return min(livres, key=lambda i: abs((s[i].get('y_plataforma') or 0.0) - y))\n"),
        ("        c = self.r.cubo_visto(1.2)\n", "        c = self.r.cubo_visto(0.6)\n"),
        ("        if fechar:\n            c = self.r.cubo_visto(1.0)\n"
         "            if c and m['ini'][0] - 0.03 <= c[0] <= m['fim'][0] + 0.04:\n"
         "                raise RuntimeError('NAO PEGOU: a camera ainda ve o cubo na mesa')\n"
         "            self.anotar('pegou? a camera nao ve mais o cubo na mesa (confira com os olhos)')\n",
         "        if fechar:\n            self.anotar('considero pego (sem verificacao)')\n"),
        ("    def pegar_e_guardar(self):\n        self.slot_livre()\n        self.pegar()\n        self.guardar()\n",
         "    def pegar_e_guardar(self):\n        self.slot_livre()\n        t0 = time.monotonic()\n        self.pegar()\n"
         "        t1 = time.monotonic()\n        self.guardar()\n"
         "        self.anotar('TEMPO: pegar %.1f s, guardar %.1f s, ciclo %.1f s' % (\n"
         "            t1 - t0, time.monotonic() - t1, time.monotonic() - t0))\n"),
        ("            self.pinca(c['pinca_aberta'] if", None),
        ("        x, z, inc = p\n        self.juntas(PRONTA)\n",
         "        x, z, inc = p\n        z += float(self.cfg.get('folga_deixar', 0.0))   # solta acima do ponto\n"
         "        self.juntas(PRONTA)\n"),
    ],
    GV: [
        ("        time.sleep(1.5)\n        s = estado()\n",
         "        time.sleep(0.6)   # GARRA_RAPIDA_VARREDURA\n        s = estado()\n"),
    ],
    MIS: [
        ("                vistos, _ = olhar(DOM_GARRA, [cubo if cubo else -1], 5.0)\n                if not cubo:\n",
         "                vistos, _ = olhar(DOM_GARRA, [cubo if cubo else -1], 1.5)   # GARRA_RAPIDA_VARREDURA\n"
         "                if not cubo:\n"),
    ],
}
TROCAS[WEB] = [t for t in TROCAS[WEB] if t[1] is not None]


def uma(t, velho, novo, arq):
    if t.count(velho) != 1:
        sys.exit('RECUSADO: %s: esperava 1 ocorrencia de %r' % (arq, velho[:70]))
    return t.replace(velho, novo)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--casa', default=os.path.expanduser('~'))
    ap.add_argument('--desfazer', action='store_true')
    a = ap.parse_args()
    arqs = {r: os.path.join(a.casa, r) for r in [WEB, CFG, GV, MIS] + AREAS}
    if a.desfazer:
        baks = {r: sorted(glob.glob(f + '.bak_rapida_*')) for r, f in arqs.items()}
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
            novos[r] = uma(novos[r], velho, novo, r)
        compile(novos[r], r, 'exec')
    c = uma(novos[CFG], 'vel_reta: 0.04\n', 'vel_reta: 0.06\n', CFG)
    c = uma(c, 'vel_juntas: 0.5\n', 'vel_juntas: 0.75\n', CFG)
    novos[CFG] = '# %s\n%sfolga_deixar: 0.02\n' % (MARCA, c)
    antes, depois = yaml.safe_load(textos[CFG]), yaml.safe_load(novos[CFG])
    assert {k for k in depois if antes.get(k) != depois[k]} == {'vel_reta', 'vel_juntas', 'folga_deixar'}
    for r in AREAS:
        atual, linhas = None, textos[r].split('\n')
        for i, ln in enumerate(linhas):
            m = re.match(r'  (\w+):\s*$', ln)
            if m:
                atual = m.group(1)
            if atual in ALTURAS and re.match(r'\s+height:', ln):
                linhas[i] = re.sub(r'height:.*', 'height: %s' % (ALTURAS[atual] / 100.0), ln)
        novos[r] = '# %s: alturas das mesas\n' % MARCA + '\n'.join(linhas)
        x, y = yaml.safe_load(textos[r]), yaml.safe_load(novos[r])
        for n, d in y['service_areas'].items():
            if n in ALTURAS:
                assert d['table']['height'] == ALTURAS[n] / 100.0, n
                x['service_areas'][n]['table']['height'] = d['table']['height']
        assert x == y, 'mudou mais que a altura em ' + r
        if not set(ALTURAS) <= set(y['service_areas']):
            print('AVISO: %s nao tem %s (nao e a arena oficial?)' % (r, sorted(set(ALTURAS) - set(y['service_areas']))))
    data = time.strftime('%Y%m%d_%H%M%S')
    for r, f in arqs.items():
        shutil.copy2(f, f + '.bak_rapida_' + data)
        open(f, 'w', encoding='utf-8').write(novos[r])
        print('aplicado', f)


if __name__ == '__main__':
    main()
