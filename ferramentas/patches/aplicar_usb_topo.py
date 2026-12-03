#!/usr/bin/env python3
"""USB_TOPO (28/11): processos e USB numa faixa no topo do painel, visivel nos dois modos.

Precisa do MODO_MISSAO aplicado. Uso: aplicar_usb_topo.py [--pasta DIR] [--desfazer]
Depois: reiniciar o painel. Desfazer este ANTES de desfazer o modo missao.
"""
import argparse
import glob
import os
import shutil
import sys
import time

MARCA = 'USB_TOPO'
HTML = [
    ("</style></head><body>\n",
     "/* USB_TOPO */\n"
     "#faixa{margin:12px 12px 0;display:flex;flex-wrap:wrap;gap:8px 18px;align-items:center}#faixa h2{margin:0}\n"
     "#usb,#procs{display:flex;flex-wrap:wrap;gap:6px}\n"
     "#faixa span{padding:4px 10px;border-radius:6px;font-size:13px;font-weight:600;background:#4a2226;color:#ffb3b3;border:1px solid var(--er)}\n"
     "#faixa span::before{content:\"✖ \"}#faixa span.ok{background:#17352a;color:#c9f5da;border-color:var(--ok)}#faixa span.ok::before{content:\"✔ \"}\n"
     "#usb span{font-size:16px}\n"
     "</style></head><body>\n"),
    (' <section style="margin-top:12px"><h2>Processos e USB</h2><div class="procs" id="procs"></div></section>\n', ''),
    ("<main>\n",
     '<section id="faixa"><h2>USB</h2><div id="usb"></div><h2>Processos</h2><div id="procs"></div></section>\n<main>\n'),
    (" $('procs').innerHTML=s.portas.map(p=>`<span class=\"${p.ok?'ok':''}\">USB ${p.nome}</span>`).join('')+s.procs.map(",
     " $('usb').innerHTML=s.portas.map(p=>`<span class=\"${p.ok?'ok':''}\">${p.nome}${p.ok?'':' DESCONECTADA'}</span>`).join('');\n"
     " $('procs').innerHTML=s.procs.map("),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pasta', default=os.path.expanduser('~/MISSAO_TAREFA'))
    ap.add_argument('--desfazer', action='store_true')
    a = ap.parse_args()
    arq = os.path.join(a.pasta, 'painel_robo.html')
    if a.desfazer:
        baks = sorted(glob.glob(arq + '.bak_usbtopo_*'))
        if not baks:
            sys.exit('RECUSADO: sem backup para desfazer')
        shutil.copy2(baks[-1], arq)
        print('restaurado', arq)
        return
    t = open(arq, encoding='utf-8').read()
    if MARCA in t:
        print('Ja aplicado (%s). Nada feito.' % MARCA)
        return
    if 'MODO_MISSAO' not in t:
        sys.exit('RECUSADO: aplique o MODO_MISSAO antes')
    for velho, novo in HTML:
        if t.count(velho) != 1:
            sys.exit('RECUSADO: esperava 1 ocorrencia: %r' % velho[:60])
        t = t.replace(velho, novo)
    shutil.copy2(arq, arq + '.bak_usbtopo_' + time.strftime('%Y%m%d_%H%M%S'))
    open(arq, 'w', encoding='utf-8').write(t)
    print('aplicado', arq)


if __name__ == '__main__':
    main()
