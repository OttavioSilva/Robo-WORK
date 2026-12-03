#!/usr/bin/env python3
"""ESVAZIAR_SLOTS (28/11): botao no painel (dois modos) que mostra e zera os slots da garra.

Usa a tela :8092 se estiver no ar; senao grava direto no varredura.yaml.
Uso: aplicar_esvaziar_slots.py [--pasta DIR] [--desfazer]. Depois: reiniciar o painel.
"""
import argparse
import glob
import os
import shutil
import sys
import time

MARCA = 'ESVAZIAR_SLOTS'
BOTAO = ('<button class="wa" onclick="if(confirm(\'Os slots estão VAZIOS de verdade no robô? Zerar?\'))post(\'esvaziar_slots\')">'
         '🗑 Esvaziar slots <span class="slots"></span></button>\n')
PY = [
    ("def acao(nome, q):\n",
     "ARQ_VARREDURA = H + '/robo_work_teste/garra/garra_coleta/config/varredura.yaml'   # ESVAZIAR_SLOTS\n"
     "\n\n"
     "def slots_ocupados():\n"
     "    import yaml\n"
     "    try:\n"
     "        return [o is not None for o in yaml.safe_load(open(ARQ_VARREDURA))['ocupados']]\n"
     "    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError):\n"
     "        return []\n"
     "\n\n"
     "def esvaziar_slots():\n"
     "    import urllib.error\n"
     "    import urllib.request\n"
     "    import yaml\n"
     "    try:\n"
     "        r = urllib.request.urlopen(urllib.request.Request('http://localhost:8092/esvaziar', data=b'{}',\n"
     "                                   headers={'Content-Type': 'application/json'}), timeout=5)\n"
     "        m = json.load(r)['msg']\n"
     "        return 'slots esvaziados' if m == 'ok' else 'NAO esvaziei: %s' % m\n"
     "    except urllib.error.URLError as ex:\n"
     "        if not isinstance(ex.reason, ConnectionRefusedError):\n"
     "            return 'NAO esvaziei: tela da varredura nao respondeu (%s)' % ex.reason\n"
     "    d = yaml.safe_load(open(ARQ_VARREDURA))\n"
     "    d['ocupados'] = [None, None, None]\n"
     "    with open(ARQ_VARREDURA + '.tmp', 'w') as f:\n"
     "        f.write('# varredura (gravado pelo painel)\\n')\n"
     "        yaml.safe_dump(d, f, sort_keys=False)\n"
     "    os.replace(ARQ_VARREDURA + '.tmp', ARQ_VARREDURA)\n"
     "    return 'slots esvaziados (tela da varredura fechada)'\n"
     "\n\n"
     "def acao(nome, q):\n"),
    ("        if nome == 'caixa':\n",
     "        if nome == 'esvaziar_slots':\n"
     "            if vivo(e.get('missao', {}).get('pgid')):\n"
     "                return 'missao rodando: nao mexo nos slots'\n"
     "            return esvaziar_slots()\n"
     "        if nome == 'caixa':\n"),
    ("            'caixa': e.get('caixa', 2), ", "            'slots': slots_ocupados(), 'caixa': e.get('caixa', 2), "),
]
HTML = [
    ('   <button id="m_com" class="mi"', '   ' + BOTAO + '   <button id="m_com" class="mi"'),
    ('  <button id="b_missao"', '  ' + BOTAO + '  <button id="b_missao"'),
    (" telaMissao(s);\n",
     " telaMissao(s);\n"
     " document.querySelectorAll('.slots').forEach(el=>el.textContent=s.slots.map((o,i)=>`[${i}: ${o?'CHEIO':'livre'}]`).join(' '));   // ESVAZIAR_SLOTS\n"),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pasta', default=os.path.expanduser('~/MISSAO_TAREFA'))
    ap.add_argument('--desfazer', action='store_true')
    a = ap.parse_args()
    arqs = [os.path.join(a.pasta, n) for n in ('painel_robo.py', 'painel_robo.html')]
    if a.desfazer:
        baks = [sorted(glob.glob(f + '.bak_slots_*')) for f in arqs]
        if not all(baks):
            sys.exit('RECUSADO: sem backup para desfazer')
        for f, b in zip(arqs, baks):
            shutil.copy2(b[-1], f)
            print('restaurado', f)
        return
    textos = [open(f, encoding='utf-8').read() for f in arqs]
    if any(MARCA in t for t in textos):
        print('Ja aplicado (%s). Nada feito.' % MARCA)
        return
    novos = []
    for f, t, lista in zip(arqs, textos, (PY, HTML)):
        for velho, novo in lista:
            if t.count(velho) != 1:
                sys.exit('RECUSADO: %s: esperava 1 ocorrencia de %r' % (f, velho[:60]))
            t = t.replace(velho, novo)
        novos.append(t)
    compile(novos[0], arqs[0], 'exec')
    data = time.strftime('%Y%m%d_%H%M%S')
    for f, t in zip(arqs, novos):
        shutil.copy2(f, f + '.bak_slots_' + data)
        open(f, 'w', encoding='utf-8').write(t)
        print('aplicado', f)


if __name__ == '__main__':
    main()
