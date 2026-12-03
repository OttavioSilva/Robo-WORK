#!/usr/bin/env python3
"""PRONTO_INICIO (28/11): o painel procura o 'pronto' do Nav2 no INICIO do log (o fim sai da janela
quando o log cresce e os botoes ficavam travados). Uso: [--arquivo painel_robo.py] [--desfazer]"""
import argparse, datetime, glob, os, shutil, sys
ap = argparse.ArgumentParser(); ap.add_argument('--arquivo', default=os.path.expanduser('~/MISSAO_TAREFA/painel_robo.py'))
ap.add_argument('--desfazer', action='store_true'); a = ap.parse_args(); f = a.arquivo
if a.desfazer:
    b = sorted(glob.glob(f + '.bak_pronto_inicio_*'))
    if not b: sys.exit('sem backup')
    shutil.copy2(b[-1], f); print('voltou', b[-1]); sys.exit()
t = open(f).read()
if 'PRONTO_INICIO' in t: sys.exit('ja aplicado. Nada feito.')
de = "    n = ler(pasta + '/nav2.log')\n    return 'Managed nodes are active'"
assert t.count(de) == 1, 'trecho nao encontrado'
n = t.replace(de, """    try:   # PRONTO_INICIO: as mensagens de subida ficam no comeco do log
        with open(pasta + '/nav2.log', 'rb') as arq:
            n = arq.read(400000).decode('utf-8', 'replace')
    except OSError:
        return False
    return 'Managed nodes are active'""")
compile(n, f, 'exec')
shutil.copy2(f, f + '.bak_pronto_inicio_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
open(f, 'w').write(n); print('aplicado', f)
