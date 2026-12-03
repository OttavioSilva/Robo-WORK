#!/usr/bin/env python3
"""AVISO_CAIXAS (28/11): janela na tela com uma coluna colorida por caixa, na ordem em que aparecem
(esquerda -> direita). Uso: [--arquivo missao.py] [--desfazer]"""
import argparse, datetime, glob, os, shutil, sys
ap = argparse.ArgumentParser()
ap.add_argument('--arquivo', default=os.path.expanduser('~/robo_jazzy_ws/ferramentas/missao/missao_tarefa_garra.py'))
ap.add_argument('--desfazer', action='store_true'); a = ap.parse_args(); f = a.arquivo
J = os.path.expanduser('~/robo_jazzy_ws/ferramentas/missao/aviso_caixas.py')
if a.desfazer:
    b = sorted(glob.glob(f + '.bak_aviso_caixas_*'))
    if not b: sys.exit('sem backup')
    shutil.copy2(b[-1], f); print('voltou', b[-1]); sys.exit()
t = open(f).read()
if 'AVISO_CAIXAS' in t: sys.exit('ja aplicado. Nada feito.')
de = "                    nomes = [{'RED': 'VERMELHA', 'BLUE': 'AZUL'}[k] for k in caixas_camera()]\n"
assert t.count(de) == 1, 'trecho nao encontrado (aplicar_cor_caixas primeiro)'
n = t.replace(de, de + """                    if nomes:   # AVISO_CAIXAS (28/11)
                        import subprocess
                        subprocess.Popen([sys.executable, os.path.join(AQUI, 'aviso_caixas.py'), mesa] + nomes,
                                         stderr=subprocess.DEVNULL, start_new_session=True)
""")
compile(n, f, 'exec')
shutil.copy2(f, f + '.bak_aviso_caixas_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
open(f, 'w').write(n); print('aplicado', f)
