#!/usr/bin/env python3
"""RECONHECER_MESA (28/11): tarefa com 'reconhecer: [WS_7]' vai a mesa, identifica TODOS os cubos
vistos e a cor de cada um, e volta ao FINISH, sem braco. Uso: [--arquivo missao.py] [--desfazer]"""
import argparse, datetime, glob, os, shutil, sys
ap = argparse.ArgumentParser()
ap.add_argument('--arquivo', default=os.path.expanduser('~/robo_jazzy_ws/ferramentas/missao/missao_tarefa_garra.py'))
ap.add_argument('--desfazer', action='store_true'); a = ap.parse_args(); f = a.arquivo
if a.desfazer:
    b = sorted(glob.glob(f + '.bak_reconhecer_*'))
    if not b: sys.exit('sem backup')
    shutil.copy2(b[-1], f); print('voltou', b[-1]); sys.exit()
t = open(f).read()
if 'RECONHECER_MESA' in t: sys.exit('ja aplicado. Nada feito.')
def troca(t, de, por):
    assert t.count(de) == 1, 'trecho nao encontrado: ' + de
    return t.replace(de, por)
n = troca(t, "        passos = montar_plano(t, posicoes_conhecidas(), capacidade=1)\n",
"""        passos = montar_plano(t, posicoes_conhecidas(), capacidade=1)
        olhar_em = (yaml.safe_load(open(a.tarefa)) or {}).get('reconhecer') or []
        if olhar_em:   # RECONHECER_MESA (28/11): so ir, olhar e voltar; nunca usa o braco
            a.sem_manipulacao = True
            passos = []
            for area in (str(x).upper() for x in olhar_em):
                m = mapa.get(area, area.replace('_', '').replace('WS', 'WS0') if len(area) < 5 else area)
                passos += [('ir', m), ('pegar', m, [0])]
            passos.append(('ir', 'FINISH'))
""")
n = troca(n, """                c = cubo if cubo else (max(vistos, key=vistos.get) if vistos else -1)
                if vistos.get(c, 0) >= 3:
                    identificado(c, mesa)
                else:
                    evento('AVISO', 'cubo %d NAO visto na %s' % (c, mesa))
""", """                # RECONHECER_MESA (28/11): sem numero pedido, identifica todos (menos etiquetas do robo)
                todos = [cubo] if cubo else sorted(k for k, q in vistos.items() if q >= 3 and k not in (11, 256))
                for c in todos:
                    if vistos.get(c, 0) >= 3:
                        identificado(c, mesa)
                    else:
                        evento('AVISO', 'cubo %d NAO visto na %s' % (c, mesa))
                if not todos:
                    evento('AVISO', 'nenhum cubo visto na %s' % mesa)
""")
compile(n, f, 'exec')
shutil.copy2(f, f + '.bak_reconhecer_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
open(f, 'w').write(n); print('aplicado', f)
