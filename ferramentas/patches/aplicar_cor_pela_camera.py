#!/usr/bin/env python3
"""COR_PELA_CAMERA (28/11): a cor anunciada e a que a camera ve; o arquivo da tarefa so vale se
ela nao ler, e a diferenca vira aviso. Uso: [--arquivo missao_tarefa_garra.py] [--desfazer]"""
import argparse, datetime, glob, os, shutil, sys
ap = argparse.ArgumentParser()
ap.add_argument('--arquivo', default=os.path.expanduser('~/robo_jazzy_ws/ferramentas/missao/missao_tarefa_garra.py'))
ap.add_argument('--desfazer', action='store_true'); a = ap.parse_args(); f = a.arquivo
if a.desfazer:
    b = sorted(glob.glob(f + '.bak_cor_camera_*'))
    if not b: sys.exit('sem backup')
    shutil.copy2(b[-1], f); print('voltou', b[-1]); sys.exit()
t = open(f).read()
if 'COR_PELA_CAMERA' in t: sys.exit('ja aplicado. Nada feito.')
def troca(t, de, por):
    assert t.count(de) == 1, 'trecho nao encontrado: ' + de
    return t.replace(de, por)
n = troca(t, "        cor = cores_tarefa.get(cubo) or cor_camera(cubo)\n", """        # COR_PELA_CAMERA (28/11): era cores_tarefa.get(cubo) or cor_camera(cubo)
        try:
            vista = cor_camera(cubo, 2.0)
        except Exception as e:
            vista = None
            evento('AVISO', 'leitura de cor falhou: %s' % e)
        pedida = cores_tarefa.get(cubo)
        cor = vista or pedida
        if vista and pedida and vista != pedida:
            evento('AVISO', 'cubo %d: camera ve %s, o arquivo diz %s (usei a camera)' % (cubo, vista, pedida))
        fonte = 'camera' if vista else 'arquivo' if pedida else 'nao lida'
""")
n = troca(n, "        evento('CUBO', 'cubo %d %s IDENTIFICADO na %s' % (cubo, nome, mesa))\n        avisar(",
          "        evento('CUBO', 'cubo %d %s IDENTIFICADO na %s (cor: %s)' % (cubo, nome, mesa, fonte))\n        avisar(")
compile(n, f, 'exec')
shutil.copy2(f, f + '.bak_cor_camera_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
open(f, 'w').write(n); print('aplicado', f)
