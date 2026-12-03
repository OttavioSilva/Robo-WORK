#!/usr/bin/env python3
"""COR_FIRME (28/11): a missao espera a 1a mensagem da camera antes de contar o tempo (a descoberta
demora e dava 'cor?'); cubo visto com a camera falando e sem cor lida = VERMELHO (deduzido; o azul
foi lido em 100% dos quadros). Uso: [--arquivo missao.py] [--desfazer]"""
import argparse, datetime, glob, os, shutil, sys
ap = argparse.ArgumentParser()
ap.add_argument('--arquivo', default=os.path.expanduser('~/robo_jazzy_ws/ferramentas/missao/missao_tarefa_garra.py'))
ap.add_argument('--desfazer', action='store_true'); a = ap.parse_args(); f = a.arquivo
if a.desfazer:
    b = sorted(glob.glob(f + '.bak_cor_firme_*'))
    if not b: sys.exit('sem backup')
    shutil.copy2(b[-1], f); print('voltou', b[-1]); sys.exit()
t = open(f).read()
if 'COR_FIRME' in t: sys.exit('ja aplicado. Nada feito.')
def bloco(t, nome, trocas):
    i = t.index('def %s(' % nome); j = t.index('\ndef ', i + 5); b = t[i:j]
    for de, por in trocas:
        assert b.count(de) == 1, nome + ': ' + de
        b = b.replace(de, por)
    return t[:i] + b + t[j:]
def espera(lista, segundos_depois):
    return ("""    fim, primeira = time.monotonic() + 8.0, False   # COR_FIRME: ate 8 s pela 1a mensagem
    while time.monotonic() < fim:
        if %s and not primeira:
            primeira, fim = True, time.monotonic() + %s
""" % (lista, segundos_depois))
t = bloco(t, 'cor_camera', [
    ("""    no.create_subscription(String, '/camera/tags_cores',
                           lambda m: votos.update([c for c in [json.loads(m.data).get(str(cubo))] if c]), 10)
    fim = time.monotonic() + segundos
    while time.monotonic() < fim and sum(votos.values()) < 8:
""", """    msgs = []
    def ao(m):
        msgs.append(1)
        votos.update([c for c in [json.loads(m.data).get(str(cubo))] if c])
    no.create_subscription(String, '/camera/tags_cores', ao, 10)
""" + espera('msgs', 'segundos') + """        if sum(votos.values()) >= 8:
            break
"""),
    ("    return votos.most_common(1)[0][0] if votos else None",
     "    if votos:\n        return votos.most_common(1)[0][0]\n    return 'SEM_COR' if len(msgs) >= 10 else None")])
t = bloco(t, 'caixas_camera', [("""    fim = time.monotonic() + segundos
    while time.monotonic() < fim:
""", espera('lidas', 'segundos'))])
def troca(t, de, por):
    assert t.count(de) == 1, de
    return t.replace(de, por)
t = troca(t, "        pedida = cores_tarefa.get(cubo)\n", """        sem_cor = vista == 'SEM_COR'
        if sem_cor:
            vista = None
        pedida = cores_tarefa.get(cubo)
""")
t = troca(t, "        fonte = 'camera' if vista else 'arquivo' if pedida else 'nao lida'\n",
"""        fonte = 'camera' if vista else 'arquivo' if pedida else 'nao lida'
        if cor is None and sem_cor:
            cor, fonte = 'RED', 'deduzida: nao li azul'
""")
compile(t, f, 'exec')
shutil.copy2(f, f + '.bak_cor_firme_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
open(f, 'w').write(t); print('aplicado', f)
