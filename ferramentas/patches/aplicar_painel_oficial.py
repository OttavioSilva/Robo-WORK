#!/usr/bin/env python3
"""PAINEL_OFICIAL (28/11): o painel do robo (~/MISSAO_TAREFA) sobe sempre com a arena oficial (arena_manual).

- mapa travado em arena_manual (mesas e pontos vem dele a cada subida do Nav2, pelo subir_nav.sh);
- caixa START volta para 2 a cada abertura do painel (da para trocar na tela);
- o plano mostrado e recalculado quando o cadastro de mesas muda;
- a tarefa de teste da arena pequena (missao_teste.yaml) sai da pasta para ~/missoes.

Uso: aplicar_painel_oficial.py [--pasta DIR] [--guardar DIR] [--desfazer]
Depois de aplicar ou desfazer: reiniciar o painel.
"""
import argparse
import glob
import os
import shutil
import sys
import time

MARCA = 'PAINEL_OFICIAL'
TESTE = 'missao_teste.yaml'
GUARDADO = 'missao_teste_arena_pequena.yaml'

PY = [
    ("PORTA_WEB = 8095\n",
     "PORTA_WEB = 8095\n"
     "MAPA_OFICIAL = 'arena_manual'   # PAINEL_OFICIAL (28/11): unico mapa deste painel\n"
     "CAIXA_PADRAO = 2   # PAINEL_OFICIAL: caixa START a cada abertura do painel\n"),
    ("    k = (t, os.path.getmtime(t))\n",
     "    areas = H + '/mapas/service_areas.yaml'\n"
     "    k = (t, os.path.getmtime(t), os.path.getmtime(areas) if os.path.exists(areas) else 0)\n"),
    ("        if nome == 'mapa':\n"
     "            e['mapa'] = q.get('v', ['arena_manual'])[0]\n"
     "            gravar_estado(e)\n"
     "            return 'mapa = %s (vale na proxima subida do Nav2)' % e['mapa']\n",
     "        if nome == 'mapa':\n"
     "            return 'mapa travado na arena oficial (%s)' % MAPA_OFICIAL\n"),
    ("H, e.get('mapa', 'arena_manual'))", "H, MAPA_OFICIAL)"),
    ("'mapa': e.get('mapa', 'arena_manual'),", "'mapa': MAPA_OFICIAL,"),
    ("    print('Painel do robo em http://localhost:%d' % porta, flush=True)\n"
     "    ThreadingHTTPServer(('127.0.0.1', porta), H_).serve_forever()\n",
     "    servidor = ThreadingHTTPServer(('127.0.0.1', porta), H_)   # porta ocupada falha antes de mexer no estado\n"
     "    gravar_estado(dict(ler_estado(), mapa=MAPA_OFICIAL, caixa=CAIXA_PADRAO))   # PAINEL_OFICIAL\n"
     "    print('Painel do robo em http://localhost:%d' % porta, flush=True)\n"
     "    servidor.serve_forever()\n"),
]
HTML = [
    ('<option value="arena_manual">Arena</option><option value="teste_bancada">Teste bancada</option>'
     '<option value="arena_fusion">Arena pequena</option></select>',
     '<option value="arena_manual">Arena oficial</option></select><!-- PAINEL_OFICIAL -->'),
]


def trocar(texto, trocas, arq):
    for velho, novo in trocas:
        n = texto.count(velho)
        if n != 1:
            sys.exit('RECUSADO: em %s esperava 1 ocorrencia, achei %d: %r' % (arq, n, velho[:60]))
        texto = texto.replace(velho, novo)
    return texto


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pasta', default=os.path.expanduser('~/MISSAO_TAREFA'))
    ap.add_argument('--guardar', default=os.path.expanduser('~/missoes'))
    ap.add_argument('--desfazer', action='store_true')
    a = ap.parse_args()
    arqs = [os.path.join(a.pasta, n) for n in ('painel_robo.py', 'painel_robo.html')]
    teste, guardado = os.path.join(a.pasta, TESTE), os.path.join(a.guardar, GUARDADO)

    if a.desfazer:
        baks = [sorted(glob.glob(f + '.bak_oficial_*')) for f in arqs]
        if not all(baks):
            sys.exit('RECUSADO: sem backup para desfazer')
        for f, b in zip(arqs, baks):
            shutil.copy2(b[-1], f)
            print('restaurado', f)
        if os.path.exists(guardado) and not os.path.exists(teste):
            shutil.move(guardado, teste)
            print('devolvido', teste)
        return

    textos = [open(f, encoding='utf-8').read() for f in arqs]
    if any(MARCA in t for t in textos):
        print('Ja aplicado (%s). Nada feito.' % MARCA)
        return
    novos = [trocar(textos[0], PY, arqs[0]), trocar(textos[1], HTML, arqs[1])]
    compile(novos[0], arqs[0], 'exec')
    mover = os.path.exists(teste) and 'MESA' in open(teste, encoding='utf-8').read()
    if mover and os.path.exists(guardado):
        sys.exit('RECUSADO: ja existe ' + guardado)
    data = time.strftime('%Y%m%d_%H%M%S')
    for f, t in zip(arqs, novos):
        shutil.copy2(f, f + '.bak_oficial_' + data)
        open(f, 'w', encoding='utf-8').write(t)
        print('aplicado', f)
    if mover:
        shutil.move(teste, guardado)
        print('tarefa de teste guardada em', guardado)


if __name__ == '__main__':
    main()
