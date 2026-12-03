#!/usr/bin/env python3
"""MODO_MISSAO (28/11): modo simples no painel do robo (~/MISSAO_TAREFA) e escolha do arquivo da missao.

- botao no topo alterna entre o menu principal (todos os controles) e o modo missao;
- modo missao: iniciar/parar o robo, escolher a missao, iniciar COM GARRA ou SO RECONHECER, dados e logs;
- menu principal: so ganha a escolha da missao ("Automatico" = o .yaml mais novo, como antes);
- no modo missao a missao so parte se o plano da tarefa passar (mesas no mapa).

Precisa do PAINEL_OFICIAL aplicado. Uso: aplicar_modo_missao.py [--pasta DIR] [--desfazer]
Depois de aplicar ou desfazer: reiniciar o painel.
"""
import argparse
import glob
import os
import shutil
import sys
import time

MARCA = 'MODO_MISSAO'

PY = [
    # escolha da tarefa
    ("def tarefa():\n"
     "    t = sorted(glob.glob(D + '/*.yaml') + glob.glob(D + '/*.yml'), key=os.path.getmtime)\n"
     "    return t[-1] if t else None\n",
     "def tarefas():\n"
     "    return sorted(glob.glob(D + '/*.yaml') + glob.glob(D + '/*.yml'), key=os.path.getmtime)\n"
     "\n"
     "\n"
     "def tarefa():\n"
     "    # MODO_MISSAO: a escolhida na tela; sem escolha, o .yaml mais novo. Escolhida que sumiu = nenhuma.\n"
     "    t = tarefas()\n"
     "    escolhida = ler_estado().get('tarefa_escolhida')\n"
     "    if escolhida:\n"
     "        return next((x for x in t if os.path.basename(x) == escolhida), None)\n"
     "    return t[-1] if t else None\n"),
    ("        return 'Nenhum .yaml de tarefa em %s' % D\n",
     "        return 'Sem tarefa: escolha um .yaml de %s' % D\n"),
    ("            'caixa': e.get('caixa', 2), ",
     "            'tarefas': [os.path.basename(x) for x in reversed(tarefas())],   # MODO_MISSAO\n"
     "            'escolhida': e.get('tarefa_escolhida', ''), 'modo': e.get('missao', {}).get('modo'),\n"
     "            'caixa': e.get('caixa', 2), "),
    ("        if nome == 'caixa':\n",
     "        if nome == 'tarefa':   # MODO_MISSAO\n"
     "            if vivo(e.get('missao', {}).get('pgid')):\n"
     "                return 'missao rodando: troque depois que ela terminar'\n"
     "            v = q.get('v', [''])[0]\n"
     "            if v and v not in [os.path.basename(x) for x in tarefas()]:\n"
     "                return 'arquivo nao encontrado: %s' % v\n"
     "            e['tarefa_escolhida'] = v\n"
     "            gravar_estado(e)\n"
     "            return 'missao: %s' % (v or 'automatico (arquivo mais novo)')\n"
     "        if nome == 'caixa':\n"),
    # com garra / so reconhecer
    ("            return subir('missao', ROS + 'python3 %s \"%s\" --sem-manipulacao --eventos {PASTA}/eventos.jsonl%s' % (MISSAO, t, extra))\n",
     "            com_garra = q.get('garra', ['0'])[0] == '1'   # MODO_MISSAO: sem isso, so reconhece (como antes)\n"
     "            if q.get('conferir', ['0'])[0] == '1':\n"
     "                if q.get('t', [''])[0] != os.path.basename(t):\n"
     "                    return 'NAO INICIEI: a tarefa mudou (%s). Confira a tela e clique de novo' % os.path.basename(t)\n"
     "                p = plano(t)\n"
     "                if '!!!' in p or 'Traceback' in p or 'FINISH' not in p:\n"
     "                    _plano.clear()\n"
     "                    return 'NAO INICIEI: plano com problema: %s' % (p.splitlines() or ['vazio'])[-1]\n"
     "            r = subir('missao', ROS + 'python3 %s \"%s\" %s--eventos {PASTA}/eventos.jsonl%s'\n"
     "                      % (MISSAO, t, '' if com_garra else '--sem-manipulacao ', extra))\n"
     "            if 'iniciado' in r:\n"
     "                e = ler_estado()\n"
     "                e['missao']['modo'] = 'com garra' if com_garra else 'so reconhecimento'\n"
     "                e['missao']['tarefa'] = os.path.basename(t)\n"
     "                gravar_estado(e)\n"
     "            return r\n"),
]

SEL = '<select class="sel_tarefa" onchange="post(\'tarefa?v=\'+encodeURIComponent(this.value))"></select>'

HTML = [
    ("</style></head><body>\n",
     "/* MODO_MISSAO */\n"
     ".so-missao{display:none}body.missao .so-missao{display:block}body.missao .so-principal{display:none}\n"
     ".sel_tarefa{width:100%;margin:3px 0}#b_modo{width:auto;margin:0}#cm .mi:disabled,#cm .go:disabled{opacity:.45;cursor:default}\n"
     "body.missao #erros{max-height:30vh;overflow:auto}body.missao #saida{max-height:40vh}\n"
     "#dados{display:grid;grid-template-columns:auto 1fr;gap:2px 10px}#dados span{color:var(--mut)}\n"
     "</style></head><body>\n"),
    ('<span id="relogio">--:--</span></header>',
     '<span id="relogio">--:--</span><button id="b_modo" onclick="modo(!document.body.classList.contains(\'missao\'))"></button></header>'),
    ("<main>\n<div>\n <section><h2>Subida</h2>\n",
     "<main>\n<div>\n"
     ' <div class="so-missao" id="cm">\n'
     "  <section><h2>Robô</h2>\n"
     '   <button class="go" onclick="post(\'iniciar\')">▶ INICIAR ROBÔ (Nav2 + Garra)</button>\n'
     '   <div id="m_nav" class="comp"><span class="dot"></span>NAV2 / Base<small style="margin-left:auto"></small></div>\n'
     '   <div id="m_garra" class="comp"><span class="dot"></span>GARRA / Câmera<small style="margin-left:auto"></small></div>\n'
     '   <button class="st" onclick="if(confirm(\'Parar TUDO?\'))post(\'parar_tudo\')">■ PARAR TUDO</button>\n'
     "  </section>\n"
     '  <section style="margin-top:12px"><h2>Missão</h2>\n'
     "   " + SEL + "\n"
     '   <button id="m_com" class="mi" onclick="iniciar(1)">🦾 INICIAR COM GARRA</button>\n'
     '   <button id="m_rec" class="go" onclick="iniciar(0)">👁 INICIAR SÓ RECONHECENDO OS CUBOS</button>\n'
     '   <button class="wa" onclick="post(\'encerrar_missao\')">⏹ Encerrar → ir ao FINISH</button>\n'
     '   <button class="st" onclick="if(confirm(\'Matar a missão agora?\'))post(\'abortar_missao\')">✖ Abortar missão</button>\n'
     '   <div id="msg2" style="color:var(--wa);font-weight:600;min-height:1.4em"></div>\n'
     "  </section>\n"
     '  <section style="margin-top:12px"><h2>Dados da missão</h2><div id="dados"></div></section>\n'
     " </div>\n"
     ' <div class="so-principal">\n'
     " <section><h2>Subida</h2>\n"),
    (' <section style="margin-top:12px"><h2>Missão</h2>\n  <button id="b_missao"',
     ' <section style="margin-top:12px"><h2>Missão</h2>\n'
     "  <small>Arquivo da missão</small>" + SEL + "\n"
     '  <button id="b_missao"'),
    (' <section style="margin-top:12px"><h2>Processos e USB</h2><div class="procs" id="procs"></div></section>\n</div>\n',
     ' <section style="margin-top:12px"><h2>Processos e USB</h2><div class="procs" id="procs"></div></section>\n </div>\n</div>\n'),
    ("async function post(a){$('msg').textContent='...';const r=await fetch('/acao/'+a,{method:'POST'});$('msg').textContent=(await r.json()).msg;tick()}\n",
     "const msg=t=>{$('msg').textContent=$('msg2').textContent=t};\n"
     "async function post(a){msg('...');const r=await fetch('/acao/'+a,{method:'POST'});msg((await r.json()).msg);tick()}\n"
     "// MODO_MISSAO\n"
     "function modo(m){document.body.classList.toggle('missao',m);localStorage.setItem('modo_missao',m?'1':'');\n"
     " $('b_modo').textContent=m?'☰ Menu principal':'🎯 Modo missão'}\n"
     "let tarefaTela='';\n"
     "function iniciar(g){if(!tarefaTela){msg('Sem tarefa: escolha o arquivo');return}\n"
     " if(!confirm((g?'COM GARRA: o robô anda e o BRAÇO se move.':'SÓ RECONHECIMENTO: o robô anda, o braço não pega.')+'\\nTarefa: '+tarefaTela+'\\nIniciar?'))return;\n"
     " post('missao?conferir=1&garra='+g+'&t='+encodeURIComponent(tarefaTela))}\n"
     "function telaMissao(s){tarefaTela=s.tarefa||'';\n"
     " document.querySelectorAll('.sel_tarefa').forEach(el=>{if(document.activeElement===el)return;\n"
     "  const h='<option value=\"\">Automático (arquivo mais novo)</option>'+s.tarefas.map(t=>`<option value=\"${esc(t)}\">${esc(t)}</option>`).join('')\n"
     "   +(s.escolhida&&!s.tarefas.includes(s.escolhida)?`<option value=\"${esc(s.escolhida)}\">SUMIU: ${esc(s.escolhida)}</option>`:'');\n"
     "  if(el.dataset.h!==h){el.innerHTML=h;el.dataset.h=h}el.value=s.escolhida;el.disabled=s.comp.missao.vivo});\n"
     " for(const [id,c] of [['nav',s.comp.nav],['garra',s.comp.garra]]){const el=$('m_'+id);el.className='comp '+(c.pronto?'ok':c.vivo?'wa':'er');\n"
     "  el.querySelector('small').textContent=c.pronto?'PRONTO':c.vivo?'subindo...':'parado'}\n"
     " const ok=s.comp.nav.pronto&&s.comp.garra.pronto&&!s.comp.missao.vivo&&!!s.tarefa;$('m_com').disabled=$('m_rec').disabled=!ok;\n"
     " const n=t=>s.eventos.filter(e=>e.tipo==t).length;\n"
     " $('dados').innerHTML=[['Situação',s.comp.missao.vivo?'RODANDO':'parada'],['Tarefa',s.tarefa||'nenhuma'],['Última partida',s.modo||'-'],\n"
     "  ['Mapa',s.mapa],['Caixa START',s.caixa],['Chegadas',n('NAV')],['Cubos identificados',new Set(s.eventos.filter(e=>e.tipo=='CUBO').map(e=>e.texto)).size],\n"
     "  ['Pulados',n('PULADO')],['Erros',n('ERRO')]].map(([a,b])=>`<span>${a}</span><b>${esc(b)}</b>`).join('')}\n"),
    (" let s;try{s=await (await fetch('/estado')).json()}catch(e){$('msg').textContent='painel fora do ar';return}\n",
     " let s;try{s=await (await fetch('/estado')).json()}catch(e){msg('painel fora do ar');return}\n"
     " telaMissao(s);\n"),
    ("tick();setInterval(tick,1500);\n",
     "modo(location.hash=='#missao'||!!localStorage.getItem('modo_missao'));\n"
     "tick();setInterval(tick,1500);\n"),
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
    ap.add_argument('--desfazer', action='store_true')
    a = ap.parse_args()
    arqs = [os.path.join(a.pasta, n) for n in ('painel_robo.py', 'painel_robo.html')]

    if a.desfazer:
        baks = [sorted(glob.glob(f + '.bak_modomissao_*')) for f in arqs]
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
    novos = [trocar(textos[0], PY, arqs[0]), trocar(textos[1], HTML, arqs[1])]
    compile(novos[0], arqs[0], 'exec')
    data = time.strftime('%Y%m%d_%H%M%S')
    for f, t in zip(arqs, novos):
        shutil.copy2(f, f + '.bak_modomissao_' + data)
        open(f, 'w', encoding='utf-8').write(t)
        print('aplicado', f)


if __name__ == '__main__':
    main()
