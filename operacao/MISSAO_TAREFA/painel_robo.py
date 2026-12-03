#!/usr/bin/env python3
"""PAINEL_ROBO (26/11 noite): um aplicativo so para subir, acompanhar e reiniciar o robo. http://localhost:8095

Sobe sem gnome-terminal (processos em segundo plano com log):
  NAV   = subir_nav.sh (BASE + AMCL + NAV2, os mesmos comandos do abrir_manual_delta.sh)
  GARRA = garra.sh (MoveIt + pegar + camera + plataforma + alcance)
  MISSAO = missao_tarefa_garra.py com o .yaml mais novo desta pasta (so libera com NAV e GARRA prontos)
Mostra: saude de cada processo, portas USB, plano, linha do tempo da missao (cubos vistos, pulos, erros)
e os erros de todos os logs. Nao usa ROS: so processos e logs.
"""
import glob
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

PORTA_WEB = 8095
MAPA_OFICIAL = 'arena_manual'   # PAINEL_OFICIAL (28/11): unico mapa deste painel
CAIXA_PADRAO = 2   # PAINEL_OFICIAL: caixa START a cada abertura do painel
D = os.path.dirname(os.path.abspath(__file__))
H = os.path.expanduser('~')
MISSAO = H + '/robo_jazzy_ws/ferramentas/missao/missao_tarefa_garra.py'
RVIZ = H + '/logs/reabertura_20261116_100105/rviz.sh'
GARRA_PORTA = '/dev/serial/by-path/pci-0000:00:14.0-usb-0:3.3:1.0-port0'
BASE = H + '/logs/painel'
os.makedirs(BASE, exist_ok=True)
ESTADO = BASE + '/estado.json'
ROS = ('source /opt/ros/jazzy/setup.bash; source ~/robo_jazzy_ws/install/setup.bash; '
       'export ROS_DOMAIN_ID=%s ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONUNBUFFERED=1; ') % os.environ.get('PAINEL_DOMINIO', '0')

# processo -> (padrao do pgrep, grupo)
PROCESSOS = [
    ('Base (ponte Arduino)', 'hardware_bridge_node', 'nav'),
    ('LiDAR', 'robo_lidar|delta2|scan_filter', 'nav'),
    ('AMCL', 'nav2_amcl/amcl|lib/nav2_amcl', 'nav'),
    ('Nav2 (bt_navigator)', 'bt_navigator', 'nav'),
    ('Alinhador', 'alinhador_passagem', 'nav'),
    ('MoveIt', 'move_group', 'garra'),
    ('Driver garra', 'ros2_control_node', 'garra'),
    ('Pegar cubo', 'garra_coleta/pegar_cubo|pegar_cubo.launch', 'garra'),
    ('Camera cubo', 'camera_cubo', 'garra'),
    ('Plataforma Y', 'plataforma_y', 'garra'),
    ('Alcance cubo', 'alcance_cubo', 'garra'),
    ('Tela varredura', 'varredura_web', 'garra'),   # COR_E_ENTREGA
]
ERRO_RE = re.compile(r'^\[ERRO\]|\[ERROR\]|\[FATAL\]|Traceback|^!!!|process has died|Serial write failed|nao respondeu|'
                     r'Exception|cannot open|can\'t open', re.I)
RUIDO_RE = re.compile(r'rviz|Extrapolation|extrapolation into the future|occupancy_map_monitor', re.I)
trava = threading.Lock()


def ler_estado():
    try:
        return json.load(open(ESTADO))
    except (OSError, ValueError):
        return {}


def gravar_estado(e):
    json.dump(e, open(ESTADO + '.tmp', 'w'))
    os.replace(ESTADO + '.tmp', ESTADO)


def vivo(pgid):
    try:
        os.killpg(int(pgid), 0)
        return True
    except (OSError, TypeError, ValueError):
        return False


def dominio(pid):
    try:
        if open('/proc/%d/comm' % pid).read().strip() in ('bash', 'sh', 'timeout'):
            return None   # shell com o padrao no texto do comando nao e o processo
        for kv in open('/proc/%d/environ' % pid, 'rb').read().split(b'\0'):
            if kv.startswith(b'ROS_DOMAIN_ID='):
                return kv[14:].decode()
    except OSError:
        return None
    return '0'


def pgrep(padrao, dominios=('0', '42')):
    """So processos do robo (dominio 0 = nav, 42 = garra); a simulacao (77) nao conta."""
    r = subprocess.run(['pgrep', '-f', padrao], capture_output=True, text=True)
    return [int(p) for p in r.stdout.split() if int(p) != os.getpid() and dominio(int(p)) in dominios]


def ler(caminho, n=400000):
    try:
        with open(caminho, 'rb') as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - n))
            return f.read().decode('utf-8', 'replace')
    except OSError:
        return ''


def subir(nome, cmd):
    e = ler_estado()
    if vivo(e.get(nome, {}).get('pgid')):
        return '%s ja esta rodando' % nome
    pasta = BASE + '/%s_%s' % (nome, time.strftime('%Y%m%d_%H%M%S'))
    os.makedirs(pasta, exist_ok=True)
    cmd = cmd.replace('{PASTA}', pasta)
    log = open(pasta + '/saida.log', 'w')
    p = subprocess.Popen(['bash', '-c', cmd], stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                         start_new_session=True, env=dict(os.environ, DISPLAY=os.environ.get('DISPLAY', ':0')))
    e[nome] = {'pgid': p.pid, 'pasta': pasta, 'inicio': time.time()}
    gravar_estado(e)
    threading.Thread(target=p.wait, daemon=True).start()   # colhe o zumbi
    return '%s iniciado (logs %s)' % (nome, pasta)


def parar(nome, forca=False):
    pg = ler_estado().get(nome, {}).get('pgid')
    if not vivo(pg):
        return '%s nao esta rodando' % nome
    if forca:
        os.killpg(pg, signal.SIGKILL)
        return '%s morto (SIGKILL)' % nome
    os.killpg(pg, signal.SIGINT if nome == 'missao' else signal.SIGTERM)

    def escalar():
        for _ in range(60 if nome == 'missao' else 20):
            time.sleep(0.5)
            if not vivo(pg):
                return
        if nome != 'missao':
            try:
                os.killpg(pg, signal.SIGKILL)
            except OSError:
                pass
    threading.Thread(target=escalar, daemon=True).start()
    return '%s: pedido de parada enviado' % nome


# SOBRAS_GARRA (27/11): nos de uma subida anterior ficam fora do grupo do painel e travam a proxima
SOBRAS_GARRA = ('[m]ove_group|[r]os2_control_node|[g]arra_coleta[/ ]|[p]ainel_garra_web|'
                '[r]obot_state_publisher|[s]tatic_transform_publisher')


def limpar_sobras_garra(padrao=SOBRAS_GARRA, espera=5.0):
    """Encerra o que sobrou da garra (so dominio 42): SIGINT e, se nao sair, SIGKILL."""
    achados = pgrep(padrao, ('42',))
    for sinal, tempo in ((signal.SIGINT, espera), (signal.SIGKILL, 1.0)):
        vivos = pgrep(padrao, ('42',))
        if not vivos:
            break
        for pid in vivos:
            try:
                os.kill(pid, sinal)
            except OSError:
                pass
        fim = time.time() + tempo
        while time.time() < fim and pgrep(padrao, ('42',)):
            time.sleep(0.3)
    return len(achados)


def parar_garra():
    r = parar('garra')
    n = len(pgrep(SOBRAS_GARRA, ('42',)))
    threading.Thread(target=limpar_sobras_garra, daemon=True).start()
    return r + (' | encerrando %d processo(s) da garra' % n if n else '')


# PARAR_TUDO_GERAL (27/11): encerra tudo do robo, mesmo o que foi aberto fora do painel
PASTAS_ROBO = re.compile(r'/opt/ros/|/(robo_jazzy_ws|robo_work_teste|m2m2_ws|MISSAO_TAREFA)/')


def processos_robo(pastas=PASTAS_ROBO):
    """PIDs de nos/launches do robo (dominios 0 e 42). Nao pega shell, editor, o proprio painel nem a simulacao."""
    achados = []
    for d in os.listdir('/proc'):
        if not d.isdigit() or int(d) == os.getpid():
            continue
        try:
            argv = open('/proc/%s/cmdline' % d, 'rb').read().decode('utf-8', 'replace').split('\0')
        except OSError:
            continue
        exe = os.path.basename(argv[0])
        if exe.startswith('python') or exe == 'ros2':
            alvo = ' '.join(argv[:4])          # python3 [-u] <script> ...
        else:
            alvo = argv[0]                     # binario de um no
        if 'painel_robo' in alvo or '.vscode' in alvo or not pastas.search(alvo):
            continue
        if dominio(int(d)) in ('0', '42'):
            achados.append(int(d))
    return achados


def matar(achar, espera=6.0):
    """SIGINT em tudo que achar() devolver; o que nao sair em 'espera' s leva SIGKILL. Devolve o que sobrou."""
    for sinal, tempo in ((signal.SIGINT, espera), (signal.SIGKILL, 2.0)):
        for pid in achar():
            try:
                os.kill(pid, sinal)
            except OSError:
                pass
        fim = time.time() + tempo
        while time.time() < fim and achar():
            time.sleep(0.3)
    return achar()


def parar_tudo():
    # a missao morre na hora: com SIGINT ela tentaria dirigir ate o FINISH
    parar('missao', forca=True)
    n = len(processos_robo())
    for nome in ('local', 'garra', 'nav', 'rviz'):
        parar(nome)
    sobrou = matar(processos_robo)
    # TERMINAIS_PASTA (28/11): fecha os terminais abertos pelos scripts desta pasta (ficam esperando Enter)
    subprocess.run(['pkill', '-HUP', '-f', D + '/(rodar_missao|garra|ABRIR_TUDO|subir_[a-z_]*)\\.sh'])
    for nome in ('local', 'garra', 'nav', 'rviz'):
        if vivo(ler_estado().get(nome, {}).get('pgid')):
            parar(nome, forca=True)
    if sobrou:
        return 'ATENCAO: nao morreram os PIDs %s' % sobrou
    return 'TUDO PARADO (%d processo(s) encerrados). Pode iniciar de novo.' % n


def tarefas():
    return sorted(glob.glob(D + '/*.yaml') + glob.glob(D + '/*.yml'), key=os.path.getmtime)


def tarefa():
    # MODO_MISSAO: a escolhida na tela; sem escolha, o .yaml mais novo. Escolhida que sumiu = nenhuma.
    t = tarefas()
    escolhida = ler_estado().get('tarefa_escolhida')
    if escolhida:
        return next((x for x in t if os.path.basename(x) == escolhida), None)
    return t[-1] if t else None


_plano = {}


def plano(t):
    if not t:
        return 'Sem tarefa: escolha um .yaml de %s' % D
    areas = H + '/mapas/service_areas.yaml'
    k = (t, os.path.getmtime(t), os.path.getmtime(areas) if os.path.exists(areas) else 0)
    if k not in _plano:
        r = subprocess.run(['bash', '-c', ROS + 'python3 %s "%s" --so-plano' % (MISSAO, t)],
                           capture_output=True, text=True, timeout=30)
        _plano[k] = (r.stdout + r.stderr).strip()
    return _plano[k]


def pronto_nav(pasta):
    if not pasta:
        return False
    try:   # PRONTO_INICIO: as mensagens de subida ficam no comeco do log
        with open(pasta + '/nav2.log', 'rb') as arq:
            n = arq.read(400000).decode('utf-8', 'replace')
    except OSError:
        return False
    return 'Managed nodes are active' in n and 'Alinhador pronto' in n


def pronto_garra(pasta):
    return bool(pasta) and 'GARRA PRONTA' in ler(pasta + '/saida.log') and bool(pgrep('alcance_cubo'))


def pronta_camera():   # CAMERA_AUTO
    return bool(pgrep('lib/garra_coleta/[c]amera_cubo'))


def pasta_garra_interna(pasta):
    """garra.sh grava os logs dos nos em ~/logs/garra_treino_<hora> (criada logo depois do inicio)."""
    if not pasta:
        return None
    m = re.search(r'garra_treino_\d+_\d+', ler(pasta + '/saida.log', 20000))
    if m:
        return H + '/logs/' + m.group(0)
    c = [p for p in glob.glob(H + '/logs/garra_treino_*') if os.path.getmtime(p) >= os.path.getmtime(pasta) - 5]
    return max(c, key=os.path.getmtime) if c else None


def erros(e):
    logs = []
    for nome in ('nav', 'garra', 'missao'):
        p = e.get(nome, {}).get('pasta')
        if p:
            logs += glob.glob(p + '/*.log')
    gi = pasta_garra_interna(e.get('garra', {}).get('pasta'))
    if gi:
        logs += glob.glob(gi + '/*.log')
    out = []
    for f in logs:
        mt = os.path.getmtime(f)
        for ln in ler(f, 200000).splitlines()[-3000:]:
            if ERRO_RE.search(ln) and not RUIDO_RE.search(ln):
                out.append((mt, os.path.basename(os.path.dirname(f)).split('_')[0] + '/' + os.path.basename(f),
                            re.sub(r'\x1b\[[0-9;]*m', '', ln)[:220]))
    vistos, res = set(), []
    for mt, f, ln in reversed(out):   # sem repetir a mesma mensagem
        chave = (f, re.sub(r'[\d.]+', '#', ln))
        if chave not in vistos:
            vistos.add(chave)
            res.append({'arq': f, 'txt': ln})
    return res[:40]


def eventos(e):
    p = e.get('missao', {}).get('pasta')
    ev = []
    for ln in ler(p + '/eventos.jsonl').splitlines() if p else []:
        try:
            ev.append(json.loads(ln))
        except ValueError:
            pass
    return ev


def estado_json():
    e = ler_estado()
    comp = {}
    for nome in ('nav', 'garra', 'missao', 'rviz'):
        x = e.get(nome, {})
        comp[nome] = {'vivo': vivo(x.get('pgid')), 'pasta': x.get('pasta'), 'inicio': x.get('inicio')}
    comp['nav']['pronto'] = pronto_nav(comp['nav']['pasta']) if comp['nav']['vivo'] else bool(pgrep('bt_navigator'))
    comp['garra']['pronto'] = pronto_garra(comp['garra']['pasta']) if comp['garra']['vivo'] else \
        bool(pgrep('alcance_cubo') and pgrep('move_group'))
    comp['camera'] = {'pronto': pronta_camera()}   # CAMERA_AUTO
    # MAPA_RODANDO: mapa com que o Nav2 vivo subiu (a escolha so vale na proxima subida)
    m = re.search(r'>>> mapa (\S+)', ler((comp['nav']['pasta'] or '/x') + '/saida.log')) if comp['nav']['vivo'] else None
    comp['nav']['mapa'] = os.path.basename(m.group(1)) if m else None
    procs = [{'nome': n, 'grupo': g, 'ok': bool(pgrep(p))} for n, p, g in PROCESSOS]
    base_porta = ''
    try:
        base_porta = next(ln.split()[1] for ln in open(H + '/robo_jazzy_ws/src/robo_hardware/config/hardware.yaml')
                          if ln.strip().startswith('serial_port:'))
    except (OSError, StopIteration, IndexError):
        pass
    portas = [{'nome': 'Base (Mega)', 'ok': bool(base_porta) and os.path.exists(base_porta)},
              {'nome': 'Garra (Mega)', 'ok': os.path.exists(GARRA_PORTA)}]
    saida_missao = ler((comp['missao']['pasta'] or '/x') + '/saida.log', 30000).splitlines()[-60:]
    loc = e.get('local', {})
    if loc.get('inicio', 0) > e.get('missao', {}).get('inicio', 0):   # mostra a saida do localizador
        saida_missao = ler((loc.get('pasta') or '/x') + '/saida.log', 30000).splitlines()[-60:]
    t = tarefa()
    return {'comp': comp, 'procs': procs, 'portas': portas, 'tarefa': os.path.basename(t) if t else None,
            'plano': plano(t), 'eventos': eventos(e), 'erros': erros(e), 'saida_missao': saida_missao,
            'tarefas': [os.path.basename(x) for x in reversed(tarefas())],   # MODO_MISSAO
            'escolhida': e.get('tarefa_escolhida', ''), 'modo': e.get('missao', {}).get('modo'),
            'slots': slots_ocupados(), 'caixa': e.get('caixa', 2), 'mapa': MAPA_OFICIAL, 'agora': time.time()}


def varredura_problema():
    """COR_E_ENTREGA: '' se a pegada por varredura pode rodar."""
    import urllib.request
    try:
        s = json.load(urllib.request.urlopen('http://localhost:8092/estado', timeout=4))
        c = s['cfg']
        if s.get('simulado') or s.get('sem_garra'):
            return s.get('sem_garra') or 'varredura em modo simulado'
        ys = yaml_slots()
        if not any(o is None and c['plat_min'] - 0.005 <= ys[i] <= c['plat_max'] + 0.005
                   for i, o in enumerate(c['ocupados'])):
            return 'sem slot livre ao alcance: na tela :8092 esvazie os slots (ou calibre o lado)'
    except Exception as ex:   # noqa: BLE001
        return 'tela da varredura (:8092) fora do ar: %s' % type(ex).__name__
    return ''


def yaml_slots():
    import yaml
    d = yaml.safe_load(open(H + '/robo_work_teste/garra/garra_coleta/config/slots.yaml'))
    return {i: s.get('y_plataforma') or 0.0 for i, s in d['slots'].items()}


ARQ_VARREDURA = H + '/robo_work_teste/garra/garra_coleta/config/varredura.yaml'   # ESVAZIAR_SLOTS


def slots_ocupados():
    import yaml
    try:
        return [o is not None for o in yaml.safe_load(open(ARQ_VARREDURA))['ocupados']]
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError):
        return []


def esvaziar_slots():
    import urllib.error
    import urllib.request
    import yaml
    try:
        r = urllib.request.urlopen(urllib.request.Request('http://localhost:8092/esvaziar', data=b'{}',
                                   headers={'Content-Type': 'application/json'}), timeout=5)
        m = json.load(r)['msg']
        return 'slots esvaziados' if m == 'ok' else 'NAO esvaziei: %s' % m
    except urllib.error.URLError as ex:
        if not isinstance(ex.reason, ConnectionRefusedError):
            return 'NAO esvaziei: tela da varredura nao respondeu (%s)' % ex.reason
    d = yaml.safe_load(open(ARQ_VARREDURA))
    d['ocupados'] = [None, None, None]
    with open(ARQ_VARREDURA + '.tmp', 'w') as f:
        f.write('# varredura (gravado pelo painel)\n')
        yaml.safe_dump(d, f, sort_keys=False)
    os.replace(ARQ_VARREDURA + '.tmp', ARQ_VARREDURA)
    return 'slots esvaziados (tela da varredura fechada)'


def acao(nome, q):
    with trava:
        e = ler_estado()
        if nome == 'mapa':
            return 'mapa travado na arena oficial (%s)' % MAPA_OFICIAL
        if nome == 'tarefa':   # MODO_MISSAO
            if vivo(e.get('missao', {}).get('pgid')):
                return 'missao rodando: troque depois que ela terminar'
            v = q.get('v', [''])[0]
            if v and v not in [os.path.basename(x) for x in tarefas()]:
                return 'arquivo nao encontrado: %s' % v
            e['tarefa_escolhida'] = v
            gravar_estado(e)
            return 'missao: %s' % (v or 'automatico (arquivo mais novo)')
        if nome == 'esvaziar_slots':
            if vivo(e.get('missao', {}).get('pgid')):
                return 'missao rodando: nao mexo nos slots'
            return esvaziar_slots()
        if nome == 'caixa':
            e['caixa'] = int(q.get('v', ['2'])[0])
            gravar_estado(e)
            return 'caixa START = %d' % e['caixa']
        caixa = e.get('caixa', 2)
        nav = 'bash %s/subir_nav.sh %d {PASTA} %s/mapas/%s' % (D, caixa, H, MAPA_OFICIAL)
        garra = 'bash %s/garra.sh' % D
        if not os.path.exists(GARRA_PORTA):   # CAMERA_AUTO: sem braco, so a camera
            garra = 'bash %s/camera.sh' % D
        if nome == 'iniciar':
            r = [subir('nav', nav)]
            threading.Thread(target=lambda: (time.sleep(3), subir('garra', garra)), daemon=True).start()
            return r[0] + ' | garra em 3 s'
        if nome == 'nav':
            r = subir('nav', nav)
            if not pronta_camera():   # CAMERA_AUTO
                r += ' | ' + subir('garra', garra)
            return r
        if nome == 'garra':
            return subir('garra', garra)
        if nome == 'rviz':
            return subir('rviz', 'bash %s' % RVIZ)
        if nome == 'parar_garra':
            return parar_garra()
        if nome in ('parar_nav', 'parar_rviz'):
            return parar(nome[6:])
        if nome == 'reiniciar_garra':
            parar_garra()
            threading.Thread(target=lambda: (time.sleep(8), subir('garra', garra)), daemon=True).start()
            return 'garra: parando e subindo de novo em 8 s'
        if nome == 'missao':
            s = estado_json()
            forcar = q.get('forcar', ['0'])[0] == '1'
            olho = 'garra' if q.get('garra', ['0'])[0] == '1' else 'camera'   # CAMERA_AUTO
            if not forcar and not (s['comp']['nav']['pronto'] and (s['comp'][olho]['pronto'] or s['comp']['garra']['pronto'])):
                return 'NAV e GARRA ainda nao estao prontos (use "rodar mesmo assim" se quiser)'
            t = 'teste' if q.get('bancada', ['0'])[0] == '1' else tarefa()
            if not t:
                return 'sem .yaml da tarefa'
            extra = ' --simular-falha-garra' if q.get('teste', ['0'])[0] == '1' else ''
            cubo = q.get('cubo', [''])[0]   # CUBO_BANCADA (27/11)
            if t == 'teste' and cubo.isdigit():
                extra += ' --teste-cubo %d' % int(cubo)
            com_garra = q.get('garra', ['0'])[0] == '1'   # MODO_MISSAO: sem isso, so reconhece (como antes)
            if q.get('conferir', ['0'])[0] == '1':
                if q.get('t', [''])[0] != os.path.basename(t):
                    return 'NAO INICIEI: a tarefa mudou (%s). Confira a tela e clique de novo' % os.path.basename(t)
                p = plano(t)
                if '!!!' in p or 'Traceback' in p or 'FINISH' not in p:
                    _plano.clear()
                    return 'NAO INICIEI: plano com problema: %s' % (p.splitlines() or ['vazio'])[-1]
            if com_garra and varredura_problema():
                return 'NAO INICIEI: %s' % varredura_problema()
            r = subir('missao', ROS + 'python3 %s "%s" %s--eventos {PASTA}/eventos.jsonl%s'
                      % (MISSAO, t, '--garra varredura ' if com_garra else '--sem-manipulacao ', extra))
            if 'iniciado' in r:
                e = ler_estado()
                e['missao']['modo'] = 'com garra' if com_garra else 'so reconhecimento'
                e['missao']['tarefa'] = os.path.basename(t)
                gravar_estado(e)
            return r
        if nome in ('localizar', 'encaixar'):   # LOCALIZAR (27/11)
            if vivo(e.get('missao', {}).get('pgid')):
                return 'missao rodando: ela ja confere a posicao sozinha'
            op = '--forcar --girar' if nome == 'localizar' else '--forcar --perto'
            return subir('local', ROS + 'python3 %s %s' % (MISSAO.replace('missao_tarefa_garra.py', 'localizar.py'), op))
        if nome == 'encerrar_missao':
            return parar('missao') + ' (vai ao FINISH)'
        if nome == 'abortar_missao':
            return parar('missao', forca=True) + ' (robo termina o goal atual)'
        if nome == 'parar_tudo':
            return parar_tudo()
    return 'acao desconhecida: %s' % nome


PAGINA = open(os.path.join(D, 'painel_robo.html'), encoding='utf-8').read() if os.path.exists(
    os.path.join(D, 'painel_robo.html')) else '<h1>falta painel_robo.html</h1>'


class H_(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def enviar(self, corpo, tipo='application/json'):
        b = corpo.encode('utf-8')
        self.send_response(200)
        self.send_header('Content-Type', tipo + '; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == '/estado':
            return self.enviar(json.dumps(estado_json()))
        return self.enviar(PAGINA, 'text/html')

    def do_POST(self):
        u = urlparse(self.path)
        if u.path.startswith('/acao/'):
            try:
                msg = acao(u.path[6:], parse_qs(u.query))
            except Exception as ex:   # noqa: BLE001
                msg = 'erro: %s' % ex
            return self.enviar(json.dumps({'msg': msg}))
        self.send_response(404)
        self.end_headers()


if __name__ == '__main__':
    porta = int(sys.argv[1]) if len(sys.argv) > 1 else PORTA_WEB
    servidor = ThreadingHTTPServer(('127.0.0.1', porta), H_)   # porta ocupada falha antes de mexer no estado
    gravar_estado(dict(ler_estado(), mapa=MAPA_OFICIAL, caixa=CAIXA_PADRAO))   # PAINEL_OFICIAL
    print('Painel do robo em http://localhost:%d' % porta, flush=True)
    servidor.serve_forever()
