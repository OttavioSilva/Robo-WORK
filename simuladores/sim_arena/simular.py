#!/usr/bin/env python3
"""SIM_ARENA (24/11): missoes inteiras na arena manual, com a pilha de navegacao ATUAL.

Pilha por cenario (ROS_DOMAIN_ID=77, so localhost, GZ_PARTITION=bancada; nao fala com o robo):
  Gazebo (paredes + mesas da planta cotada, obstaculos 5x5x40) <-> ros_gz_bridge
  ponte_sim.py (motor + Delta-2D + IMU; SEM localizacao ideal)
  command_imu_odometry REAL
  localizacao_amcl.launch.py REAL (map_server com o arena.yaml manual + AMCL)
  navigation.launch.py REAL (Nav2 + filtro + destravar + alinhador + suavizador, NAV_TUDO)
As areas sao pedidas pelo /ir_para_area, como o executor_prova. Tudo medido pela pose real do Gazebo.

Uso:
  python3 simular.py                 # todos os cenarios
  python3 simular.py --so s01_oeste_sul s05_diagonais --sem-gui
"""
import argparse
import datetime
import filecmp
import json
import math
import os
import subprocess
import sys
import threading
import time

import shutil
import yaml

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.expanduser('~/sim_encosto'))
sys.path.insert(0, AQUI)
import bancada as B  # noqa: E402  (ENV com ROS_DOMAIN_ID=77, Processos, gz_set_pose, geometria)
import mundo_arena  # noqa: E402

assert B.ENV['ROS_DOMAIN_ID'] != '0', 'domain do robo: recusado'
import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from geometry_msgs.msg import PoseWithCovarianceStamped  # noqa: E402

MANUAL = os.path.expanduser('~/mapas/arena_manual')
MAPA = MANUAL + '/arena.yaml'
PREF = 'arena_manual_'   # ARENA_FUSION
LOC = B.LOC
TIMEOUT_TRECHO = 240.0
STARTS = {'cima': (0.30, 5.391, 0.0), 'baixo': (0.30, 4.137, 0.0)}
PONTOS_ROBO = os.path.expanduser('~/mapas/pontos.yaml')


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class NoSim(Node):
    def __init__(self):
        super().__init__('sim_arena')
        self.verdade = None
        self.amcl = None
        self.resultados = []
        self.trilha = None
        self.erros_loc = []
        self.pub = self.create_publisher(String, '/ir_para_area', 10)
        self.create_subscription(Odometry, '/sim/verdade', self.ao_verdade, 50)
        self.create_subscription(String, '/ir_para_area/resultado', lambda m: self.resultados.append(
            (time.monotonic(), m.data)), 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.ao_amcl, 10)

    def ao_verdade(self, m):
        p = m.pose.pose
        self.verdade = (p.position.x, p.position.y, yaw_q(p.orientation))
        if self.trilha is not None:
            self.trilha.append((time.monotonic(), self.verdade))

    def ao_amcl(self, m):
        p = m.pose.pose
        self.amcl = (p.position.x, p.position.y, yaw_q(p.orientation))
        if self.verdade is not None and self.trilha is not None:
            v = self.verdade
            self.erros_loc.append((math.hypot(v[0] - self.amcl[0], v[1] - self.amcl[1]),
                                   abs(math.atan2(math.sin(v[2] - self.amcl[2]), math.cos(v[2] - self.amcl[2])))))


def nav_ativo():
    r = subprocess.run(['ros2', 'lifecycle', 'get', '/bt_navigator'], env=B.ENV, capture_output=True, text=True)
    return r.stdout.startswith('active')


def folga(pose, polys):
    fp = B.footprint(pose)
    return min(B.dist_poligonos(fp, P) for P in polys)


def contar(texto, *chaves):
    return sum(texto.count(k) for k in chaves)


def rodar(c, pasta, pr, no, pontos, areas, start):
    nome = c['nome']
    if c.get('start'):
        start = STARTS[c['start']]
        p = dict(x=start[0], y=start[1], yaw=start[2])
        pontos = dict(START=p, FINISH=dict(p))
        with open(PONTOS_ROBO, 'w') as f:   # o alinhador le o FINISH daqui; restaurado no fim
            yaml.safe_dump(dict(pontos=pontos), f)
    if c.get('inicio'):   # TESTE_FINISH (25/11): robo nasce em [x, y, yaw_graus]; FINISH continua o do pontos.yaml
        start = (float(c['inicio'][0]), float(c['inicio'][1]), math.radians(float(c['inicio'][2])))
    print('\n=== %s: %s ===' % (nome, c.get('descricao', '')), flush=True)
    pr.parar(['executor', 'nav', 'amcl', 'odom', 'ponte'])
    B.gz_parar_robo()
    obst = c.get('obstaculos') or []
    obst_polys = []
    for i in range(3):
        if i < len(obst):
            B.gz_set_pose('obst_%d' % i, obst[i][0], obst[i][1], 0.20, 0.0)
            obst_polys.append(mundo_arena.retangulo(obst[i][0], obst[i][1], 0.0, 0.05, 0.05))
        else:
            B.gz_set_pose('obst_%d' % i, -20.0 - i, -20.0, 0.20, 0.0)
    # BARREIRAS (25/11): barreiras: [[x, y, yaw_graus, 'P'|'M'|'G'], ...]
    usadas = {}
    for x, y, yaw_g, tam in c.get('barreiras') or []:
        k = usadas.get(tam, 0)
        usadas[tam] = k + 1
        sx, sy = mundo_arena.BARREIRAS[tam]
        B.gz_set_pose('barreira_%s%d' % (tam, k), x, y, mundo_arena.H / 2, math.radians(yaw_g))
        obst_polys.append(mundo_arena.retangulo(x, y, math.radians(yaw_g), sx, sy))
    for j, tam in enumerate(sorted(mundo_arena.BARREIRAS)):
        for k in range(usadas.get(tam, 0), mundo_arena.N_BARREIRA):
            B.gz_set_pose('barreira_%s%d' % (tam, k), -15.0 + 3 * k, -15.0 - 3 * j, mundo_arena.H / 2, 0.0)
    if c.get('barreiras'):
        obst = obst + [list(b) for b in c['barreiras']]
    caixas = c.get('caixas') or []   # CAIXAS_30x16: [[x, y, yaw_graus]]
    for i in range(mundo_arena.N_CAIXA):
        if i < len(caixas):
            x, y, g_ = caixas[i]
            B.gz_set_pose('caixa_%d' % i, x, y, 0.20, math.radians(g_))
            obst_polys.append(mundo_arena.retangulo(x, y, math.radians(g_), *mundo_arena.CAIXA))
        else:
            B.gz_set_pose('caixa_%d' % i, -20.0 - 2 * i, -16.0, 0.20, 0.0)
    obst = obst + [list(b) for b in caixas]
    B.gz_set_pose('robo', start[0], start[1], 0.01, start[2])
    time.sleep(0.5)
    B.gz_parar_robo()
    pr.subir('ponte', ['python3', os.path.join(AQUI, 'ponte_sim.py'), '--ros-args',
                       '-p', 'localizacao_ideal:=false']
            + (['-p', 'modelo_arquivo:=' + os.path.join(AQUI, 'modelo_m2m2.json')]
               if os.environ.get('SIM_LIDAR') == 'm2m2' else
               ['-p', 'modelo_arquivo:=' + os.path.join(AQUI, 'modelo_delta_real.json')] if os.environ.get('SIM_LIDAR') == 'delta_real' else []), log=nome + '_ponte')   # SIM_M2M2
    pr.subir('odom', ['ros2', 'run', 'robo_localization', 'command_imu_odometry_node', '--ros-args',
                      '--params-file', LOC], log=nome + '_odom')
    pr.subir('amcl', ['ros2', 'launch', 'robo_navigation', 'localizacao_amcl.launch.py', 'mapa:=' + MAPA,
                      'x:=%s' % start[0], 'y:=%s' % start[1], 'yaw:=%s' % start[2]]
                      + (['params:=' + os.path.expanduser('~/robo_jazzy_ws/ferramentas/subida_unica/amcl_fusion_delta.yaml'), 'recuperar:=false']
                         if os.environ.get('SIM_LIDAR') == 'delta_real' else [])
                      + ['reloc_mesas:=' + os.environ.get('SIM_RELOC', 'true')], log=nome + '_amcl')   # DELTA_REAL / RELOC_MESAS
    time.sleep(6)
    pr.subir('nav', ['ros2', 'launch', 'robo_navigation', 'navigation.launch.py', 'nav2_principal:=false',
                     'use_sim_time:=false', 'autostart:=true'], log=nome + '_nav')
    reg = dict(cenario=nome, descricao=c.get('descricao', ''), rota=c.get('rota', []), obstaculos=obst, trechos=[])
    if not B.esperar(nav_ativo, 120, 2.0):
        reg['falha'] = 'Nav2 nao ficou ativo (veja %s_nav.log)' % nome
        print('  !!! ' + reg['falha'], flush=True)
        return reg
    time.sleep(4)
    paredes_mesas = mundo_arena.poligonos()
    if c.get('tarefa'):
        return rodar_executor(c, pasta, pr, no, reg, paredes_mesas, obst_polys, pontos)
    t_total = time.monotonic()
    for area in c['rota']:
        no.resultados.clear()
        no.trilha, no.erros_loc = [], []
        t0 = time.monotonic()
        no.pub.publish(String(data=area))
        print('  -> %s ...' % area, end='', flush=True)
        ok = B.esperar(lambda: any(r.split()[0] == area for _, r in no.resultados), TIMEOUT_TRECHO, 0.2)
        time.sleep(1.0)
        trilha, no.trilha = no.trilha, None
        amostras = [p for _, p in trilha[::5]] + [no.verdade]
        fs = [(folga(p, paredes_mesas), p) for p in amostras]
        d_cena = min(f for f, _ in fs)
        _fm = min(range(len(fs)), key=lambda i: fs[i][0])   # ONDE_FOLGA (27/11): onde foi a folga minima
        onde_folga = dict(x=round(fs[_fm][1][0], 2), y=round(fs[_fm][1][1], 2), yaw=round(math.degrees(fs[_fm][1][2])),
                          frac=round(_fm / max(1, len(fs) - 1), 2))
        d_obst = min([B.dist_poligonos(B.footprint(p), P) for p in amostras for P in obst_polys] or [9.0])
        toques = [dict(area=area, t_s=round(i * 0.1, 1), x=round(p[0], 2), y=round(p[1], 2),
                       yaw=round(math.degrees(p[2])), folga_cm=round(f * 100, 1))
                  for i, (f, p) in enumerate(fs) if f <= 0.02]
        with open(os.path.join(pasta, nome + '_toques.jsonl'), 'a') as ft:
            for tq in toques:
                ft.write(json.dumps(tq) + '\n')
        disse = next((r for _, r in no.resultados if r.split()[0] == area), None)
        alvo = (pontos.get(area) or (areas.get(area) or {}).get('aproximacao'))
        v = no.verdade
        erro_pos = math.hypot(v[0] - alvo['x'], v[1] - alvo['y'])
        erro_yaw = math.degrees(abs(math.atan2(math.sin(v[2] - alvo['yaw']), math.cos(v[2] - alvo['yaw']))))
        perto = [min(B.dist_poligonos(B.footprint(p), P) for P in obst_polys) < 0.5 for p in amostras] \
            if obst_polys else []
        visitas = sum(1 for a_, b_ in zip([False] + perto, perto) if b_ and not a_)
        dist = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(amostras, amostras[1:]))
        loc = max(no.erros_loc, default=(float('nan'), float('nan')))
        sucesso = bool(disse) and 'SUCESSO' in disse.upper()
        colisao = d_cena <= 0.005 or d_obst <= 0.005
        t = dict(area=area, disse=disse or 'SEM RESPOSTA (timeout %d s)' % TIMEOUT_TRECHO, sucesso=sucesso,
                 colisao=colisao, visitas_obst=visitas, tempo_s=round(time.monotonic() - t0, 1), percurso_m=round(dist, 2),
                 folga_min_cena_cm=round(d_cena * 100, 1), folga_min_obst_cm=round(d_obst * 100, 1),
                 erro_final_cm=round(erro_pos * 100, 1), erro_final_graus=round(erro_yaw, 1),
                 erro_amcl_max_cm=round(loc[0] * 100, 1) if no.erros_loc else None, onde_folga=onde_folga)
        reg['trechos'].append(t)
        print(' %s | %.0f s | %.1f m | visitas obst %d | folga min %.1f cm%s | erro final %.0f cm / %.0f g' % (
            'OK' if sucesso and not colisao else ('COLISAO' if colisao else 'FALHOU'), t['tempo_s'],
            t['percurso_m'], t['visitas_obst'], t['folga_min_cena_cm'], (' | obst %.1f cm' % t['folga_min_obst_cm']) if obst else '',
            t['erro_final_cm'], t['erro_final_graus']), flush=True)
        if not ok:
            break
    log_nav = open(os.path.join(pasta, nome + '_nav.log'), errors='replace').read()
    reg.update(tempo_total_s=round(time.monotonic() - t_total, 1),
               destravar=contar(log_nav, 'DESTRAVAR', 'destravar: '),
               anti_ciscado=contar(log_nav, 'ANTI_CISCADO'),
               recuperacoes=contar(log_nav, 'smart_spin', 'Running spin', 'ClearEntireCostmap'),
               aborts=contar(log_nav, 'aborted', 'Goal failed'),
               passagem_impossivel=contar(log_nav, 'PASSAGEM_IMPOSSIVEL'),
               reinsistir=contar(log_nav, 'REINSIST'),
               memoria_barreira=contar(log_nav, 'MEMORIA_BARREIRA'))
    reg['ok'] = all(t['sucesso'] and not t['colisao'] for t in reg['trechos']) and \
        len(reg['trechos']) == len(c['rota'])
    return reg


def rodar_executor(c, pasta, pr, no, reg, paredes_mesas, obst_polys, pontos):
    """MODO_PROVA: roda o executor_prova real com a tarefa do cenario; mede a corrida inteira."""
    nome = c['nome']
    arq = os.path.join(pasta, nome + '_tarefa.yaml')
    yaml.safe_dump(c['tarefa'], open(arq, 'w'))
    no.trilha, no.erros_loc = [], []
    t0 = time.monotonic()
    pr.subir('executor', ['python3', B.SCRIPTS + '/executor_prova.py', arq, '--modo-prova',
                          '--tempo-prova', str(c.get('tempo_prova', 20)), '--manipulacao', '2'],
             log=nome + '_executor')
    limite = 60 * c.get('tempo_prova', 20) + 90
    B.esperar(lambda: not pr.vivo('executor'), limite, 1.0)
    vivo = pr.vivo('executor')
    pr.parar(['executor'])
    trilha, no.trilha = no.trilha, None
    amostras = [p for _, p in trilha[::5]] + [no.verdade]
    folgas = [(folga(p, paredes_mesas), p) for p in amostras]
    d_cena = min(f for f, _ in folgas)
    d_obst = min([B.dist_poligonos(B.footprint(p), P) for p in amostras for P in obst_polys] or [9.0])
    toques = [dict(t_s=round(i * 5 / 50.0, 1), x=round(p[0], 2), y=round(p[1], 2), yaw=round(math.degrees(p[2])),
                   folga_cm=round(fo * 100, 1)) for i, (fo, p) in enumerate(folgas) if fo <= 0.02]
    json.dump(toques, open(os.path.join(pasta, nome + '_toques.json'), 'w'), indent=1)
    reg['toques'] = toques[:1] + toques[-1:] if toques else []
    f = pontos['FINISH']
    v = no.verdade
    log = open(os.path.join(pasta, nome + '_executor.log'), errors='replace').read()
    reg['trechos'].append(dict(
        area='MISSAO', disse=('executor ainda rodando no limite' if vivo else 'executor terminou'),
        sucesso=not vivo, colisao=d_cena <= 0.005 or d_obst <= 0.005, tempo_s=round(time.monotonic() - t0, 1),
        percurso_m=round(sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(amostras, amostras[1:])), 2),
        folga_min_cena_cm=round(d_cena * 100, 1), folga_min_obst_cm=round(d_obst * 100, 1),
        erro_final_cm=round(math.hypot(v[0] - f['x'], v[1] - f['y']) * 100, 1), erro_final_graus=0.0,
        erro_amcl_max_cm=round(max(e[0] for e in no.erros_loc) * 100, 1) if no.erros_loc else None))
    reg['executor'] = dict(sucessos=log.count(': SUCESSO'), adiadas=log.count(' ADIADA'),
                           niveis=[l.split('PILOTO: ')[1][:90] for l in log.splitlines() if 'PILOTO: ' in l],
                           sem_tempo=log.count('sem tempo para'))
    reg['ok'] = not vivo and not reg['trechos'][0]['colisao'] and reg['trechos'][0]['erro_final_cm'] < 30
    t = reg['trechos'][0]
    print('  -> MISSAO %s | %.0f s | folga min %.1f cm | obst %.1f cm | FINISH a %.0f cm | sucessos %d adiadas %d' % (
        'OK' if reg['ok'] else 'PROBLEMA', t['tempo_s'], t['folga_min_cena_cm'], t['folga_min_obst_cm'],
        t['erro_final_cm'], reg['executor']['sucessos'], reg['executor']['adiadas']), flush=True)
    return reg


def relatorio(pasta, regs):
    L = ['# Simulacao da arena manual - %s' % datetime.datetime.now().strftime('%d/%m/%Y %H:%M'), '',
         'Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.',
         'Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.', '',
         '| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |',
         '|---|---|---|---|---|---|---|---|---|---|']
    for r in regs:
        primeiro = True
        for t in r['trechos'] or [{}]:
            cab = ('| %s | %s | %s s ' % (r['cenario'], 'OK' if r.get('ok') else 'PROBLEMA', r.get('tempo_total_s', '-'))
                   if primeiro else '| | | ')
            primeiro = False
            if not t:
                L.append(cab + '| - | %s | | | | | |' % r.get('falha', '-'))
                continue
            L.append(cab + '| %s | %s | %s s | %s cm | %s | %s cm / %s g | %s |' % (
                t['area'], t['disse'].replace('|', '/')[:60], t['tempo_s'], t['folga_min_cena_cm'],
                ('%s cm' % t['folga_min_obst_cm']) if r['obstaculos'] else '-', t['erro_final_cm'],
                t['erro_final_graus'], ('%s cm' % t['erro_amcl_max_cm']) if t['erro_amcl_max_cm'] is not None else '-'))
    L += ['', '| cenario | trecho | percurso | visitas obst (<0,5 m) |', '|---|---|---|---|']
    for r in regs:
        for t in r['trechos']:
            L.append('| %s | %s | %s m | %s |' % (r['cenario'], t['area'], t.get('percurso_m', '-'), t.get('visitas_obst', '-')))
    L += ['', '| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |',
          '|---|---|---|---|---|---|---|---|']
    for r in regs:
        L.append('| %s | %s | %s | %s | %s | %s | %s | %s |' % (
            r['cenario'], r.get('destravar', '-'), r.get('anti_ciscado', '-'), r.get('recuperacoes', '-'),
            r.get('aborts', '-'), r.get('passagem_impossivel', '-'), r.get('reinsistir', '-'), r.get('memoria_barreira', '-')))
    open(os.path.join(pasta, 'relatorio.md'), 'w').write('\n'.join(L) + '\n')
    json.dump(regs, open(os.path.join(pasta, 'resultados.json'), 'w'), indent=1, ensure_ascii=False)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--so', nargs='*')
    ap.add_argument('--sem-gui', action='store_true')
    ap.add_argument('--janela', action='store_true')   # CAIXAS_30x16: janela como cliente separado
    ap.add_argument('--cenarios', default=os.path.join(AQUI, 'cenarios.yaml'))
    ap.add_argument('--arena', choices=('manual', 'fusion'), default='manual')   # ARENA_FUSION (25/11)
    ap.add_argument('--lidar', choices=('m2m2', 'delta', 'delta_real'), default='m2m2')   # SIM_M2M2 (25/11): LiDAR atual do robo
    a = ap.parse_args()
    os.environ['SIM_LIDAR'] = a.lidar   # SIM_M2M2
    import importlib
    importlib.reload(sys.modules['mundo'])   # SIM_M2M2: bancada importou o mundo antes do --lidar
    global MANUAL, MAPA, PREF
    if a.arena == 'fusion':   # ARENA_FUSION: mapa, areas e pontos da arena de teste; ~/mapas restaurado no fim
        os.environ['SIM_ARENA'] = 'fusion'
        importlib.reload(mundo_arena)
        MANUAL = os.path.expanduser('~/mapas/arena_fusion')
        MAPA, PREF = MANUAL + '/arena.yaml', 'arena_fusion_'
    copias = {}
    if a.arena == 'fusion':
        for nome in ('service_areas.yaml', 'pontos.yaml'):
            dst = os.path.expanduser('~/mapas/' + nome)
            copias[dst] = open(dst).read()
    import fcntl
    trava = open(os.path.expanduser('~/sim_encosto/.bancada.lock'), 'w')
    try:
        fcntl.flock(trava, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        sys.exit('Outra bancada ja esta rodando.')
    sobras = subprocess.run(['pgrep', '-f', 'command_imu_odometry_node|vigia_localizacao|ponte_sim.py|/sim/scan@'],
                            capture_output=True).stdout.split()   # SOBRAS_77 (25/11): no velho contamina o AMCL
    sobras = [q for q in sobras if b'bash' not in open('/proc/%s/cmdline' % q.decode(), 'rb').read()[:40]] \
        if sobras else []
    def _dominio(q):   # SOBRAS_DOMINIO (26/11): so conta no velho do dominio da bancada (77), nao o robo (0)
        try:
            env = open('/proc/%s/environ' % q.decode(), 'rb').read().split(b'\0')
        except OSError:
            return None
        return next((e.split(b'=', 1)[1].decode() for e in env if e.startswith(b'ROS_DOMAIN_ID=')), None)
    sobras = [q for q in sobras if _dominio(q) == B.ENV['ROS_DOMAIN_ID']]
    if sobras:
        sys.exit('Nos de uma simulacao anterior ainda vivos (PIDs %s): mate-os antes.' % b' '.join(sobras).decode())
    robo = subprocess.run(['pgrep', '-f', 'hardware_bridge_node'], capture_output=True).stdout.strip()
    if robo:
        sys.exit('A ponte do robo real esta rodando: derrube a stack antes de simular.')
    for dst in copias:   # ARENA_FUSION: so depois das travas (robo real desligado)
        shutil.copy('%s/%s%s' % (MANUAL, PREF, os.path.basename(dst)), dst)
    for nome in ('service_areas.yaml', 'pontos.yaml'):
        if not filecmp.cmp(os.path.expanduser('~/mapas/' + nome), '%s/%s%s' % (MANUAL, PREF, nome), False):
            sys.exit('~/mapas/%s nao e o do mapa manual (o alinhador le esse arquivo).' % nome)
    pontos = yaml.safe_load(open(MANUAL + '/' + PREF + 'pontos.yaml'))['pontos']
    areas = yaml.safe_load(open(MANUAL + '/' + PREF + 'service_areas.yaml'))['service_areas']
    s = pontos['START']
    start = (s['x'], s['y'], s['yaw'])
    cen = [c for c in yaml.safe_load(open(a.cenarios))['cenarios']
           if not a.so or c['nome'] in a.so]
    pasta = os.path.join(AQUI, 'resultados', datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    os.makedirs(pasta)
    sdf = os.path.join(pasta, 'mundo.sdf')
    open(sdf, 'w').write(mundo_arena.mundo_sdf(start))
    pr = B.Processos(pasta)
    rclpy.init()
    no = NoSim()
    threading.Thread(target=rclpy.spin, args=(no,), daemon=True).start()
    regs = []
    pontos_orig = open(PONTOS_ROBO).read()
    try:
        pr.subir('gz', ['gz', 'sim', '-s', '-r', sdf] if a.sem_gui or a.janela else ['gz', 'sim', '-r', sdf])
        if a.janela:
            pr.subir('janela', ['gz', 'sim', '-g'])
        pr.subir('ponte_gz', ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                              '/sim/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                              '/sim/verdade@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                              '/sim/vel_real@geometry_msgs/msg/Twist]gz.msgs.Twist'])
        if not B.esperar(lambda: no.verdade is not None, 60):
            raise RuntimeError('Gazebo nao publicou /sim/verdade (veja gz.log)')
        for c in cen:
            regs.append(rodar(c, pasta, pr, no, pontos, areas, start))
            relatorio(pasta, regs)
    finally:
        open(PONTOS_ROBO, 'w').write(pontos_orig)
        for dst, txt in copias.items():   # ARENA_FUSION: volta o ~/mapas de antes
            open(dst, 'w').write(txt)
        pr.parar(['executor', 'nav', 'amcl', 'odom', 'ponte'])
        B.gz_parar_robo()
        pr.parar()
        no.destroy_node()
        rclpy.try_shutdown()
    relatorio(pasta, regs)
    print('\n' + open(os.path.join(pasta, 'relatorio.md')).read())
    print('Pasta: ' + pasta)


if __name__ == '__main__':
    main()
