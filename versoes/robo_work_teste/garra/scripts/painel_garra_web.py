#!/usr/bin/env python3
"""PAINEL_GARRA (26/11): controle web da garra inteira - juntas, pinca, plataforma Y, poses e sequencias.

Com o MoveIt rodando (garra_real.launch.py) e, para a plataforma, plataforma_y + camera_cubo:

    python3 scripts/painel_garra_web.py             # http://localhost:8091 (so nesta maquina)
    python3 scripts/painel_garra_web.py --publico   # aceita outros PCs da rede (cuidado na arena)
    De outro PC sem --publico:  ssh -L 8091:localhost:8091 <robo>  e abra http://localhost:8091

O que tem na pagina:
  - J1, J2, J3 (graus), pinca J4 (graus: ~60 aberta, ~90 fechada) e plataforma Y (m): mover, passo +/-,
    e "min = atual" / "max = atual" para gravar os limites de cada eixo (nada sai dos limites).
  - Poses com nome: grava juntas + pinca + plataforma atuais; "ir" vai ate ela.
  - Sequencias (uma acao por linha, como uma funcao do Arduino):
        pose NOME          plataforma (se a pose tiver) e depois as juntas; NAO mexe na pinca
        juntas G1 G2 G3    juntas em graus
        pinca abrir|fechar|GRAUS
        plat Y             plataforma Y (m, plano da garra em robo_base)
        esperar S
        seq NOME           roda outra sequencia
        pegar ID           pega pela camera o cubo da tag ID (alcance_cubo + pegar_cubo rodando)
        # comentario
  - Tudo fica em garra_coleta/config/painel_garra.yaml (backup .bak_painel_<data> a cada gravacao).

ROS (para o executor chamar depois): std_msgs/String com o nome em /garra/sequencia ->
resposta em /garra/sequencia/resultado: 'ok NOME' ou 'falhou NOME: motivo'.
As juntas passam pelo MoveIt (planejamento com checagem de colisao do modelo).
"""

import argparse
import json
import math
import os
import re
import shutil
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'garra_coleta'))
import rclpy  # noqa: E402
import yaml  # noqa: E402
from builtin_interfaces.msg import Duration  # noqa: E402
from control_msgs.action import FollowJointTrajectory, GripperCommand  # noqa: E402
from trajectory_msgs.msg import JointTrajectoryPoint  # noqa: E402
from geometry_msgs.msg import Point  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Float64, String  # noqa: E402

from garra_coleta.cliente_garra import JUNTAS, LIMITES, PRONTA, SUCESSO, ClienteGarra  # noqa: E402
from garra_coleta import treino_pegada  # noqa: E402

ARQ = Path(__file__).resolve().parent.parent / 'garra_coleta' / 'config' / 'painel_garra.yaml'
SLOTS = Path(__file__).resolve().parent.parent / 'garra_coleta' / 'config' / 'slots.yaml'
EIXOS = ['j1', 'j2', 'j3', 'pinca', 'plat']
DESLOCAMENTO_TAG = -0.0291
# SEM_COLISAO (26/11): com a checagem desligada, as juntas vao direto ao controlador, em linha reta nas
# juntas, a VEL_DIRETA_GRAUS_S * velocidade (0.15 -> 13,5 graus/s), so respeitando os limites do painel.
VEL_DIRETA_GRAUS_S = 90.0   # plataforma_y --deslocamento: plano da garra = y do tag + isto


def graus(v):
    return round(math.degrees(v), 2)


def padrao():
    """Config inicial: limites do URDF, pinca 60-90 graus, curso medido da plataforma (24/11)."""
    lim = {f'j{i + 1}': [graus(lo), graus(hi)] for i, (lo, hi) in enumerate(LIMITES)}
    lim['pinca'] = [60.0, 90.0]   # min = 'abrir', max = 'fechar' (= pegar_cubo.py)
    lim['plat'] = [-0.100, 0.092]
    poses = {'pronta': dict(juntas=[graus(v) for v in PRONTA], pinca=90.0, plat=None)}
    try:
        sl = (yaml.safe_load(SLOTS.read_text()) or {}).get('slots') or {}
        for n, s in sl.items():
            if s and s.get('juntas'):
                poses[f'slot_{n}'] = dict(juntas=[graus(v) for v in s['juntas']], pinca=90.0,
                                          plat=s.get('y_plataforma'))
    except (OSError, ValueError):
        pass
    seqs = {}
    for n in range(3):
        seqs[f'guardar_slot_{n}'] = (f'# cubo na pinca -> slot {n}\npose pronta\npose acima_slot_{n}\n'
                                     f'pose slot_{n}\npinca abrir\npose acima_slot_{n}\npose pronta\n')
        seqs[f'tirar_slot_{n}'] = (f'# slot {n} -> cubo na pinca\npose pronta\npinca abrir\npose acima_slot_{n}\n'
                                   f'pose slot_{n}\npinca fechar\npose acima_slot_{n}\npose pronta\n')
    for h in (5, 10, 15):
        seqs[f'entregar_mesa_{h}'] = (f'# cubo na pinca -> mesa de {h} cm\npose pronta\npose acima_mesa_{h}\n'
                                      f'pose mesa_{h}\npinca abrir\npose acima_mesa_{h}\npose pronta\n')
    return dict(limites=lim, poses=poses, sequencias=seqs, velocidade=0.15, passo=3.0, colisao=True)


def carregar():
    try:
        d = yaml.safe_load(ARQ.read_text()) or {}
    except OSError:
        d = {}
    base = padrao()
    for k in base:
        if k not in d:
            d[k] = base[k]
    for e in EIXOS:
        d['limites'].setdefault(e, base['limites'][e])
    return d


def gravar(d):
    if ARQ.exists():
        shutil.copy2(ARQ, f'{ARQ}.bak_painel_{time.strftime("%Y%m%d_%H%M%S")}')
    txt = '# PAINEL_GARRA: gerado pelo scripts/painel_garra_web.py (graus; plataforma em m)\n'
    txt += yaml.safe_dump(d, allow_unicode=True, sort_keys=False, default_flow_style=None)
    yaml.safe_load(txt)
    ARQ.write_text(txt)


def interpretar(texto):
    """Linhas da sequencia -> lista de (acao, args). Levanta ValueError com o numero da linha."""
    passos = []
    for n, linha in enumerate(texto.splitlines(), 1):
        linha = linha.split('#', 1)[0].strip()
        if not linha:
            continue
        p = linha.split()
        a = p[0].lower()
        try:
            if a in ('pose', 'seq') and len(p) == 2:
                passos.append((a, p[1]))
            elif a == 'juntas' and len(p) == 4:
                passos.append((a, [float(v) for v in p[1:]]))
            elif a == 'pinca' and len(p) == 2:
                passos.append((a, p[1].lower() if p[1].lower() in ('abrir', 'fechar') else float(p[1])))
            elif a == 'pegar' and len(p) == 2:
                passos.append((a, int(p[1])))
            elif a in ('plat', 'esperar') and len(p) == 2:
                passos.append((a, float(p[1])))
            else:
                raise ValueError
        except ValueError:
            raise ValueError(f'linha {n}: "{linha}" nao entendida')
    return passos


class Garra:
    def __init__(self, args):
        self.args = args
        self.c = ClienteGarra('painel_garra_web')
        self.c.aguardar()
        self.trava = threading.RLock()
        self.cfg = carregar()
        self.dedos = ActionClient(self.c, GripperCommand, '/garra_dedos_controller/gripper_cmd')
        self.traj = ActionClient(self.c, FollowJointTrajectory,
                                 '/joint_trajectory_controller/follow_joint_trajectory')
        # MONITOR (26/11): no separado, com executor proprio, para tudo que e so escutar/publicar.
        # Uma 2a assinatura de /joint_states no no do ClienteGarra deixava o juntas_atuais() dele sem
        # receber nada ('Nada publicado em /joint_states').
        from rclpy.executors import SingleThreadedExecutor
        self.mon = rclpy.create_node('painel_garra_monitor')
        self.exe = SingleThreadedExecutor()
        self.exe.add_node(self.mon)
        self.pub_plat = self.mon.create_publisher(Float64, '/garra/plataforma_y/alvo', 10)
        self.pub_seq = self.mon.create_publisher(String, '/garra/sequencia/resultado', 10)
        self.plat_res, self.plat_y, self.plat_tag_em, self.pinca = [], None, 0.0, None
        self.mon.create_subscription(String, '/garra/plataforma_y/resultado', self._ao_plat_res, 10)
        self.mon.create_subscription(Point, '/garra/plataforma_y/posicao', self._ao_plat_pos, 10)
        self.mon.create_subscription(String, '/garra/sequencia', self._ao_pedido, 10)
        # ultimo /joint_states (inclui 'dedos'): a pagina le daqui sem esperar o movimento acabar
        self.q = {}
        self.mon.create_subscription(JointState, '/joint_states',
                                     lambda m: self.q.update(zip(m.name, m.position)), 10)
        # PEGAR_CAMERA (26/11): 'pegar ID' pede a coleta ao alcance_cubo (camera + plataforma + pegar_cubo)
        self.pub_coleta = self.mon.create_publisher(String, '/coleta/pedido', 10)
        self.res_coleta = []
        self.mon.create_subscription(String, '/coleta/resultado', lambda m: self.res_coleta.append(m.data), 10)
        self.pub_cancelar = self.mon.create_publisher(String, '/coleta/cancelar', 10)
        self.visto = None   # CONFERE_PEGADA: (t, x, y) do cubo alvo pela camera
        self.mon.create_subscription(Point, '/cubo_visto',
                                     lambda m: setattr(self, 'visto', (time.monotonic(), m.x, m.y)), 10)
        # TREINO_PEGADA (26/11): mesa escolhida, detalhe da ultima pegada e avaliacao pendente
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_apoio = self.mon.create_publisher(Float64, '/camera/apoio', qos)
        self.detalhe, self.pendente, self.treino_msg = None, None, ''
        self.mon.create_subscription(String, '/coleta/detalhe',
                                     lambda m: setattr(self, 'detalhe', json.loads(m.data)), 10)
        self.pedidos, self.rodando, self.parar = [], None, False
        self.log = []

    # ---------------- ROS ----------------
    def _ao_plat_res(self, m):
        self.plat_res.append(m.data)
        achado = re.search(r'y=([-+]?[0-9]*\.?[0-9]+)', m.data)
        if achado:
            self.plat_y = float(achado.group(1))

    def _ao_plat_pos(self, m):
        self.plat_y, self.plat_tag_em = m.y + DESLOCAMENTO_TAG, time.monotonic()

    def _ao_pedido(self, m):
        self.pedidos.append(m.data.strip())

    def girar(self):
        """Fica processando o ROS quando nada esta rodando (pedidos do executor, plataforma)."""
        while rclpy.ok():
            self.exe.spin_once(timeout_sec=0.05)
            if self.pedidos and self.rodando is None:
                nome = self.pedidos.pop(0)
                threading.Thread(target=self.rodar_seq, args=(nome, True), daemon=True).start()

    def anotar(self, texto):
        linha = time.strftime('%H:%M:%S ') + texto
        print(linha, flush=True)
        self.log = (self.log + [linha])[-200:]

    # ---------------- limites ----------------
    def dentro(self, eixo, v):
        lo, hi = sorted(self.cfg['limites'][eixo])
        if not lo - 1e-6 <= v <= hi + 1e-6:
            un = 'm' if eixo == 'plat' else 'graus'
            raise RuntimeError(f'{eixo} = {v:g} {un} fora do limite [{lo:g}, {hi:g}]')

    # ---------------- movimentos ----------------
    def juntas_atuais(self):
        with self.trava:
            return self.c.juntas_atuais()

    def mover_juntas(self, g):
        g = [float(v) for v in g]
        for i, v in enumerate(g):
            self.dentro(f'j{i + 1}', v)
        q = [math.radians(v) for v in g]
        for v, j, (lo, hi) in zip(q, JUNTAS, LIMITES):
            if not lo <= v <= hi:
                raise RuntimeError(f'{j} fora do limite do URDF')
        if not self.cfg.get('colisao', True):
            return self.mover_direto(q)
        with self.trava:
            ok, contatos = self.c.valido(q)
            if not ok:
                raise RuntimeError(f'colisao no modelo: {contatos}')
            traj, cod = self.c.planejar_juntas(self.c.juntas_atuais(), q, float(self.cfg['velocidade']))
            if cod != SUCESSO:
                raise RuntimeError(f'planejamento falhou (codigo {cod}); tente uma pose intermediaria')
            cod = self.c.executar(traj)
            if cod != SUCESSO:
                raise RuntimeError(f'execucao falhou (codigo {cod})')
            atual = self.esperar_parar()
        erro = max(abs(a - b) for a, b in zip(atual, q))
        if erro > 0.035:
            raise RuntimeError(f'parou a {math.degrees(erro):.1f} graus do alvo')
        return atual

    def mover_direto(self, q):
        """SEM_COLISAO: trajetoria de 1 ponto direto no controlador (sem MoveIt nem modelo)."""
        with self.trava:
            if not self.traj.wait_for_server(timeout_sec=5.0):
                raise RuntimeError('sem /joint_trajectory_controller/follow_joint_trajectory')
            q0 = self.c.juntas_atuais()
            vel = math.radians(VEL_DIRETA_GRAUS_S) * float(self.cfg['velocidade'])
            t = max(0.5, max(abs(a - b) for a, b in zip(q, q0)) / vel)
            alvo = FollowJointTrajectory.Goal()
            alvo.trajectory.joint_names = list(JUNTAS)
            pt = JointTrajectoryPoint(positions=[float(v) for v in q], velocities=[0.0] * 3)
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            alvo.trajectory.points = [pt]
            f = self.traj.send_goal_async(alvo)
            rclpy.spin_until_future_complete(self.c, f, timeout_sec=5.0)
            if not f.result() or not f.result().accepted:
                raise RuntimeError('controlador recusou a trajetoria')
            r = f.result().get_result_async()
            rclpy.spin_until_future_complete(self.c, r, timeout_sec=t + 15.0)
            if r.result() is None:
                raise RuntimeError('controlador sem resultado')
            if r.result().result.error_code != 0:
                raise RuntimeError(f'controlador: {r.result().result.error_string or r.result().result.error_code}')
            atual = self.esperar_parar()
        erro = max(abs(a - b) for a, b in zip(atual, q))
        if erro > 0.035:
            raise RuntimeError(f'parou a {math.degrees(erro):.1f} graus do alvo')
        return atual

    def esperar_parar(self, maximo_s=30.0):
        fim, anterior = time.monotonic() + maximo_s, self.c.juntas_atuais()
        while time.monotonic() < fim:
            time.sleep(0.3)
            atual = self.c.juntas_atuais()
            if max(abs(a - b) for a, b in zip(atual, anterior)) < 0.002:
                return atual
            anterior = atual
        return anterior

    def mover_pinca(self, v):
        lo, hi = sorted(self.cfg['limites']['pinca'])
        g = {'abrir': lo, 'fechar': hi}.get(v, v)
        g = float(g)
        self.dentro('pinca', g)
        with self.trava:
            if not self.dedos.wait_for_server(timeout_sec=5.0):
                raise RuntimeError('sem /garra_dedos_controller/gripper_cmd')
            alvo = GripperCommand.Goal()
            alvo.command.position, alvo.command.max_effort = math.radians(g), 1.0
            f = self.dedos.send_goal_async(alvo)
            rclpy.spin_until_future_complete(self.c, f, timeout_sec=5.0)
            if not f.result() or not f.result().accepted:
                raise RuntimeError('pinca recusou o comando')
            rclpy.spin_until_future_complete(self.c, f.result().get_result_async(), timeout_sec=10.0)
        self.pinca = g

    def mover_plat(self, y, timeout=30.0, tentativa=1):
        y = float(y)
        self.dentro('plat', y)
        if not self.pub_plat.get_subscription_count():
            raise RuntimeError('plataforma_y nao esta rodando')
        del self.plat_res[:]
        self.pub_plat.publish(Float64(data=y))
        fim = time.monotonic() + timeout
        while time.monotonic() < fim and not self.plat_res and not self.parar:
            time.sleep(0.05)   # o monitor (thread girar) recebe o resultado
        if not self.plat_res:
            raise RuntimeError('plataforma sem resposta')
        if not self.plat_res[0].startswith('ok'):
            # PLAT_INSISTE (26/11): a camera perde o tag por alguns quadros e o plataforma_y desiste.
            if 'tag' in self.plat_res[0] and tentativa < 3 and not self.parar:
                self.anotar(f'  plataforma: tag perdido, tentando de novo ({tentativa}/3)')
                time.sleep(1.0)
                return self.mover_plat(y, timeout, tentativa + 1)
            raise RuntimeError(f'plataforma: {self.plat_res[0]}')

    def mesa(self, cm):
        self.cfg['mesa_cm'] = float(cm)
        self.pub_apoio.publish(Float64(data=float(cm) / 100.0))

    def treino_pegar(self, id_cubo):
        """TREINO_PEGADA: pronta -> abre -> pegar; deixa a tentativa pendente de avaliacao."""
        self.pendente, self.detalhe = None, None
        self.treino_msg = 'pegando...'
        try:
            self.ir_pose('pronta')
            self.mover_pinca('abrir')
            self.pegar(id_cubo, conferir=False)
            self.treino_msg = 'garra terminou: avalie abaixo'
        except RuntimeError as e:
            if any(k in str(e) for k in ('recusou a trajetoria', 'Nada publicado em /joint_states',
                                         'recusou o comando')):
                e = ('DRIVER DA GARRA CAIU (USB/Mega sem responder): reinicie o garra_real; '
                     f'nao e erro da pegada ({e})')
            self.treino_msg = f'falhou antes de pegar: {e}'
        if self.detalhe:
            self.pendente = dict(self.detalhe)

    def pegar(self, id_cubo, timeout=150.0, conferir=True):
        """PEGAR_CAMERA: coleta pela camera (so o cubo id_cubo); o pegar_cubo termina na PRONTA."""
        if not self.pub_coleta.get_subscription_count():
            raise RuntimeError('alcance_cubo nao esta rodando (ninguem em /coleta/pedido)')
        del self.res_coleta[:]
        self.visto = None
        self.pub_coleta.publish(String(data=json.dumps({'area': 'painel', 'objetos': [str(id_cubo)]})))
        fim = time.monotonic() + timeout
        antes = None
        while time.monotonic() < fim and not self.res_coleta and not self.parar:
            if antes is None and self.visto:
                antes = self.visto[1:]   # onde o cubo estava na mesa (a camera ja mira no ID pedido)
            time.sleep(0.1)
        if not self.res_coleta:
            self.pub_cancelar.publish(String(data='cancelar'))
            raise RuntimeError('coleta sem resposta' if not self.parar else 'parado pelo painel')
        r = self.res_coleta[0]
        self.anotar(f'  coleta: {r}')
        if r.split()[:1] != ['ok']:
            raise RuntimeError(f'coleta: {r}')
        if not conferir:
            return
        # CONFERE_PEGADA: sem sensor nos dedos; se o cubo continua no mesmo lugar, nao foi pego.
        # O braco em cima do cubo tapa a camera: leva a plataforma para o lado oposto antes de olhar.
        if antes:
            self.mover_plat(-0.09 if antes[1] > 0 else 0.09)
        time.sleep(1.5)
        t0 = time.monotonic()
        time.sleep(1.5)
        v = self.visto
        if antes and v and v[0] > t0 and math.hypot(v[1] - antes[0], v[2] - antes[1]) < 0.04:
            raise RuntimeError(f'pegada falhou: a camera ainda ve o cubo na mesa (x={v[1]:.3f} y={v[2]:.3f})')
        self.anotar('  camera: nao ve o cubo no lugar antigo (sem sensor: confira na garra)')

    def ir_pose(self, nome):
        p = self.cfg['poses'].get(nome)
        if p is None:
            raise RuntimeError(f'pose "{nome}" nao existe (grave-a no painel)')
        if p.get('plat') is not None:
            self.mover_plat(p['plat'])
        self.mover_juntas(p['juntas'])

    # ---------------- sequencias ----------------
    def executar_passos(self, passos, nivel=0):
        for acao, arg in passos:
            if self.parar:
                raise RuntimeError('parado pelo painel')
            self.anotar(f'  {"  " * nivel}{acao} {arg}')
            if acao == 'pose':
                self.ir_pose(arg)
            elif acao == 'juntas':
                self.mover_juntas(arg)
            elif acao == 'pinca':
                self.mover_pinca(arg)
            elif acao == 'plat':
                self.mover_plat(arg)
            elif acao == 'pegar':
                self.pegar(arg)
            elif acao == 'esperar':
                time.sleep(arg)
            elif acao == 'seq':
                if nivel >= 4:
                    raise RuntimeError('seq dentro de seq demais (max 4)')
                txt = self.cfg['sequencias'].get(arg)
                if txt is None:
                    raise RuntimeError(f'sequencia "{arg}" nao existe')
                self.executar_passos(interpretar(txt), nivel + 1)

    def rodar_seq(self, nome, via_ros=False):
        if self.rodando is not None:
            msg = f'falhou {nome}: ja rodando {self.rodando}'
            if via_ros:
                self.pub_seq.publish(String(data=msg))
            return msg
        self.rodando, self.parar, t0 = nome, False, time.monotonic()
        self.anotar(f'SEQUENCIA {nome}' + (' (pedido ROS)' if via_ros else ''))
        try:
            txt = self.cfg['sequencias'].get(nome)
            if txt is None:
                raise RuntimeError('sequencia nao existe')
            self.executar_passos(interpretar(txt))
            msg = f'ok {nome}'
        except (RuntimeError, ValueError) as e:
            msg = f'falhou {nome}: {e}'
        finally:
            self.rodando = None
        self.anotar(f'{msg} ({time.monotonic() - t0:.1f} s)')
        if via_ros:
            self.pub_seq.publish(String(data=msg))
        return msg


PAGINA = r"""<!doctype html><html lang="pt-BR"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Painel da garra</title>
<style>
:root{--az:#1f6feb;--vm:#c62828;--vd:#16793a}
body{font-family:system-ui,sans-serif;margin:0;background:#f3f3f1;color:#222}
header{background:#222;color:#fff;padding:10px 16px;display:flex;gap:16px;align-items:center;flex-wrap:wrap}
header h1{font-size:18px;margin:0}#status{font-family:monospace}
main{display:grid;grid-template-columns:minmax(330px,1fr) minmax(330px,1fr);gap:14px;padding:14px;max-width:1300px;margin:auto}
@media(max-width:800px){main{grid-template-columns:1fr}}
section{background:#fff;border-radius:10px;padding:12px 14px}h2{font-size:16px;margin:2px 0 10px}
.eixo{border-top:1px solid #eee;padding:8px 0}.eixo:first-of-type{border-top:0}
.lin{display:flex;gap:6px;align-items:center;flex-wrap:wrap}.nome{font-weight:700;width:150px}
.atual{font-family:monospace;color:#555;min-width:110px}
input[type=number]{width:78px;font-size:14px;padding:4px}input[type=range]{flex:1;min-width:140px}
button{font-size:14px;padding:6px 10px;border-radius:6px;border:1px solid #999;background:#fff;cursor:pointer}
button.p{background:var(--az);color:#fff;border-color:var(--az)}button.v{background:var(--vm);color:#fff;border-color:var(--vm)}
button:disabled{opacity:.45;cursor:default}.lim{font-size:12px;color:#666}
table{width:100%;border-collapse:collapse;font-size:14px}td{padding:4px;border-top:1px solid #eee}
textarea{width:100%;min-height:170px;font-family:monospace;font-size:14px;box-sizing:border-box}
select,input[type=text]{font-size:14px;padding:5px}#log{font-family:monospace;font-size:12px;white-space:pre-wrap;
background:#111;color:#ddd;padding:8px;border-radius:6px;height:220px;overflow:auto}
#msg{font-weight:600}.ok{color:var(--vd)}.erro{color:var(--vm)}.ajuda{font-size:12px;color:#555;white-space:pre-line}
</style></head><body>
<header><h1>Painel da garra</h1><span id="status">...</span>
<label>velocidade <input type="number" id="vel" step="0.05" min="0.05" max="0.5"></label>
<label>passo (graus) <input type="number" id="passo" step="0.5" min="0.5" max="15"></label>
<label style="background:#444;padding:4px 8px;border-radius:6px"><input type="checkbox" id="col"> checar colisão (MoveIt)</label>
<button class="v" onclick="post('/parar')">PARAR sequencia</button><span id="msg"></span></header>
<main>
<section><h2>Eixos</h2><div id="eixos"></div>
<div class="lin" style="margin-top:8px"><button class="p" onclick="moverJuntas()">Mover J1-J3 para os valores</button>
<button onclick="lerAtual()">Ler atual</button></div></section>
<section><h2>Poses</h2>
<div class="lin"><input type="text" id="novaPose" placeholder="nome (ex.: acima_slot_0)">
<label><input type="checkbox" id="comPlat"> com plataforma (câmera)</label>
<button class="p" onclick="gravarPose()">Gravar posição atual</button></div>
<table id="poses"></table></section>
<section><h2>Sequências</h2>
<div class="lin"><select id="seqSel" onchange="mostrarSeq()"></select>
<input type="text" id="seqNome" placeholder="nome"><button onclick="salvarSeq()">Salvar</button>
<button onclick="apagarSeq()">Apagar</button><button class="p" onclick="rodarSeq()">▶ Rodar</button></div>
<textarea id="seqTxt" spellcheck="false"></textarea>
<div class="ajuda">pose NOME   (plataforma da pose, depois juntas; não mexe na pinça)
juntas G1 G2 G3   |   pinca abrir / fechar / GRAUS   |   plat Y(m)   |   esperar S   |   seq OUTRA   |   pegar ID (câmera)   |   # comentário
Executor (ROS): publicar o nome em /garra/sequencia → resposta em /garra/sequencia/resultado</div></section>
<section style="grid-column:1/-1;border:3px solid #1f6feb"><h2>Treino da pegada</h2>
<div class="lin"><b>Mesa:</b><select id="tMesa" onchange="post('/treino_mesa',{cm:+this.value})">
<option>5</option><option>10</option><option>15</option><option>20</option><option>30</option></select> cm
&nbsp; <b>Cubo (tag):</b><input type="number" id="tId" value="2" style="width:60px">
<button class="p" style="font-size:18px" onclick="post('/treino_pegar',{id:+document.getElementById('tId').value})">▶ PEGAR</button>
<button onclick="post('/pinca',{v:'abrir'})">soltar cubo (abrir pinça)</button>
<button onclick="if(confirm('Apagar a última tentativa registrada?'))post('/treino_desfazer')">desfazer última</button>
<span id="tMsg"></span></div>
<div id="tAval" style="display:none;background:#eef4ff;border-radius:8px;padding:10px;margin:8px 0">
<div id="tDet" style="font-family:monospace"></div>
<div class="lin" style="margin-top:8px"><button style="background:#16793a;color:#fff;font-size:18px" onclick="avaliar(true)">✅ PEGOU</button>
&nbsp;<b>ou errou (cm, o que a GARRA fez em relação ao cubo):</b></div>
<div class="lin">frente/trás <input type="number" id="eX" step="0.5" placeholder="+ passou / − curta">
lado <input type="number" id="eY" step="0.5" placeholder="+ esq. / − dir.">
altura <input type="number" id="eZ" step="0.5" placeholder="+ alta / − baixa">
<button class="v" style="font-size:18px" onclick="avaliar(false)">❌ ERROU</button></div>
<div class="ajuda">frente/trás: + a garra passou do cubo (longe do robô), − ficou curta · <b>lado (visto DE TRÁS do robô, olhando para onde ele olha): + a garra ficou à ESQUERDA DO ROBÔ em relação ao cubo, − à direita</b> · altura: + fechou alta, − desceu demais · o cubo precisa estar com y entre −15 e +12 cm (fora disso a garra não alcança)</div></div>
<div id="tResumo" class="ajuda"></div><table id="tTab"></table></section>
<section><h2>Registro</h2><div id="log"></div></section>
</main>
<script>
const E=[['j1','J1 (base)','°'],['j2','J2 (meio)','°'],['j3','J3 (ponta)','°'],['pinca','J4 pinça','°'],['plat','Plataforma Y','m']];
let est=null,ocupado=false;
async function api(c,d){const r=await fetch(c,{method:d?'POST':'GET',body:d?JSON.stringify(d):undefined});return r.json()}
function msg(t,ok){const m=document.getElementById('msg');m.textContent=t||'';m.className=ok===false?'erro':(ok?'ok':'')}
async function post(c,d){msg('...');document.querySelectorAll('button:not(.v)').forEach(b=>b.disabled=true);
 try{const r=await api(c,d||{});msg(r.msg,r.ok);if(r.cfg)aplicar(r)}catch(e){msg('erro: '+e,false)}
 document.querySelectorAll('button').forEach(b=>b.disabled=false);await atualizar()}
const fx=(e,v)=>v==null?'—':(e=='plat'?(+v).toFixed(3):(+v).toFixed(1));
function montarEixos(){let h='';E.forEach(([e,n,u])=>{const st=e=='plat'?0.001:0.5;
 h+=`<div class="eixo"><div class="lin"><span class="nome">${n}</span><span class="atual" id="a_${e}"></span>
 <span class="lim" id="l_${e}"></span></div><div class="lin">
 <button onclick="passo('${e}',-1)">−</button><input type="range" id="r_${e}" step="${st}">
 <button onclick="passo('${e}',1)">+</button><input type="number" id="n_${e}" step="${st}"> ${u}
 ${e=='pinca'?`<button onclick="post('/pinca',{v:'abrir'})">abrir</button><button onclick="post('/pinca',{v:'fechar'})">fechar</button>`:''}
 <button onclick="irEixo('${e}')">ir</button></div><div class="lin lim">
 <button onclick="post('/limite',{eixo:'${e}',lado:0})">mín = atual</button>
 <button onclick="post('/limite',{eixo:'${e}',lado:1})">máx = atual</button>
 <button onclick="limManual('${e}')">digitar limites</button></div></div>`});
 document.getElementById('eixos').innerHTML=h;
 E.forEach(([e])=>{const r=document.getElementById('r_'+e),n=document.getElementById('n_'+e);
  r.oninput=()=>n.value=r.value;n.oninput=()=>r.value=n.value})}
function aplicar(r){est=r;mostrarTreino(r.treino);const c=r.cfg;document.getElementById('vel').value=c.velocidade;document.getElementById('col').checked=c.colisao!==false;document.getElementById('passo').value=c.passo;
 E.forEach(([e])=>{const [lo,hi]=c.limites[e].slice().sort((a,b)=>a-b),rg=document.getElementById('r_'+e);rg.min=lo;rg.max=hi;
  document.getElementById('l_'+e).textContent=`limites ${fx(e,lo)} … ${fx(e,hi)}`});
 const tb=document.getElementById('poses');if(tb.contains(document.activeElement)&&document.activeElement.tagName=='INPUT')return;
 let h='<tr><td><b>pose</b></td><td>J1</td><td>J2</td><td>J3</td><td>pinça</td><td>plat (vazio = não mexe)</td><td></td></tr>';
 const ed=(n,k,v,st)=>`<input type="number" step="${st}" style="width:70px" id="e_${n}_${k}" value="${v==null?'':v}">`;
 Object.entries(c.poses).forEach(([n,p])=>{h+=`<tr><td>${n}</td>${p.juntas.map((v,i)=>`<td>${ed(n,i,(+v).toFixed(2),0.1)}</td>`).join('')}
  <td>${ed(n,'p',p.pinca,0.5)}</td><td>${ed(n,'y',p.plat,0.001)}</td><td><button onclick="editarPose('${n}')">salvar</button><button onclick="post('/ir_pose',{nome:'${n}'})">ir</button>
  <button onclick="carregarPose('${n}')">↧</button>${p.plat!=null?`<button title="a pose deixa de mexer a plataforma" onclick="post('/pose_sem_plat',{nome:'${n}'})">sem plat</button>`:''}<button onclick="if(confirm('Apagar ${n}?'))post('/apagar_pose',{nome:'${n}'})">✕</button></td></tr>`});
 document.getElementById('poses').innerHTML=h;
 const sel=document.getElementById('seqSel'),antes=sel.value;sel.innerHTML=Object.keys(c.sequencias).map(n=>`<option>${n}</option>`).join('');
 if(antes&&c.sequencias[antes]!==undefined)sel.value=antes;if(!document.getElementById('seqNome').value||antes!==sel.value)mostrarSeq()}
function avaliar(pegou){const v=k=>document.getElementById(k).value;
 if(!pegou&&!v('eX')&&!v('eY')&&!v('eZ')){msg('diga quantos cm errou',false);return}
 post('/treino_avaliar',{pegou,erro_cm:[v('eX'),v('eY'),v('eZ')]}).then(()=>['eX','eY','eZ'].forEach(k=>document.getElementById(k).value=''))}
function mostrarTreino(t){if(!t)return;const s=document.getElementById('tMesa');if(document.activeElement!==s)s.value=t.mesa_cm;
 document.getElementById('tMsg').textContent=t.msg||'';const p=t.pendente,av=document.getElementById('tAval');
 av.style.display=p?'block':'none';
 if(p)document.getElementById('tDet').textContent=`cubo ${p.id} visto em x=${p.x.toFixed(3)} y=${p.y.toFixed(3)} (mesa ${p.mesa_cm} cm) — correção usada: frente ${(p.dx*100).toFixed(1)} lado ${(p.dy*100).toFixed(1)} altura ${(p.dz*100).toFixed(1)} cm (tentativas parecidas: ${p.perto})`;
 document.getElementById('tResumo').textContent='tentativas por mesa (pegou/errou): '+Object.entries(t.por_mesa).map(([m,c])=>`${m} cm: ${c[0]}/${c[1]}`).join(' · ');
 let h='<tr><td><b>hora</b></td><td>cubo x / y</td><td>correção usada (cm)</td><td>erro visto (cm)</td><td>resultado</td></tr>';
 t.ultimas.slice().reverse().forEach(a=>{h+=`<tr><td>${a.hora.slice(11)}</td><td>${a.x.toFixed(3)} / ${a.y.toFixed(3)}</td><td>${(a.dx*100).toFixed(1)} / ${(a.dy*100).toFixed(1)} / ${(a.dz*100).toFixed(1)}</td><td>${(a.erro_x*100).toFixed(1)} / ${(a.erro_y*100).toFixed(1)} / ${(a.erro_z*100).toFixed(1)}</td><td>${a.resultado=='pegou'?'✅':'❌'}</td></tr>`});
 document.getElementById('tTab').innerHTML=h}
function mostrarSeq(){const n=document.getElementById('seqSel').value;document.getElementById('seqNome').value=n||'';
 document.getElementById('seqTxt').value=est.cfg.sequencias[n]||''}
function editarPose(n){const v=k=>document.getElementById(`e_${n}_${k}`).value;
 post('/editar_pose',{nome:n,juntas:[0,1,2].map(i=>+v(i)),pinca:v('p')===''?null:+v('p'),plat:v('y')===''?null:+v('y')})}
function carregarPose(n){const p=est.cfg.poses[n];['j1','j2','j3'].forEach((e,i)=>{document.getElementById('n_'+e).value=p.juntas[i];document.getElementById('r_'+e).value=p.juntas[i]})}
function lerAtual(){const a=est.atual;E.forEach(([e])=>{if(a[e]!=null){document.getElementById('n_'+e).value=fx(e,a[e]);document.getElementById('r_'+e).value=a[e]}})}
function val(e){return +document.getElementById('n_'+e).value}
function moverJuntas(){post('/juntas',{g:['j1','j2','j3'].map(val)})}
function irEixo(e){if(e=='pinca')post('/pinca',{v:val(e)});else if(e=='plat')post('/plat',{y:val(e)});
 else{const g=['j1','j2','j3'].map(k=>est.atual[k]);g[+e[1]-1]=val(e);post('/juntas',{g})}}
function passo(e,s){const p=+document.getElementById('passo').value,d=e=='plat'?0.005*s:p*s;
 const base=est.atual[e]!=null?est.atual[e]:val(e);document.getElementById('n_'+e).value=fx(e,base+d);irEixo(e)}
function limManual(e){const [lo,hi]=est.cfg.limites[e];const t=prompt('mín máx de '+e,lo+' '+hi);if(!t)return;
 const v=t.split(/[ ;,]+/).map(Number);if(v.length==2&&!v.some(isNaN))post('/limite_manual',{eixo:e,v})}
function gravarPose(){const n=document.getElementById('novaPose').value.trim();if(!/^[A-Za-z0-9_]+$/.test(n)){msg('nome: letras, números e _',false);return}
 if(est.cfg.poses[n]&&!confirm('Sobrescrever '+n+'?'))return;post('/gravar_pose',{nome:n,plat:document.getElementById('comPlat').checked})}
document.getElementById('novaPose').oninput=e=>document.getElementById('comPlat').checked=/slot/i.test(e.target.value);
function salvarSeq(){const n=document.getElementById('seqNome').value.trim();if(!/^[A-Za-z0-9_]+$/.test(n)){msg('nome: letras, números e _',false);return}
 post('/salvar_seq',{nome:n,txt:document.getElementById('seqTxt').value}).then(()=>{document.getElementById('seqSel').value=n})}
function apagarSeq(){const n=document.getElementById('seqSel').value;if(n&&confirm('Apagar '+n+'?'))post('/apagar_seq',{nome:n})}
async function rodarSeq(){const n=document.getElementById('seqNome').value.trim();const t=document.getElementById('seqTxt').value;
 if(est.cfg.sequencias[n]!==t){if(!confirm('Salvar as mudanças de '+n+' antes de rodar?'))return;await post('/salvar_seq',{nome:n,txt:t})}
 post('/rodar',{nome:n})}
document.getElementById('col').onchange=e=>{if(!e.target.checked&&!confirm('Sem checagem de colisão a garra vai direto ao alvo, só respeitando os limites. Continuar?')){e.target.checked=true;return}post('/config',{colisao:e.target.checked})};
document.getElementById('vel').onchange=e=>post('/config',{velocidade:+e.target.value});
document.getElementById('passo').onchange=e=>post('/config',{passo:+e.target.value});
async function atualizar(){try{const r=await api('/estado');const prim=!est;aplicar(r);
 E.forEach(([e])=>document.getElementById('a_'+e).textContent='atual '+fx(e,r.atual[e]));if(prim)lerAtual();
 document.getElementById('status').textContent=r.rodando?('▶ '+r.rodando):'parado';
 const l=document.getElementById('log'),fim=l.scrollTop+l.clientHeight>=l.scrollHeight-5;l.textContent=r.log.join('\n');if(fim)l.scrollTop=l.scrollHeight}
 catch(e){document.getElementById('status').textContent='sem conexão'}}
montarEixos();atualizar();setInterval(atualizar,1000);
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--porta', type=int, default=8091)
    ap.add_argument('--publico', action='store_true', help='escuta em 0.0.0.0 (outros PCs da rede)')
    args = ap.parse_args()

    rclpy.init()
    g = Garra(args)
    if not ARQ.exists():
        gravar(g.cfg)
    threading.Thread(target=g.girar, daemon=True).start()

    def estado(_):
        q = dict(g.q)
        atual = {f'j{i + 1}': (graus(q[j]) if j in q else None) for i, j in enumerate(JUNTAS)}
        atual['pinca'] = graus(q['dedos']) if 'dedos' in q else g.pinca
        atual['plat'] = round(g.plat_y, 4) if g.plat_y is not None else None
        amostras = treino_pegada.carregar()
        mesa = g.cfg.get('mesa_cm', 5)
        por_mesa = {}
        for a in amostras:
            k = f'{a["mesa_cm"]:g}'
            c = por_mesa.setdefault(k, [0, 0])
            c[0 if a['resultado'] == 'pegou' else 1] += 1
        treino = dict(mesa_cm=mesa, pendente=g.pendente, msg=g.treino_msg, por_mesa=por_mesa,
                      ultimas=[a for a in amostras if abs(a['mesa_cm'] - mesa) < 0.5][-8:])
        return dict(cfg=g.cfg, atual=atual, rodando=g.rodando, log=g.log[-80:], treino=treino)

    def feito(texto, ok=True):
        r = estado(None)
        r.update(msg=texto, ok=ok)
        return r

    def ocupado():
        if g.rodando:
            raise RuntimeError(f'sequencia {g.rodando} rodando (PARAR antes)')

    def juntas(d):
        ocupado()
        g.mover_juntas(d['g'])
        return feito('juntas: chegou')

    def pinca(d):
        ocupado()
        g.mover_pinca(d['v'])
        return feito(f'pinca: {d["v"]}')

    def plat(d):
        ocupado()
        g.mover_plat(d['y'])
        return feito(f'plataforma: {d["y"]}')

    def ir_pose(d):
        ocupado()
        g.ir_pose(d['nome'])
        return feito(f'pose {d["nome"]}: chegou')

    def limite(d):
        e, lado = d['eixo'], int(d['lado'])
        v = estado(None)['atual'][e]
        if v is None:
            raise RuntimeError(f'{e}: posicao atual desconhecida (mova uma vez pelo painel)')
        g.cfg['limites'][e][lado] = v
        gravar(g.cfg)
        return feito(f'{e}: {"min" if lado == 0 else "max"} = {v:g}')

    def limite_manual(d):
        e, v = d['eixo'], [float(x) for x in d['v']]
        if e.startswith('j'):
            lo, hi = LIMITES[int(e[1]) - 1]
            if min(v) < graus(lo) - 0.01 or max(v) > graus(hi) + 0.01:
                raise RuntimeError(f'{e}: o URDF so permite {graus(lo)} a {graus(hi)} graus')
        g.cfg['limites'][e] = v
        gravar(g.cfg)
        return feito(f'{e}: limites {v}')

    def gravar_pose(d):
        a = estado(None)['atual']
        if a['j1'] is None:
            raise RuntimeError('sem /joint_states')
        com_plat = d.get('plat', 'slot' in d['nome'].lower())  # SEM_PLAT: mesas nao usam a camera
        if com_plat and a['plat'] is None:
            raise RuntimeError('plataforma desconhecida (camera nao ve o tag): desmarque "com plataforma"')
        g.cfg['poses'][d['nome']] = dict(juntas=[a['j1'], a['j2'], a['j3']], pinca=a['pinca'],
                                         plat=round(a['plat'], 4) if com_plat else None)
        gravar(g.cfg)
        return feito(f'pose {d["nome"]} gravada' + (' (com plataforma)' if com_plat else ' (sem plataforma)'))

    def editar_pose(d):
        j = [float(v) for v in d['juntas']]
        for i, v in enumerate(j):
            g.dentro(f'j{i + 1}', v)
        if d.get('plat') is not None:
            g.dentro('plat', float(d['plat']))
        if d.get('pinca') is not None:
            g.dentro('pinca', float(d['pinca']))
        g.cfg['poses'][d['nome']] = dict(juntas=j, pinca=d.get('pinca'),
                                         plat=float(d['plat']) if d.get('plat') is not None else None)
        gravar(g.cfg)
        return feito(f'pose {d["nome"]} editada (nao moveu a garra)')

    def pose_sem_plat(d):
        g.cfg['poses'][d['nome']]['plat'] = None
        gravar(g.cfg)
        return feito(f'pose {d["nome"]}: nao mexe mais a plataforma')

    def apagar_pose(d):
        g.cfg['poses'].pop(d['nome'], None)
        gravar(g.cfg)
        return feito(f'pose {d["nome"]} apagada')

    def salvar_seq(d):
        interpretar(d['txt'])
        g.cfg['sequencias'][d['nome']] = d['txt'].rstrip() + '\n'
        gravar(g.cfg)
        return feito(f'sequencia {d["nome"]} salva')

    def apagar_seq(d):
        g.cfg['sequencias'].pop(d['nome'], None)
        gravar(g.cfg)
        return feito(f'sequencia {d["nome"]} apagada')

    def rodar(d):
        ocupado()
        interpretar(g.cfg['sequencias'].get(d['nome'], ''))
        threading.Thread(target=g.rodar_seq, args=(d['nome'],), daemon=True).start()
        time.sleep(0.2)
        return feito(f'rodando {d["nome"]}')

    def treino_mesa(d):
        g.mesa(d['cm'])
        return feito(f'mesa de {float(d["cm"]):g} cm (camera e coleta avisadas)')

    def treino_pegar(d):
        ocupado()
        g.mesa(g.cfg.get('mesa_cm', 5))

        def rodar():
            g.rodando, g.parar = 'treino', False
            try:
                g.anotar(f'TREINO: pegar {d["id"]} na mesa de {g.cfg.get("mesa_cm", 5):g} cm')
                g.treino_pegar(int(d['id']))
            finally:
                g.rodando = None
                g.anotar('TREINO: ' + g.treino_msg)
        threading.Thread(target=rodar, daemon=True).start()
        time.sleep(0.2)
        return feito('pegando...')

    def treino_avaliar(d):
        if not g.pendente:
            raise RuntimeError('nenhuma tentativa esperando avaliacao (pegue antes)')
        a = dict(g.pendente)
        pegou = bool(d['pegou'])
        cm = [0.0, 0.0, 0.0] if pegou else [float(v or 0) for v in d['erro_cm']]
        a.update(erro_x=cm[0] / 100, erro_y=cm[1] / 100, erro_z=cm[2] / 100,
                 resultado='pegou' if pegou else 'errou')
        treino_pegada.registrar(a)
        g.pendente = None
        txt = 'PEGOU' if pegou else f'ERROU x={cm[0]:+g} y={cm[1]:+g} z={cm[2]:+g} cm'
        g.anotar(f'TREINO: registrado {txt} (cubo em {a["x"]:.3f}, {a["y"]:.3f})')
        return feito(f'registrado: {txt}')

    def treino_desfazer(_):
        u = treino_pegada.desfazer_ultima()
        if u is None:
            raise RuntimeError('nao ha tentativas')
        g.anotar(f'TREINO: apagada a tentativa de {u["hora"]} ({u["resultado"]})')
        return feito(f'apagada a ultima tentativa ({u["resultado"]}, {u["hora"]})')

    def parar(_):
        g.parar = True
        return dict(msg='parando no fim do movimento atual', ok=True)

    def config(d):
        for k, lo, hi in (('velocidade', 0.05, 0.5), ('passo', 0.5, 15.0)):
            if k in d:
                g.cfg[k] = min(hi, max(lo, float(d[k])))
        if 'colisao' in d:
            g.cfg['colisao'] = bool(d['colisao'])
            g.anotar('checar colisao: ' + ('LIGADO' if g.cfg['colisao'] else 'DESLIGADO (direto no controlador)'))
        gravar(g.cfg)
        return feito('config salva')

    rotas = {'/estado': estado, '/juntas': juntas, '/pinca': pinca, '/plat': plat, '/ir_pose': ir_pose,
             '/limite': limite, '/limite_manual': limite_manual, '/gravar_pose': gravar_pose,
             '/apagar_pose': apagar_pose, '/pose_sem_plat': pose_sem_plat, '/editar_pose': editar_pose, '/salvar_seq': salvar_seq, '/apagar_seq': apagar_seq,
             '/rodar': rodar, '/parar': parar,
             '/treino_mesa': treino_mesa, '/treino_pegar': treino_pegar, '/treino_avaliar': treino_avaliar,
             '/treino_desfazer': treino_desfazer, '/config': config}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _responder(self, corpo, tipo='application/json'):
            dados = corpo.encode()
            self.send_response(200)
            self.send_header('Content-Type', tipo + '; charset=utf-8')
            self.send_header('Content-Length', str(len(dados)))
            self.end_headers()
            self.wfile.write(dados)

        def _rota(self, d):
            f = rotas.get(self.path)
            if f is None:
                self.send_error(404)
                return
            try:
                r = f(d)
            except (RuntimeError, ValueError, KeyError) as e:
                r = feito(f'erro: {e}', False)
                g.anotar(f'erro ({self.path}): {e}')
            self._responder(json.dumps(r))

        def do_GET(self):
            if self.path == '/':
                self._responder(PAGINA, 'text/html')
            else:
                self._rota({})

        def do_POST(self):
            n = int(self.headers.get('Content-Length', 0))
            self._rota(json.loads(self.rfile.read(n) or b'{}'))

    host = '0.0.0.0' if args.publico else '127.0.0.1'
    srv = ThreadingHTTPServer((host, args.porta), Handler)
    import signal  # SIGTERM (pkill) encerra como Ctrl+C; antes o processo ficava preso na porta

    def _sair(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _sair)
    print(f'Painel em http://{"<ip-do-robo>" if args.publico else "localhost"}:{args.porta}  '
          f'(config {ARQ}; Ctrl+C sai)', flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        g.parar = True
        g.c.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
