#!/usr/bin/env python3
"""VARREDURA (27/11): tela web para mover a ponta da garra em linha reta e pegar o cubo por varredura, SEM MoveIt.
A camera so da o lado (y); a distancia e resolvida pela varredura. Vai direto no /joint_trajectory_controller.
NAO confere colisao com um modelo: so as alturas minimas (mesa a frente, estrutura do robo atras).

    python3 varredura_web.py --simular   # sem robo, so para ver a tela e os calculos
    python3 varredura_web.py             # com a garra rodando (dominio 42)   http://localhost:8092
"""
import argparse
import json
import math
import os
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import yaml

import cinematica_garra as C

AQUI = os.path.dirname(os.path.abspath(__file__))
ARQ = os.path.join(AQUI, '..', 'garra_coleta', 'config', 'varredura.yaml')
SLOTS = os.path.join(AQUI, '..', 'garra_coleta', 'config', 'slots.yaml')
PRONTA = [0.35, -0.63, 1.05]
FRENTE_X = 0.28          # borda da frente do robo (robo_base)
DESLOC_TAG = -0.0291     # y do plano da garra menos o y da etiqueta (= plataforma_y.py)
PADRAO = {'pinca_aberta': 60.0, 'pinca_fechada': 90.0, 'vel_reta': 0.04, 'vel_juntas': 0.5,
          'altura_cubo': 0.0225, 'folga_mesa': 0.005, 'z_min_atras': 0.22, 'subida': 0.05,
          'plat_min': -0.140, 'plat_max': 0.090, 'mesa': 5, 'mesas': {}, 'ocupados': [None, None, None],
          # DEIXAR (28/11): ponta (x, z, inclinacao) com o cubo apoiado na mesa; calculado, ajustavel na tela
          'deixar': {5: [0.51, 0.0745, -10], 10: [0.535, 0.1245, 0], 15: [0.56, 0.1745, 0]}, 'y_deixar': -0.029}


class Parado(RuntimeError):
    pass


class Simulado:
    def __init__(self):
        self.q, self.plat, self.pinca_g, self.cubo = list(PRONTA), -0.029, 60.0, (0.48, -0.03)

    def juntas(self):
        return list(self.q)

    def seguir(self, pontos, tempos, parar):
        for q in pontos:
            if parar.is_set():
                raise Parado('parado')
            self.q = q
            time.sleep(0.01)

    def pinca(self, graus):
        self.pinca_g = graus

    def mover_plat(self, y, parar):
        self.plat = y

    def cubo_visto(self, seg):
        return None if self.pinca_g >= 80 else self.cubo

    def fps(self):
        return 0.0

    def apoio(self, m):
        pass

    def alvo(self, ids):
        pass

    def tag_plat(self):
        return self.plat

    def cubo_agora(self):
        return self.cubo

    def pulso_plat(self, cmd, seg, parar):
        self.plat = max(-0.12, min(0.095, self.plat - (0.007 if abs(cmd) == 2 else 0.035) * seg * (1 if cmd > 0 else -1)))


class Real:
    def __init__(self):
        import rclpy
        from control_msgs.action import FollowJointTrajectory, GripperCommand
        from geometry_msgs.msg import Point
        from rclpy.action import ActionClient
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Float64, Int32MultiArray, String
        self.Traj, self.Garra, self.F64 = FollowJointTrajectory, GripperCommand, Float64
        rclpy.init()
        n = self.no = rclpy.create_node('varredura_web')
        self.q, self.q_em, self.plat, self.pinca_g = None, 0.0, None, None
        self.cubos, self.quadros, self.res_plat = [], [], []
        n.create_subscription(JointState, '/joint_states', self._juntas, 10)
        n.create_subscription(Point, '/cubo_visto', lambda m: self.cubos.append((time.monotonic(), m.x, m.y)), 10)
        n.create_subscription(Int32MultiArray, '/camera/tags_vistos', lambda m: self.quadros.append(time.monotonic()), 10)
        n.create_subscription(String, '/garra/plataforma_y/resultado', lambda m: self.res_plat.append(m.data), 10)
        self.pub_plat = n.create_publisher(Float64, '/garra/plataforma_y/alvo', 10)
        self.traj = ActionClient(n, FollowJointTrajectory, '/joint_trajectory_controller/follow_joint_trajectory')
        self.dedos = ActionClient(n, GripperCommand, '/garra_dedos_controller/gripper_cmd')
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        self.pub_apoio = n.create_publisher(Float64, '/camera/apoio', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        from rclpy.qos import DurabilityPolicy as D, QoSProfile as Q, ReliabilityPolicy as R
        self.Ids = Int32MultiArray
        self.pub_ids = n.create_publisher(Int32MultiArray, '/coleta/alvo_ids',
                                          Q(depth=1, reliability=R.RELIABLE, durability=D.TRANSIENT_LOCAL))
        from std_msgs.msg import Int8   # CALIB_LADO
        self.I8, self.tag = Int8, None
        self.pub_cmd = n.create_publisher(Int8, '/garra/plataforma_y', 1)
        n.create_subscription(Point, '/garra/plataforma_y/posicao',
                              lambda m: setattr(self, 'tag', (time.monotonic(), m.y + DESLOC_TAG)), 10)
        threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()

    def cubo_agora(self):
        if self.cubos and time.monotonic() - self.cubos[-1][0] < 0.5:
            return self.cubos[-1][1:]
        return None

    def tag_plat(self):
        """y do plano da garra pela camera, ou None se a etiqueta nao aparece ha 0,5 s."""
        return self.tag[1] if self.tag and time.monotonic() - self.tag[0] < 0.5 else None

    def pulso_plat(self, cmd, seg, parar):
        fim = time.monotonic() + seg
        try:
            while time.monotonic() < fim and not parar.is_set():
                self.pub_cmd.publish(self.I8(data=int(cmd)))
                time.sleep(0.05)
        finally:
            for _ in range(5):
                self.pub_cmd.publish(self.I8(data=0))
                time.sleep(0.04)
        time.sleep(0.6)   # a camera alcancar

    def alvo(self, ids):   # ALVO_ID: a camera so olha o cubo pedido
        self.pub_ids.publish(self.Ids(data=[int(i) for i in ids]))
        del self.cubos[:]

    def apoio(self, m):   # APOIO_MESA: a camera calcula o lado no plano da mesa escolhida
        self.pub_apoio.publish(self.F64(data=float(m)))

    def _juntas(self, m):
        d = dict(zip(m.name, m.position))
        if all(j in d for j in C.JUNTAS):
            self.q, self.q_em = [d[j] for j in C.JUNTAS], time.monotonic()
        if 'dedos' in d:
            self.pinca_g = math.degrees(d['dedos'])

    def juntas(self):
        if self.q is None or time.monotonic() - self.q_em > 1.0:
            raise RuntimeError('sem /joint_states: a garra esta ligada? (USB)')
        return list(self.q)

    @staticmethod
    def _esperar(fut, seg, oque):
        fim = time.monotonic() + seg
        while not fut.done():
            if time.monotonic() > fim:
                raise RuntimeError(oque + ': sem resposta')
            time.sleep(0.02)
        return fut.result()

    def seguir(self, pontos, tempos, parar):
        from trajectory_msgs.msg import JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        if not self.traj.wait_for_server(timeout_sec=3.0):
            raise RuntimeError('controlador do braco indisponivel (reinicie a garra)')
        g = self.Traj.Goal()
        g.trajectory.joint_names = list(C.JUNTAS)
        for q, t in zip(pontos, tempos):
            g.trajectory.points.append(JointTrajectoryPoint(
                positions=[float(v) for v in q], time_from_start=Duration(sec=int(t), nanosec=int(t % 1 * 1e9))))
        h = self._esperar(self.traj.send_goal_async(g), 5.0, 'controlador')
        if not h.accepted:
            raise RuntimeError('controlador recusou o movimento (driver caiu? reinicie a garra)')
        r = h.get_result_async()
        fim = time.monotonic() + tempos[-1] + 10.0
        while not r.done():
            if parar.is_set():
                h.cancel_goal_async()
                raise Parado('parado')
            if time.monotonic() > fim:
                h.cancel_goal_async()
                raise RuntimeError('movimento nao terminou')
            time.sleep(0.03)
        if r.result().result.error_code != 0:
            raise RuntimeError('controlador: %s' % (r.result().result.error_string or r.result().result.error_code))

    def pinca(self, graus):
        if not self.dedos.wait_for_server(timeout_sec=3.0):
            raise RuntimeError('pinca indisponivel')
        g = self.Garra.Goal()
        g.command.position, g.command.max_effort = math.radians(graus), 1.0
        h = self._esperar(self.dedos.send_goal_async(g), 5.0, 'pinca')
        if not h.accepted:
            raise RuntimeError('pinca recusou')
        self._esperar(h.get_result_async(), 8.0, 'pinca')
        time.sleep(0.2)   # GARRA_MAX

    def mover_plat(self, y, parar):
        if not self.pub_plat.get_subscription_count():
            raise RuntimeError('a plataforma ainda nao usa a camera: no quadro "Calibrar o lado" grave os dois limites e clique em "Usar a camera"')
        del self.res_plat[:]
        self.pub_plat.publish(self.F64(data=float(y)))
        fim = time.monotonic() + 25.0
        while not self.res_plat:
            if time.monotonic() > fim:
                raise RuntimeError('plataforma sem resposta')
            if parar.is_set():
                raise Parado('parado (a plataforma termina o movimento dela)')
            time.sleep(0.05)
        if not self.res_plat[0].startswith('ok'):
            raise RuntimeError('plataforma: ' + self.res_plat[0])
        self.plat = float(y)

    def cubo_visto(self, seg):
        t0 = time.monotonic()
        time.sleep(seg)
        v = [(x, y) for t, x, y in self.cubos if t >= t0]
        del self.cubos[:-50]
        if len(v) < 3:
            return None
        return sorted(p[0] for p in v)[len(v) // 2], sorted(p[1] for p in v)[len(v) // 2]

    def fps(self):
        agora = time.monotonic()
        self.quadros = [t for t in self.quadros if agora - t < 2.0]
        return len(self.quadros) / 2.0


class App:
    def __init__(self, robo):
        self.r, self.braco = robo, C.Braco()
        self.cfg = dict(PADRAO)
        if os.path.exists(ARQ):
            self.cfg.update(yaml.safe_load(open(ARQ)) or {})
        self.trava, self.parar = threading.Lock(), threading.Event()
        self.fazendo, self.log = None, []
        self.ultimo = None   # [acao, ok, mensagem] da ultima tarefa (lido pela missao)
        self.r.apoio(self.cfg['mesa'] / 100.0)

    def salvar(self):
        with open(ARQ + '.tmp', 'w') as f:
            yaml.safe_dump(self.cfg, f, sort_keys=False)
        os.replace(ARQ + '.tmp', ARQ)

    def anotar(self, t):
        print(t, flush=True)
        self.log = (self.log + [time.strftime('%H:%M:%S ') + t])[-60:]

    # ---------- movimentos seguros ----------
    def _conferir(self, q0, pontos, mesa=None):
        """Nenhum ponto abaixo das alturas minimas (a nao ser subindo a partir de onde ja esta)."""
        z0 = self.braco.pose(q0)[1]
        z_mesa = (self.cfg['mesa'] if mesa is None else mesa) / 100.0 + self.cfg['folga_mesa']
        for q in pontos:
            if any(not a <= v <= b for v, (a, b) in zip(q, C.LIMITES)):
                raise RuntimeError('junta fora do limite')
            x, z, _ = self.braco.pose(q)
            lim = z_mesa if x > FRENTE_X else self.cfg['z_min_atras']
            if z < lim - 0.001 and z < z0 - 0.001:
                raise RuntimeError('bloqueado: a ponta desceria a z=%.3f em x=%.3f (minimo %.3f)' % (z, x, lim))

    def _enviar(self, q0, pontos, lento):
        t, tempos, ant = 0.0, [], q0
        for q in pontos:
            a, b = self.braco.pose(ant), self.braco.pose(q)
            dq = max(abs(i - j) for i, j in zip(ant, q))
            dt = dq / self.cfg['vel_juntas']
            if lento:
                dt = max(dt, math.hypot(a[0] - b[0], a[1] - b[1]) / self.cfg['vel_reta'])
            t += max(dt, 0.02)
            tempos.append(t)
            ant = q
        tempos = [v + 0.15 for v in tempos]
        self.r.seguir(pontos, tempos, self.parar)

    def reta(self, x, z, inc):
        q0 = self.r.juntas()
        pts = self.braco.reta(q0, (x, z, inc))
        self._conferir(q0, pts)
        self._enviar(q0, pts, True)

    def juntas(self, q):
        q0 = self.r.juntas()
        pts = self.braco.juntas(q0, q)
        self._conferir(q0, pts)
        self._enviar(q0, pts, False)

    def pose_atual(self):
        return self.braco.pose(self.r.juntas())

    def plat(self, y):
        if not self.cfg['plat_min'] - 1e-6 <= y <= self.cfg['plat_max'] + 1e-6:
            raise RuntimeError('lado %.1f cm fora do curso (%.1f a %.1f): mova o robo de lado' % (
                y * 100, self.cfg['plat_min'] * 100, self.cfg['plat_max'] * 100))
        self.r.mover_plat(y, self.parar)

    # ---------- calibracao do lado ----------
    def limite(self, lado):
        y = self.r.tag_plat()
        if y is None:
            raise RuntimeError('a camera nao esta vendo a etiqueta da plataforma')
        chave = 'plat_max' if lado == 'esq' else 'plat_min'
        self.cfg[chave] = round(y - 0.005 if lado == 'esq' else y + 0.005, 4)
        self.cfg.setdefault('calibrado', {})[lado] = True
        c = self.cfg   # LIMITES_ORDEM: botoes trocados nao invertem o curso
        if all(c.get('calibrado', {}).get(l) for l in ('esq', 'dir')) and c['plat_min'] > c['plat_max']:
            c['plat_min'], c['plat_max'] = round(c['plat_max'] + 0.01, 4), round(c['plat_min'] - 0.01, 4)
            self.anotar('os botoes estavam trocados: ordenei os limites')
        self.salvar()
        self.anotar('limite %s: etiqueta em %.1f cm, limite gravado %.1f cm' % (lado, y * 100, self.cfg[chave] * 100))

    def usar_camera(self):
        c = self.cfg
        if not all(c.get('calibrado', {}).get(l) for l in ('esq', 'dir')):
            raise RuntimeError('grave antes os dois limites (esquerdo e direito)')
        if c['plat_max'] - c['plat_min'] < 0.05:
            raise RuntimeError('limites muito juntos: grave de novo')
        if self.r.tag_plat() is None:
            raise RuntimeError('a camera nao esta vendo a etiqueta da plataforma')
        if not isinstance(self.r, Simulado):
            subprocess.run([os.path.expanduser('~/MISSAO_TAREFA/plataforma_camera.sh'),
                            str(c['plat_min']), str(c['plat_max'])], check=True, timeout=20)
        self.anotar('plataforma agora usa a CAMERA, entre %.1f e %.1f cm' % (c['plat_min'] * 100, c['plat_max'] * 100))

    # ---------- varredura ----------
    def mesa(self):
        m = self.cfg['mesas'].get(int(self.cfg['mesa']))
        if not m or 'ini' not in m or 'fim' not in m:
            raise RuntimeError('mesa %s cm sem inicio/fim: clique em "Calcular varredura" ou grave as duas poses' % self.cfg['mesa'])
        return m

    def calcular(self):
        """MAO_DEITADA (28/11): inclinacao FIXA, a mais proxima de 0 (deitada) que de uma reta de 3,5 cm ou mais."""
        cm = int(self.cfg['mesa'])
        for inc in (0, -5, -10, -15, -20):
            for dz in (self.cfg['altura_cubo'], 0.035):
                z, q, faixas = cm / 100.0 + dz, PRONTA, []
                for k in range(53):
                    x = round(0.40 + 0.005 * k, 3)
                    nq = self.braco.ik(x, z, inc, q, extras=k % 6 == 0)
                    if nq is None:
                        continue
                    q = nq
                    if faixas and x - faixas[-1][1] < 0.006:
                        faixas[-1][1] = x
                    else:
                        faixas.append([x, x])
                a, b = max(faixas, key=lambda f: f[1] - f[0], default=(0, 0))
                if b - a >= 0.035:
                    self.cfg['mesas'][cm] = {'ini': [a, round(z, 4), inc], 'fim': [b, round(z, 4), inc]}
                    self.salvar()
                    self.anotar('mesa %d: mao a %d graus, ponta %.1f cm acima da mesa, x %.3f a %.3f' % (
                        cm, inc, dz * 100, a, b))
                    return
        raise RuntimeError('a mao deitada nao faz reta nessa altura')

    def ir_inicio(self):
        """Pronta -> acima do inicio (a maior folga que existir) -> desce reto."""
        x, z, inc = self.mesa()['ini']
        self.juntas(PRONTA)
        semente = self.braco.ik(x, z, inc, PRONTA)
        if semente is None:
            raise RuntimeError('inicio fora do alcance')
        for h in (self.cfg['subida'], 0.03, 0.02, 0.01, 0.0):
            for i in (inc, inc - 10, inc - 20, inc - 30, inc + 10):
                q = self.braco.ik(x - (0.02 if h == 0 else 0), z + h, i, semente)
                if q is None:
                    continue
                try:
                    self.braco.reta(q, (x, z, inc))
                except ValueError:
                    continue
                self.juntas(q)
                self.reta(x, z, inc)
                return
        self.anotar('sem descida reta ate o inicio: vou pelas juntas (a protecao de altura continua)')
        self.juntas(semente)

    def alinhar(self):
        self.r.apoio(self.cfg['mesa'] / 100.0)
        c = self.r.cubo_visto(0.6)
        if c is None:
            raise RuntimeError('a camera nao esta vendo o cubo')
        x, y = c
        m = self.cfg['mesas'].get(int(self.cfg['mesa']))
        if m and not m['ini'][0] - 0.02 <= x <= m['fim'][0] + 0.02:
            d = (x - m['fim'][0]) if x > m['fim'][0] else (x - m['ini'][0])
            raise RuntimeError('cubo %.0f cm %s demais: a varredura pega de %.0f a %.0f cm da frente do robo' % (
                abs(d) * 100, 'LONGE' if d > 0 else 'PERTO', (m['ini'][0] - 0.275) * 100, (m['fim'][0] - 0.275) * 100))
        self.anotar('cubo no lado y=%.1f cm: alinhando a plataforma' % (y * 100))
        self.plat(y)

    def pegar(self, fechar=True, alinhar=True):
        m = self.mesa()
        self.juntas(PRONTA)
        self.r.pinca(self.cfg['pinca_aberta'])
        if alinhar:
            self.alinhar()
        self.ir_inicio()
        self.anotar('varrendo')
        self.reta(*m['fim'])
        if not fechar:
            self.anotar('ENSAIO: nao fechei')
        else:
            self.r.pinca(self.cfg['pinca_fechada'])
        x, z, inc = m['fim']
        for h in (self.cfg['subida'], 0.03, 0.015):
            try:
                self.reta(x, z + h, inc)
                break
            except ValueError:
                continue
        self.juntas(PRONTA)
        if fechar:
            self.anotar('considero pego (sem verificacao)')

    def slot_livre(self):
        # GARRA_RAPIDA_VARREDURA: entre os livres, o mais perto de onde a plataforma esta
        s = yaml.safe_load(open(SLOTS))['slots']   # COR_E_ENTREGA: so os que a plataforma alcanca
        livres = [i for i, v in enumerate(self.cfg['ocupados']) if v is None and self.cfg['plat_min'] - 0.005
                  <= (s[i].get('y_plataforma') or 0.0) <= self.cfg['plat_max'] + 0.005]
        if livres:
            y = self.r.plat
            if y is None:
                return livres[0]
            return min(livres, key=lambda i: abs((s[i].get('y_plataforma') or 0.0) - y))
        raise RuntimeError('sem slot livre ao alcance: esvazie os slots ou calibre o lado')

    def guardar(self, n=None):
        n = self.slot_livre() if n is None else int(n)
        if self.cfg['ocupados'][n] is not None:
            raise RuntimeError('slot %d marcado como ocupado' % n)
        d = yaml.safe_load(open(SLOTS))
        s, sobe = d['slots'][n], float(d.get('subida_m', 0.04))
        q = s['juntas']
        x, z, inc = self.braco.pose(q)
        cima = self.braco.ik(x, z + sobe, inc, q)
        if cima is None:
            raise RuntimeError('nao ha ponto acima do slot')
        self.juntas(PRONTA)
        if s.get('y_plataforma') is not None:
            self.plat_slot(s['y_plataforma'])
        self.juntas(cima)
        self.reta(x, z, inc)
        self.r.pinca(self.cfg['pinca_aberta'])
        self.cfg['ocupados'][n] = time.strftime('%H:%M')
        self.salvar()
        self.reta(x, z + sobe, inc)
        self.juntas(PRONTA)
        self.anotar('cubo guardado no slot %d' % n)

    def pegar_e_guardar(self):
        self.slot_livre()
        t0 = time.monotonic()
        self.pegar()
        t1 = time.monotonic()
        antes = list(self.cfg['ocupados'])
        try:
            self.guardar()
        except Parado:
            raise
        except Exception as e:   # slot ainda nao marcado = o cubo continua nos dedos
            if self.cfg['ocupados'] == antes:
                raise RuntimeError('NA GARRA: %s' % e)
            raise
        self.anotar('TEMPO: pegar %.1f s, guardar %.1f s, ciclo %.1f s' % (
            t1 - t0, time.monotonic() - t1, time.monotonic() - t0))

    # ---------- deixar na mesa ----------
    def _slot(self, n):
        d = yaml.safe_load(open(SLOTS))
        s, sobe = d['slots'][n], float(d.get('subida_m', 0.04))
        x, z, inc = self.braco.pose(s['juntas'])
        cima = self.braco.ik(x, z + sobe, inc, s['juntas'])
        if cima is None:
            raise RuntimeError('nao ha ponto acima do slot')
        return s, cima, (x, z, inc), sobe

    def plat_slot(self, y):
        """SLOT_FORA: nunca descer ao lado do slot - se o curso calibrado nao chega, para aqui."""
        perto = min(max(y, self.cfg['plat_min']), self.cfg['plat_max'])
        if abs(perto - y) > 0.005:
            raise RuntimeError('o slot fica em %.1f cm e o curso calibrado vai de %.1f a %.1f: calibre o lado de novo' % (
                y * 100, self.cfg['plat_min'] * 100, self.cfg['plat_max'] * 100))
        self.plat(perto)

    def deixar(self):
        """Cubo ja nos dedos -> lado -> acima do ponto -> desce reto -> abre -> sobe reto -> pronta."""
        cm = int(self.cfg['mesa'])
        p = self.cfg['deixar'].get(cm)
        if not p:
            raise RuntimeError('mesa %d cm sem ponto de deixar' % cm)
        x, z, inc = p
        z += float(self.cfg.get('folga_deixar', 0.0))   # solta acima do ponto
        self.juntas(PRONTA)
        self.plat(float(self.cfg['y_deixar']))
        cima = None
        for h in (0.04, 0.03, 0.02, 0.01):
            q = self.braco.ik(x, z + h, inc, PRONTA)
            if q is None:
                continue
            try:
                self.braco.reta(q, (x, z, inc))
            except ValueError:
                continue
            cima = (q, h)
            break
        if cima is None:
            raise RuntimeError('nao ha descida reta ate o ponto de deixar da mesa %d' % cm)
        self.anotar('deixando na mesa %d cm' % cm)
        self.juntas(cima[0])
        self.reta(x, z, inc)
        self.r.pinca(self.cfg['pinca_aberta'])
        self.reta(x, z + cima[1], inc)
        self.juntas(PRONTA)
        self.anotar('cubo deixado na mesa %d cm' % cm)

    def tirar(self, n):
        """Tira o cubo do slot n e termina na pronta com ele nos dedos."""
        n = int(n)
        s, cima, pose, sobe = self._slot(n)
        if self.cfg['ocupados'][n] is None:
            self.anotar('AVISO: slot %d estava marcado como vazio' % n)
        self.juntas(PRONTA)
        self.r.pinca(self.cfg['pinca_aberta'])
        if s.get('y_plataforma') is not None:
            self.plat_slot(s['y_plataforma'])
        self.juntas(cima)
        self.reta(*pose)
        self.r.pinca(self.cfg['pinca_fechada'])
        self.reta(pose[0], pose[1] + sobe, pose[2])
        self.juntas(PRONTA)
        self.cfg['ocupados'][n] = None
        self.salvar()

    def tirar_e_deixar(self, n):
        if not self.cfg['deixar'].get(int(self.cfg['mesa'])):
            raise RuntimeError('mesa sem ponto de deixar')
        self.tirar(n)
        self.deixar()

    # ---------- pedidos da tela ----------
    def acao(self, a, v):
        c = self.cfg
        if a == 'parar':
            self.parar.set()
            return 'PARAR enviado'
        if not self.trava.acquire(blocking=False):
            return 'ocupado: %s (aperte PARAR)' % self.fazendo
        if a in ('mesa', 'gravar', 'gravar_deixar', 'ajuste', 'esvaziar'):
            try:
                if a == 'mesa':
                    c['mesa'] = int(v['cm'])
                    self.r.apoio(c['mesa'] / 100.0)
                elif a == 'gravar':
                    p = [round(n, 4) for n in self.pose_atual()]
                    c['mesas'].setdefault(int(c['mesa']), {})[v['qual']] = p
                elif a == 'gravar_deixar':
                    c['deixar'][int(c['mesa'])] = [round(n, 4) for n in self.pose_atual()]
                    if self.r.plat is not None:
                        c['y_deixar'] = round(self.r.plat, 4)
                elif a == 'ajuste':
                    if v['chave'] not in ('pinca_aberta', 'pinca_fechada', 'vel_reta'):
                        return 'ajuste desconhecido'
                    lo, hi = (0.01, 0.12) if v['chave'] == 'vel_reta' else (40.0, 100.0)
                    c[v['chave']] = min(hi, max(lo, float(v['valor'])))
                else:
                    c['ocupados'] = [None, None, None]
                self.salvar()
                return 'ok'
            except (RuntimeError, ValueError, KeyError) as e:
                return 'erro: %s' % e
            finally:
                self.trava.release()

        def passo():
            x, z, i = self.pose_atual()
            return x + float(v.get('dx', 0)), z + float(v.get('dz', 0)), i + float(v.get('di', 0))

        def junta():
            q = self.r.juntas()
            q[int(v['j'])] += math.radians(float(v['d']))
            self.juntas(q)

        tarefas = {
            'pulso': lambda: self.r.pulso_plat(int(v['cmd']) if int(v['cmd']) in (-2, -1, 1, 2) else 0,
                                               min(1.0, float(v['s'])), self.parar),
            'limite': lambda: self.limite(v['lado']), 'usar_camera': self.usar_camera,
            'passo': lambda: self.reta(*passo()), 'junta': junta, 'pronta': lambda: self.juntas(PRONTA),
            'pinca': lambda: self.r.pinca(c['pinca_aberta'] if v['v'] == 'abrir' else c['pinca_fechada']),
            'plat': lambda: self.plat(float(v['y'])), 'alinhar': self.alinhar, 'calcular': self.calcular,
            'ir_inicio': self.ir_inicio, 'ir_fim': lambda: self.reta(*self.mesa()['fim']),
            'ensaio': lambda: self.pegar(fechar=False, alinhar=False), 'pegar': self.pegar,
            'deixar': self.deixar, 'tirar_deixar': lambda: self.tirar_e_deixar(v['n']),
            'guardar': lambda: self.guardar(v.get('n')), 'pegar_guardar': self.pegar_e_guardar}
        if a not in tarefas:
            self.trava.release()
            return 'acao desconhecida'
        self.parar.clear()
        self.fazendo, self.ultimo = a, None

        def rodar():
            try:
                if 'id' in v:
                    self.r.alvo([v['id']])
                tarefas[a]()
                self.ultimo = [a, True, 'ok']
                self.anotar(a + ': ok')
            except Exception as e:   # tudo vai para a tela; o proximo pedido continua valendo
                self.ultimo = [a, False, str(e)]
                self.anotar('%s: ERRO: %s' % (a, e))
            finally:
                if 'id' in v:
                    self.r.alvo([])
                self.fazendo = None
                self.trava.release()
        threading.Thread(target=rodar, daemon=True).start()
        return a + '...'

    def estado(self):
        s = dict(cfg=self.cfg, fazendo=self.fazendo, log=self.log[::-1], plat=self.r.plat, fps=self.r.fps(), tag=self.r.tag_plat(), ultimo=self.ultimo, cubo=self.r.cubo_agora(),
                 simulado=isinstance(self.r, Simulado))
        try:
            q = self.r.juntas()
            s.update(juntas=[round(math.degrees(a), 1) for a in q], pose=self.braco.pose(q))
        except RuntimeError as e:
            s['sem_garra'] = str(e)
        return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--simular', action='store_true')
    ap.add_argument('--porta', type=int, default=8092)
    a = ap.parse_args()
    if a.simular:
        global ARQ
        ARQ = '/tmp/varredura_simulada.yaml'
    app = App(Simulado() if a.simular else Real())
    pagina = os.path.join(AQUI, 'varredura_web.html')

    class H(BaseHTTPRequestHandler):
        def log_message(self, *x):
            pass

        def _ok(self, corpo, tipo='application/json'):
            b = corpo.encode()
            self.send_response(200)
            self.send_header('Content-Type', tipo + '; charset=utf-8')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            if self.path == '/':
                self._ok(open(pagina, encoding='utf-8').read(), 'text/html')
            elif self.path == '/estado':
                self._ok(json.dumps(app.estado()))
            else:
                self.send_error(404)

        def do_POST(self):
            # so a propria pagina: pedido JSON de outra origem exigiria preflight, que nao respondemos
            if 'application/json' not in self.headers.get('Content-Type', ''):
                return self.send_error(403)
            d = json.loads(self.rfile.read(int(self.headers.get('Content-Length', 0))) or b'{}')
            self._ok(json.dumps({'msg': app.acao(self.path.strip('/'), d)}))

    srv = ThreadingHTTPServer(('127.0.0.1', a.porta), H)
    print('Varredura em http://localhost:%d%s' % (a.porta, ' (SIMULADO)' if a.simular else ''), flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        app.parar.set()


if __name__ == '__main__':
    main()
