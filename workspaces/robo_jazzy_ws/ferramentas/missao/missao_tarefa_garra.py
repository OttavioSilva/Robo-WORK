#!/usr/bin/env python3
"""MISSAO_TAREFA_GARRA (26/11): executa a tarefa dos juizes (YAML @Work) com a garra, UM CUBO POR VEZ.

Para cada cubo pedido (origem != destino): vai a mesa de origem, para a `folga_cm` da mesa, identifica o ID pela
camera, tenta pegar (ate `tentativas`); se nao pegar, SIMULA que pegou e segue. Vai ao destino e solta
(/entregar_cubo) se a garra terminou a pegada; se a pegada foi simulada, so para `pausa_s` (simula a entrega).
No fim vai ao FINISH. Navegacao no dominio 0 (/ir_para_area); garra e camera no dominio 42.

Uso: python3 missao_tarefa_garra.py tarefa.yaml [--altura-cm 15] [--folga-cm 7] [--so-plano]
"""
import argparse
import os
import sys
import time

import yaml

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts'))
from executor_prova import ler_tarefa, montar_plano, posicoes_conhecidas, resolver_areas  # noqa: E402
from missao_identificar import olhar  # noqa: E402
from pegar_cubo_missao import pegar, definir_apoio  # noqa: E402
from avanco_fino import avancar  # noqa: E402
from alinhar_simples import alinhar, medir_reta  # noqa: E402
from missao_mesas import avisar  # noqa: E402

AREAS = os.path.expanduser('~/mapas/service_areas.yaml')
DOM_GARRA = 42


def entregar(x, z, timeout=90.0):
    """Solta o cubo dos dedos em (x, z) de robo_base pelo pegar_cubo (/entregar_cubo). -> texto da resposta."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from geometry_msgs.msg import Point
    from std_msgs.msg import String
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=DOM_GARRA)
    no = rclpy.create_node('missao_entregar', context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(no)
    res = []
    pub = no.create_publisher(Point, '/entregar_cubo', 10)
    no.create_subscription(String, '/entregar_cubo/resultado', lambda m: res.append(m.data), 10)
    try:
        fim = time.monotonic() + 8
        while time.monotonic() < fim and pub.get_subscription_count() == 0:
            ex.spin_once(timeout_sec=0.1)
        if pub.get_subscription_count() == 0:
            return 'falhou: pegar_cubo nao esta rodando'
        for _ in range(10):
            ex.spin_once(timeout_sec=0.1)
        pub.publish(Point(x=float(x), y=0.0, z=float(z)))
        fim = time.monotonic() + timeout
        while time.monotonic() < fim and not res:
            ex.spin_once(timeout_sec=0.1)
        return res[0] if res else 'sem resposta'
    finally:
        ex.shutdown()
        no.destroy_node()
        rclpy.shutdown(context=ctx)


def cor_camera(cubo, segundos=1.0):
    """COR_E_ENTREGA: cor mais lida em /camera/tags_cores para o cubo, ou None."""
    import json
    from collections import Counter
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=DOM_GARRA)
    no = rclpy.create_node('missao_cor', context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(no)
    votos = Counter()
    msgs = []
    def ao(m):
        msgs.append(1)
        votos.update([c for c in [json.loads(m.data).get(str(cubo))] if c])
    no.create_subscription(String, '/camera/tags_cores', ao, 10)
    fim, primeira = time.monotonic() + 8.0, False   # COR_FIRME: ate 8 s pela 1a mensagem
    while time.monotonic() < fim:
        if msgs and not primeira:
            primeira, fim = True, time.monotonic() + segundos
        if sum(votos.values()) >= 8:
            break
        ex.spin_once(timeout_sec=0.1)
    ex.shutdown()
    no.destroy_node()
    rclpy.shutdown(context=ctx)
    if votos:
        return votos.most_common(1)[0][0]
    return 'SEM_COR' if len(msgs) >= 10 else None


def caixas_camera(segundos=2.0):
    """COR_CAIXAS (28/11): cores de caixa vistas em pelo menos metade das leituras, esquerda -> direita."""
    import json
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=DOM_GARRA)
    no = rclpy.create_node('missao_caixas', context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(no)
    lidas = []
    no.create_subscription(String, '/camera/caixas', lambda x: lidas.append(json.loads(x.data)), 10)
    fim, primeira = time.monotonic() + 8.0, False   # COR_FIRME: ate 8 s pela 1a mensagem
    while time.monotonic() < fim:
        if lidas and not primeira:
            primeira, fim = True, time.monotonic() + segundos
        ex.spin_once(timeout_sec=0.1)
    ex.shutdown()
    no.destroy_node()
    rclpy.shutdown(context=ctx)
    xs = {}
    for leitura in lidas:
        for d in leitura:
            xs.setdefault(d['cor'], []).append(d['x'])
    return sorted((c for c, v in xs.items() if len(v) >= max(3, len(lidas) / 2)), key=lambda c: sum(xs[c]) / len(xs[c]))


def x_cubos(segundos=4.0):
    """TELA_CUBOS (28/11): {id: x na imagem} lido de /camera/tags_x."""
    import json
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=DOM_GARRA)
    no = rclpy.create_node('missao_posicoes', context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(no)
    xs = {}
    no.create_subscription(String, '/camera/tags_x',
                           lambda x: xs.update({int(k): v for k, v in json.loads(x.data).items()}), 10)
    fim = time.monotonic() + segundos
    inicio_x = None
    while time.monotonic() < fim:   # TELA_CUBOS: a descoberta demora; junta 0,5 s apos a 1a leitura
        if xs and inicio_x is None:
            inicio_x = time.monotonic()
            fim = min(fim, inicio_x + 0.5)
        ex.spin_once(timeout_sec=0.1)
    ex.shutdown()
    no.destroy_node()
    rclpy.shutdown(context=ctx)
    return xs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('tarefa')
    ap.add_argument('--altura-cm', type=float, default=15.0)
    ap.add_argument('--folga-cm', type=float, default=7.0)
    ap.add_argument('--tentativas', type=int, default=2)
    ap.add_argument('--pausa-s', type=float, default=4.0)
    ap.add_argument('--entrega-x', type=float, default=0.445)
    ap.add_argument('--timeout', type=float, default=300.0)
    # RESILIENTE (26/11 noite): ciclo rapido da garra, nunca trava, sempre termina no FINISH
    ap.add_argument('--timeout-garra', type=float, default=25.0, help='s por tentativa de pegada')
    ap.add_argument('--tempo-garra', type=float, default=40.0, help='s no total para pegar (todas as tentativas)')
    ap.add_argument('--margem-finish', type=float, default=90.0, help='s: se sobrar menos que isso, vai ao FINISH')
    ap.add_argument('--simular-falha-garra', action='store_true', help='teste: toda chamada da garra da erro')
    ap.add_argument('--eventos', default=os.path.expanduser('~/logs/missao_eventos.jsonl'))
    ap.add_argument('--so-plano', action='store_true')
    ap.add_argument('--sem-manipulacao', action='store_true', help='SO_NAVEGACAO (28/11): identifica, espera --pausa-s e segue')
    ap.add_argument('--garra', choices=('auto', 'varredura', 'moveit'), default='auto',
                    help='auto = varredura se a tela :8092 estiver pronta; senao a coleta antiga')
    ap.add_argument('--sem-localizar', action='store_true', help='nao conferir a posicao antes de cada trecho')
    # TESTE_MESA (26/11 noite): sem yaml dos juizes: START -> mesa -> pega o cubo -> FINISH (tarefa = 'teste')
    ap.add_argument('--teste-mesa', default='WS01')
    ap.add_argument('--teste-cubo', type=int, default=0, help='0 = o cubo que a camera vir')
    ap.add_argument('--teste-min', type=float, default=6.0)
    a = ap.parse_args()
    cad = (yaml.safe_load(open(AREAS)) or {}).get('service_areas') or {}
    if a.tarefa == 'teste':
        t = {'id': 'TESTE', 'minutos': a.teste_min}
        mapa = {a.teste_mesa: a.teste_mesa}
        passos = [('ir', a.teste_mesa), ('pegar', a.teste_mesa, [a.teste_cubo]), ('ir', 'FINISH')]
    else:
        t = ler_tarefa(a.tarefa)
        mapa = resolver_areas(t, cad)
        passos = montar_plano(t, posicoes_conhecidas(), capacidade=1)
        olhar_em = (yaml.safe_load(open(a.tarefa)) or {}).get('reconhecer') or []
        if olhar_em:   # RECONHECER_MESA (28/11): so ir, olhar e voltar; nunca usa o braco
            a.sem_manipulacao = True
            passos = []
            for area in (str(x).upper() for x in olhar_em):
                m = mapa.get(area, area.replace('_', '').replace('WS', 'WS0') if len(area) < 5 else area)
                passos += [('ir', m), ('pegar', m, [0])]
            passos.append(('ir', 'FINISH'))
    print('Tarefa %s: %s' % (t['id'], ', '.join('%s->%s' % k_v for k_v in mapa.items())))
    for i, p in enumerate(passos, 1):
        print('%2d. %s' % (i, ('ir ate %s' % p[1]) if p[0] == 'ir' else '%s %s em %s' % (p[0], p[2], p[1])))
    falta = sorted({p[1] for p in passos if p[1] != 'FINISH' and p[1] not in cad})
    if falta:
        sys.exit('!!! mesas fora do mapa: %s' % falta)
    if a.so_plano:
        return 0

    import rclpy
    from geometry_msgs.msg import TwistStamped
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C vira KeyboardInterrupt: o finally ainda vai ao FINISH
    no = rclpy.create_node('missao_tarefa_garra')
    pub = no.create_publisher(String, '/ir_para_area', 10)
    res, scans = [], []
    no.create_subscription(String, '/ir_para_area/resultado', lambda m: res.append(m.data), 10)
    no.create_subscription(LaserScan, '/scan_front', scans.append, qos_profile_sensor_data)
    pub_vel = no.create_publisher(TwistStamped, '/cmd_vel', 10)
    alt = lambda m: float((cad.get(m) or {}).get('table', {}).get('height', a.altura_cm / 100.0))   # ALTURA_POR_MESA
    print('Alturas: %s | folga na mesa: %.0f cm' % ({m: alt(m) for m in sorted({p[1] for p in passos if p[1] in cad})}, a.folga_cm))

    ultimo = ['']

    def ir(area):
        t0 = time.monotonic()
        while pub.get_subscription_count() == 0 and time.monotonic() - t0 < 15:
            rclpy.spin_once(no, timeout_sec=0.2)
        for _ in range(10):
            rclpy.spin_once(no, timeout_sec=0.1)
        if not a.sem_localizar:   # LOCALIZAR (27/11): antes de partir, se o laser nao bate no mapa, acha a posicao
            try:
                import subprocess
                r = subprocess.run([sys.executable, os.path.join(AQUI, 'localizar.py'), '--girar', '--bom', '0.6'],
                                   capture_output=True, text=True, timeout=min(70.0, max(10.0, restante() - a.margem_finish)))
                fim_ = (r.stdout.strip().splitlines() or ['LOCALIZAR: sem resposta'])
                for ln in [x for x in fim_ if x.startswith('LOCALIZAR')][-2:]:
                    evento('OK' if ' OK ' in ln else 'AVISO', ln)
            except Exception as e:   # noqa: BLE001  a localizacao nunca para a missao
                evento('AVISO', 'LOCALIZAR falhou: %s' % e)
        res.clear()
        pub.publish(String(data=area))
        print('\n>>> indo para %s ...' % area, flush=True)
        t0 = time.monotonic()
        while time.monotonic() - t0 < a.timeout:
            rclpy.spin_once(no, timeout_sec=0.2)
            r = next((x for x in res if x.split()[0] == area), None)
            if r:
                ultimo[0] = r
                print('<<< ' + r, flush=True)
                return r.split()[1] == 'SUCESSO'
        print('<<< %s sem resposta em %.0f s' % (area, a.timeout))
        return False

    import json
    def evento(tipo, texto):
        """EVENTOS: uma linha JSON por evento, lida pelo painel (painel_robo.py)."""
        print('[%s] %s' % (tipo, texto), flush=True)
        try:
            with open(a.eventos, 'a') as f:
                f.write(json.dumps({'t': time.time(), 'tipo': tipo, 'texto': texto}) + '\n')
        except OSError:
            pass

    limite = 60.0 * float(t.get('minutos') or 10)
    inicio, log, na_garra = time.monotonic(), [], {}   # na_garra: id -> 'real' | 'simulado'
    garra_mudas = [0]   # sem_resposta seguidas; 2 = desisto da garra (so identifico)
    restante = lambda: limite - (time.monotonic() - inicio)
    evento('INICIO', 'tarefa %s, %d passos, limite %.0f s' % (t['id'], len(passos), limite))

    import garra_varredura as GV   # GARRA_VARREDURA (28/11)
    usa_v, motivo = (False, 'pedido --garra moveit') if a.garra == 'moveit' else GV.pronta()
    if a.garra == 'varredura':
        usa_v = True
    evento('GARRA', 'garra: VARREDURA (tela :8092)' if usa_v else 'garra: coleta antiga (varredura fora: %s)' % motivo)
    slots_cubo = {}   # id -> slot onde foi guardado ('garra' = ficou nos dedos)

    def identificado(cubo, mesa, extra='', tela=True):
        """COR_E_ENTREGA: cor do arquivo da tarefa; sem ela, a que a camera ve."""
        # COR_PELA_CAMERA (28/11): era cores_tarefa.get(cubo) or cor_camera(cubo)
        try:
            vista = cor_camera(cubo, 2.0)
        except Exception as e:
            vista = None
            evento('AVISO', 'leitura de cor falhou: %s' % e)
        sem_cor = vista == 'SEM_COR'
        if sem_cor:
            vista = None
        pedida = cores_tarefa.get(cubo)
        cor = vista or pedida
        if vista and pedida and vista != pedida:
            evento('AVISO', 'cubo %d: camera ve %s, o arquivo diz %s (usei a camera)' % (cubo, vista, pedida))
        fonte = 'camera' if vista else 'arquivo' if pedida else 'nao lida'
        if cor is None and sem_cor:
            cor, fonte = 'RED', 'deduzida: nao li azul'
        nome, tom = {'RED': ('VERMELHO', '#d32f2f'), 'BLUE': ('AZUL', '#1565c0')}.get(cor, ('cor?', '#616161'))
        evento('CUBO', 'cubo %d %s IDENTIFICADO na %s (cor: %s)' % (cubo, nome, mesa, fonte))
        if tela:   # TELA_CUBOS
            avisar('CUBO %d %s' % (cubo, nome), 'na %s%s' % (mesa, extra), tom)
        return nome

    cores_tarefa = {}
    if a.tarefa != 'teste':
        for o in (yaml.safe_load(open(a.tarefa)) or {}).get('objects') or []:
            if isinstance(o, dict) and o.get('color'):
                cores_tarefa[int(o['id'])] = str(o['color']).upper()

    def andar(frente, lado):
        """Ajuste curto do robo, em pulsos: primeiro de lado (se o LiDAR mostrar folga), depois frente/tras."""
        import math
        def pulso(vx, vy, s_):
            fim = time.monotonic() + s_
            try:
                while time.monotonic() < fim:
                    m = TwistStamped()
                    m.header.stamp, m.header.frame_id = no.get_clock().now().to_msg(), 'base_link'
                    m.twist.linear.x, m.twist.linear.y = vx, vy
                    pub_vel.publish(m)
                    time.sleep(0.04)
            finally:
                for _ in range(6):
                    m = TwistStamped()
                    m.header.stamp, m.header.frame_id = no.get_clock().now().to_msg(), 'base_link'
                    pub_vel.publish(m)
                    time.sleep(0.04)
        if abs(lado) > 0.01:
            scans.clear()
            fim = time.monotonic() + 1.0
            while time.monotonic() < fim:
                rclpy.spin_once(no, timeout_sec=0.05)
            pts = [(GV.LIDAR_X + r * math.cos(sc.angle_min + i * sc.angle_increment),
                    r * math.sin(sc.angle_min + i * sc.angle_increment))
                   for sc in scans[-3:] for i, r in enumerate(sc.ranges) if 0.15 < r < 1.0]
            if scans and GV.lado_livre(pts, lado):
                pulso(0.0, math.copysign(0.08, lado), min(2.8, abs(lado) / 0.055))
            else:
                evento('AVISO', 'nao ajusto de lado: sem folga ou sem LiDAR')
        if abs(frente) > 0.01:
            if frente < 0:
                pulso(-0.10, 0.0, min(1.4, -frente / 0.10 + 0.1))
            else:   # para a frente so ate 6 cm da mesa, pelo LiDAR
                avancar(no, pub_vel, 0.0, scans, folga_alvo=max(0.06, a.folga_cm / 100.0 - frente),
                        log=lambda x: evento('ALINHAR', x.strip()))

    def passo_garra(acao, mesa, cubo):
        if a.sem_manipulacao:   # SO_NAVEGACAO (28/11): sem garra; so identifica o cubo e espera
            if acao == 'pegar':
                try:
                    vistos, _ = olhar(DOM_GARRA, [cubo if cubo else -1], 5.0)
                except Exception as e:
                    vistos = {}
                    evento('AVISO', 'camera falhou: %s' % e)
                # RECONHECER_MESA (28/11): sem numero pedido, identifica todos (menos etiquetas do robo)
                todos = [cubo] if cubo else sorted(k for k, q in vistos.items() if q >= 3 and k not in (11, 256))
                try:   # TELA_CUBOS: da esquerda para a direita
                    xs = x_cubos() if todos else {}
                except Exception as e:
                    xs = {}
                    evento('AVISO', 'sem a posicao dos cubos: %s' % e)
                colunas = []
                for c in sorted(todos, key=lambda k: (xs.get(k, 1e9), k)):
                    if vistos.get(c, 0) >= 3:
                        colunas.append('%d:%s' % (c, identificado(c, mesa, tela=False)))
                    else:
                        evento('AVISO', 'cubo %d NAO visto na %s' % (c, mesa))
                if colunas:
                    import subprocess
                    subprocess.Popen([sys.executable, os.path.join(AQUI, 'aviso_cubos.py'), mesa] + colunas,
                                     stderr=subprocess.DEVNULL, start_new_session=True)
                if not todos:
                    evento('AVISO', 'nenhum cubo visto na %s' % mesa)
                try:   # COR_CAIXAS
                    nomes = [{'RED': 'VERMELHA', 'BLUE': 'AZUL'}[k] for k in caixas_camera()]
                    if nomes:   # AVISO_CAIXAS (28/11)
                        import subprocess
                        subprocess.Popen([sys.executable, os.path.join(AQUI, 'aviso_caixas.py'), mesa] + nomes,
                                         stderr=subprocess.DEVNULL, start_new_session=True)
                    if nomes:
                        evento('CAIXA', 'na %s, da esquerda para a direita: %s' % (mesa, ', '.join(nomes)))
                    else:
                        evento('AVISO', 'nenhuma caixa vista na %s' % mesa)
                except Exception as e:
                    evento('AVISO', 'leitura das caixas falhou: %s' % e)
            evento('ESPERA', '%s em %s: espero %.0f s (sem manipulacao)' % (acao, mesa, a.pausa_s))
            time.sleep(a.pausa_s)
            log.append((acao, mesa, '%d: so navegacao' % (cubo or -1)))
            return
        if a.simular_falha_garra and (acao == 'pegar' or na_garra.get(cubo) == 'real'):
            na_garra.pop(cubo, None)
            raise RuntimeError('falha simulada da garra (%s)' % acao)
        if usa_v and not (a.simular_falha_garra):
            cm = int(round(alt(mesa) * 100))
            if acao == 'pegar':
                definir_apoio(DOM_GARRA, alt(mesa))
                vistos, _ = olhar(DOM_GARRA, [cubo if cubo else -1], 1.5)   # GARRA_RAPIDA_VARREDURA
                if not cubo:   # GARRA_MAX: qualquer numero (menos as etiquetas do proprio robo)
                    vistos = {k: v for k, v in vistos.items() if k not in (11, 256)}
                    cubo = max(vistos, key=vistos.get) if vistos else -1
                if vistos.get(cubo, 0) < 3:
                    evento('PULADO', 'cubo %d NAO visto na %s' % (cubo, mesa))
                    log.append(('pegar', mesa, '%d: PULADO (nao_visto)' % cubo))
                    return
                identificado(cubo, mesa, ': pegando')
                if 'garra' in slots_cubo.values():
                    evento('PULADO', 'cubo %d: a garra ainda esta com um cubo' % cubo)
                    return
                try:
                    r, slot = GV.pegar(cubo, cm, andar, lambda x: evento('GARRA', x),
                                       timeout=min(100.0, max(20.0, restante() - a.margem_finish)))
                finally:
                    ok_b, txt_b = GV.braco_recolhido()
                    if not ok_b:
                        evento('ERRO', 'braco NAO confirmou a posicao pronta: %s' % txt_b)
                if r == 'ok' and slot is not None:
                    slots_cubo[cubo] = slot
                    evento('OK', 'cubo %d guardado no slot %d' % (cubo, slot))
                elif r == 'na_garra':
                    slots_cubo[cubo] = 'garra'
                    evento('AVISO', 'cubo %d nao foi para o slot: vou entregar direto da garra' % cubo)
                else:
                    evento('PULADO', 'cubo %d: %s' % (cubo, r))
                log.append(('pegar', mesa, '%d: %s' % (cubo, r)))
            else:
                if not cubo and slots_cubo:   # GARRA_MAX
                    cubo = next(iter(slots_cubo))
                slot = slots_cubo.pop(cubo, None)
                r = 'simulado (nao foi pego)' if slot is None else GV.deixar(slot, cm)
                GV.braco_recolhido()
                evento('OK' if r == 'ok' else 'PULADO', 'entrega do cubo %d em %s: %s' % (cubo, mesa, r))
                log.append(('soltar', mesa, '%d: %s' % (cubo, r)))
            return
        if acao == 'pegar':
            definir_apoio(DOM_GARRA, alt(mesa))
            vistos, _ = olhar(DOM_GARRA, [cubo if cubo else -1], 6.0)
            if not cubo:   # TESTE_MESA: qualquer cubo visto
                cubo = max(vistos, key=vistos.get) if vistos else -1
                evento('CAMERA', 'tags vistas: %s' % dict(vistos) if vistos else 'camera nao viu nenhuma tag')
            if vistos[cubo] >= 3:
                identificado(cubo, mesa, ': pegando')
            else:
                evento('AVISO', 'cubo %d NAO visto na %s' % (cubo, mesa))
            if garra_mudas[0] >= 2:
                r = 'garra desligada (sem resposta 2x)'
            elif vistos[cubo] < 3:
                r = 'nao_visto'
            else:
                evento('GARRA', 'pegando cubo %d (%d tentativas, max %.0f s)' % (cubo, a.tentativas, a.tempo_garra))
                r = pegar(DOM_GARRA, cubo, a.tentativas, timeout=a.timeout_garra, total=a.tempo_garra,
                          log=lambda x: evento('GARRA', x.strip()))
                garra_mudas[0] = garra_mudas[0] + 1 if r == 'sem_resposta' else 0
            if r == 'sem_confirmacao':
                na_garra[cubo] = 'real'
                evento('OK', 'cubo %d: garra terminou a pegada (sem sensor)' % cubo)
                log.append(('pegar', mesa, '%d: garra terminou (sem confirmacao)' % cubo))
            else:
                na_garra[cubo] = 'simulado'
                evento('PULADO', 'cubo %d: pegada pulada (%s), sigo' % (cubo, r))
                log.append(('pegar', mesa, '%d: PULADO (%s)' % (cubo, r)))
        else:   # soltar
            modo = na_garra.pop(cubo, 'simulado')
            if modo == 'real':
                txt = entregar(a.entrega_x, alt(mesa) + 0.021, timeout=30.0)
                evento('OK' if txt.split()[:1] == ['ok'] else 'ERRO', 'entrega do cubo %d em %s: %s' % (cubo, mesa, txt))
                log.append(('soltar', mesa, '%d: %s' % (cubo, txt)))
            else:
                evento('PULADO', 'entrega do cubo %d em %s simulada' % (cubo, mesa))
                time.sleep(a.pausa_s)
                log.append(('soltar', mesa, '%d: SIMULADO' % cubo))

    try:
        for p in passos:
            if p[0] == 'ir' and p[1] == 'FINISH':
                break   # o FINISH e feito no finally
            if restante() < a.margem_finish:
                evento('RELOGIO', 'restam %.0f s: vou direto ao FINISH' % restante())
                break
            try:
                if p[0] == 'ir':
                    ok = ir(p[1])
                    perto = False
                    if not ok and 'encosto' in ultimo[0]:   # ALINHAR_SIMPLES: chegou, so o encosto nao viu a face
                        scans.clear()
                        fim = time.monotonic() + 1.2
                        while time.monotonic() < fim:
                            rclpy.spin_once(no, timeout_sec=0.05)
                        m = medir_reta(scans)
                        perto = m is not None and m[1] < 0.60
                        if perto:
                            evento('AVISO', 'encosto do alinhador falhou, mas a mesa esta a %.0f cm: alinho simples' % (100 * m[1]))
                    log.append(('ir', p[1], 'SUCESSO' if ok else 'PERTO' if perto else 'FALHOU'))
                    if ok or perto:
                        evento('NAV', 'cheguei em %s' % p[1])
                        alinhar(no, pub_vel, scans, log=lambda x: evento('ALINHAR', x.strip()))
                        avancar(no, pub_vel, 0.0, scans, folga_alvo=a.folga_cm / 100.0,
                                log=lambda x: evento('ALINHAR', x.strip()))
                    else:
                        evento('ERRO', 'nao cheguei em %s (%s): pulo esta mesa' % (p[1], ultimo[0]))
                    continue
                passo_garra(p[0], p[1], p[2][0])
            except Exception as e:   # noqa: BLE001  nada aqui pode parar a missao
                evento('ERRO', '%s %s: %s: %s -> pulado' % (p[0], p[1], type(e).__name__, e))
                log.append((p[0], p[1], 'ERRO %s' % e))
    except BaseException as e:   # Ctrl+C tambem cai aqui
        evento('ERRO', 'missao interrompida (%s): vou ao FINISH' % type(e).__name__)
    finally:
        for n in range(2):
            try:
                ok = ir('FINISH')
            except Exception as e:   # noqa: BLE001
                evento('ERRO', 'FINISH: %s' % e)
                ok = False
            evento('FIM' if ok else 'ERRO', 'FINISH %s' % ('SUCESSO' if ok else 'FALHOU (tentativa %d)' % (n + 1)))
            log.append(('ir', 'FINISH', 'SUCESSO' if ok else 'FALHOU'))
            if ok:
                break
    print('\n===== RESUMO (%.0f s, limite da prova %.0f s) =====' % (time.monotonic() - inicio, limite))
    for acao, mesa, txt in log:
        print('  %-6s %-6s %s' % (acao, mesa, txt))
    no.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
