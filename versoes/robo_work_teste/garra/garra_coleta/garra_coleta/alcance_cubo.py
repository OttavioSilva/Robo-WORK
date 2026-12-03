#!/usr/bin/env python3
"""Decide se a garra alcanca o cubo visto pela camera; se nao alcanca, manda a base se mexer.

Recebe a posicao do cubo (geometry_msgs/Point em /cubo_detectado, frame robo_base: X frente,
Y esquerda, Z cima, em metros) e confere se ela esta na JANELA DE COLETA medida na garra real:
  - X entre X_MIN e X_MAX (cubo no chao; 0.40-0.49 com a calibracao de 2026-11-16);
  - Y a ate Y_TOLERANCIA do plano da garra (o braco e planar, Y_PLANO).

  dentro da janela -> publica o Point em /pegar_cubo (o pegar_cubo.py pega o cubo);
  fora da janela   -> publica geometry_msgs/Pose2D em /robo/mover com o deslocamento RELATIVO
                      que a base deve fazer (frame robo_base atual) para o cubo cair no centro
                      da janela (o ajuste_base.py executa). Depois de mandar a base, ignora a
                      camera ate chegar /robo/mover/resultado (no maximo --espera s) e mais
                      --assentar s, para medir de novo com o robo ja parado.

So age DURANTE UMA COLETA: o executor_prova.py do robo (--garra), ja parado na mesa, publica
std_msgs/String em /coleta/pedido; este script ajusta a base e chama a garra ate pegar, e responde
em /coleta/resultado: 'ok' ou 'falhou: motivo' (desiste apos --max-ajustes ajustes da base ou
--max-pegadas tentativas da garra). Fora de uma coleta, as deteccoes sao ignoradas: o robo NAO se
mexe sozinho enquanto navega. --sempre-ativo desliga essa trava (so para testes).

Pose2D em /robo/mover:
  padrao (base holonomica): x, y = quanto andar para frente/esquerda; theta = 0.
  --girar (base diferencial): primeiro gira theta (rad, anti-horario) no lugar, depois anda x
                              para frente; y = 0.

Se a garra for recalibrada ou mudar de lugar, atualize X_MIN, X_MAX e Y_PLANO.

Com --plataforma (o coleta.launch.py liga junto com o plataforma_y.py): o Y e resolvido pela
plataforma do eixo Y, nao pela base. Cubo com X na janela e Y fora do plano da garra, mas dentro do
curso da plataforma (PLATAFORMA_Y_MIN..MAX) -> publica o y do cubo em /garra/plataforma_y/alvo,
MEMORIZA o cubo e, quando a plataforma responde "ok y=...", manda esse cubo para /pegar_cubo sem
precisar ve-lo de novo (com a garra alinhada, a base dela tapa o cubo da camera). O plano da garra
passa a ser o y da plataforma. Fora da janela em X, a base so anda para frente/tras (y = 0).

Fluxo:
  terminal 1: ros2 launch ... garra_real.launch.py
  terminal 2: ros2 run garra_coleta pegar_cubo                              (escuta /pegar_cubo)
  terminal 3: ros2 run garra_coleta alcance_cubo
  terminal 3b: ros2 run garra_coleta ajuste_base                         (move a base do robo)
  terminal 4: ros2 run garra_coleta camera_cubo --topico /cubo_detectado

Com o no cube_vision do repo niviton/-WORK (ros2_ws/src/cube_vision) no lugar do camera_cubo.py:
  ros2 run garra_coleta alcance_cubo --vision
  Le vision_msgs/Detection3DArray em /vision/cubes (frame camera_optical_frame) e converte para
  robo_base pelo TF; e preciso publicar robo_base -> camera_optical_frame (static_transform_publisher)
  e ter o pacote vision_msgs instalado (sudo apt install ros-$ROS_DISTRO-vision-msgs).
  Com varios cubos, usa o mais perto da base (menor X); --id escolhe um ID (cubo_<id>).

Teste sem camera:
  ros2 topic pub --once /cubo_detectado geometry_msgs/msg/Point "{x: 0.60, y: 0.05, z: 0.021}"
  ros2 topic echo /robo/mover
"""

import argparse
import json
import math
import re
import sys
import signal
import time

from geometry_msgs.msg import Point, Pose2D
from std_msgs.msg import Float64, Int32, Int32MultiArray, String

from garra_coleta import treino_pegada
import rclpy
from rclpy.executors import ExternalShutdownException

TOPICO_CUBO = '/cubo_detectado'
TOPICO_GARRA = '/pegar_cubo'
TOPICO_BASE = '/robo/mover'
TOPICO_RESULTADO = '/robo/mover/resultado'
TOPICO_GARRA_RES = '/pegar_cubo/resultado'
TOPICO_COLETA = '/coleta/pedido'          # do executor_prova.py (--garra) do robo
TOPICO_COLETA_RES = '/coleta/resultado'
TOPICO_PLATAFORMA_ALVO = '/garra/plataforma_y/alvo'
TOPICO_VISTO = '/cubo_visto'   # camera_cubo: cubo alvo a CADA quadro (so memoriza, nao dispara nada)
TOPICO_PLATAFORMA_RES = '/garra/plataforma_y/resultado'
# ALVO_IDS (25/11): IDs pedidos pelo executor -> camera_cubo (so mira neles); a camera devolve o ID
# do cubo alvo a cada quadro, e a coleta responde 'ok <id>' (o executor sabe qual cubo pegou).
TOPICO_ALVO_IDS = '/coleta/alvo_ids'
TOPICO_ALVO_ID = '/cubo_alvo_id'


def ids_do_pedido(texto):
    """ALVO_IDS: '{"area": "WS_1", "objetos": ["3", "7"]}' -> [3, 7]; sem objetos/invalido -> []."""
    try:
        dados = json.loads(texto)
    except (TypeError, ValueError):
        return []
    ids = []
    for o in (dados.get('objetos') or []) if isinstance(dados, dict) else []:
        try:
            ids.append(int(o))
        except (TypeError, ValueError):
            pass
    return ids


def resposta_ok(id_cubo):
    """ALVO_IDS: 'ok <id>' quando se sabe o ID; 'ok' se nao (o executor aceita os dois)."""
    return 'ok' if id_cubo is None else f'ok {int(id_cubo)}'


def id_aceito(id_cubo, ids):
    """ALVO_IDS: sem lista no pedido aceita qualquer cubo; com lista, so ID conhecido e pedido."""
    return not ids or (id_cubo is not None and id_cubo in ids)

# Janela de coleta no chao (robo_base, m). Calibracao de 2026-11-16: 0,40-~0,49 (pegada real em 0,465). Alem de -90 graus quase bateu no robo (2026-11-17): nao usar.
# 2026-11-21 (robo no chao): com a CORRECAO_X do pegar_cubo.py, a garra real so alcanca a partir de
# ~13,5 cm da borda (0.41): X_MIN 0.415 com folga. X_ALVO fixo em 17 cm (0.445), o ponto conferido na
# pegada e na entrega (antes era o meio da janela).
X_MIN = 0.415
X_MAX = 0.49
Y_PLANO = -0.029      # plano da garra (Y do TCP)
Y_TOLERANCIA = 0.015  # mesmo valor do aviso do camera_cubo.py
X_ALVO = 0.445
# Curso do plano da garra com a plataforma Y (os mesmos --y-min/--y-max do plataforma_y.py).
PLATAFORMA_Y_MIN = -0.147   # CURSO_DIREITA (26/11): era -0.103
PLATAFORMA_Y_MAX = 0.117
# TEMPORARIO (2026-11-21, garra com folga, inclinada para a esquerda): quando a plataforma vai para a
# DIREITA ate o cubo, os dedos chegam atrasados; o alvo passa do cubo por isto (m) para a direita. Indo para
# a esquerda, a folga ja fica do lado certo (sem compensacao). Voltar para 0.0 quando a garra for consertada.
FOLGA_DIREITA = 0.005


def x_com_folga(x, folga):
    """FOLGA_X (26/11): do lado de PERTO (ate 'folga' m antes de X_MIN) o comando fica travado em
    X_MIN (perto demais quase bate no robo). Do lado de longe vai a distancia real (ver alcanca)."""
    if X_MIN - folga <= x < X_MIN:
        return X_MIN
    return x


def alcanca(x, y, y_plano=Y_PLANO, folga=0.0):
    return X_MIN <= x <= X_MAX + folga and abs(y - y_plano) <= Y_TOLERANCIA


def x_na_janela(x, folga=0.0):
    return X_MIN <= x <= X_MAX + folga


def y_no_curso(y):
    return PLATAFORMA_Y_MIN <= y <= PLATAFORMA_Y_MAX


def deslocamento_holonomico(x, y):
    """Quanto a base anda (frente, esquerda) para o cubo ir para (X_ALVO, Y_PLANO)."""
    return Pose2D(x=x - X_ALVO, y=y - Y_PLANO, theta=0.0)


def deslocamento_girando(x, y):
    """Gira theta no lugar e depois anda x para frente, deixando o cubo em (X_ALVO, Y_PLANO).

    Girar theta leva o cubo de (r, phi) para (r, phi - theta). Para o Y final ser Y_PLANO:
    r * sin(phi - theta) = Y_PLANO. Depois, andar para frente so muda o X.
    """
    r = math.hypot(x, y)
    if r <= abs(Y_PLANO):
        return None   # cubo em cima do centro da base: nao ha giro que resolva
    phi = math.atan2(y, x)
    theta = phi - math.asin(Y_PLANO / r)
    x_girado = r * math.cos(phi - theta)
    return Pose2D(x=x_girado - X_ALVO, y=0.0, theta=theta)


def girar(q, v):
    """Aplica o quaternion q (x, y, z, w) ao vetor v."""
    qx, qy, qz, qw = q
    tx = 2 * (qy * v[2] - qz * v[1])
    ty = 2 * (qz * v[0] - qx * v[2])
    tz = 2 * (qx * v[1] - qy * v[0])
    return (v[0] + qw * tx + qy * tz - qz * ty,
            v[1] + qw * ty + qz * tx - qx * tz,
            v[2] + qw * tz + qx * ty - qy * tx)


def ouvir_vision(no, recebido, id_alvo, ids_pedidos=lambda: []):
    """Assina /vision/cubes (cube_vision do -WORK) e entrega Points em robo_base."""
    from rclpy.time import Time
    import tf2_ros
    from vision_msgs.msg import Detection3DArray

    tf_buffer = tf2_ros.Buffer()
    no._tf_listener = tf2_ros.TransformListener(tf_buffer, no)

    def detectado(msg):
        cubos = []
        for d in msg.detections:
            nome = d.results[0].hypothesis.class_id if d.results else ''
            achado = re.fullmatch(r'cubo_(\d+)', nome)  # ALVO_IDS
            id_cubo = int(achado.group(1)) if achado else None
            if ids_pedidos():
                if id_cubo not in ids_pedidos():
                    continue
            elif id_alvo is not None and nome != f'cubo_{id_alvo}':
                continue
            frame = d.header.frame_id or msg.header.frame_id
            try:
                t = tf_buffer.lookup_transform('robo_base', frame, Time()).transform
            except tf2_ros.TransformException as e:
                print(f'Sem TF robo_base <- {frame}: {e}', flush=True)
                return
            p = d.bbox.center.position
            r = t.rotation
            x, y, z = girar((r.x, r.y, r.z, r.w), (p.x, p.y, p.z))
            cubos.append((Point(x=x + t.translation.x, y=y + t.translation.y, z=z + t.translation.z), id_cubo))
        if cubos:
            recebido(*min(cubos, key=lambda c: c[0].x))

    no.create_subscription(Detection3DArray, '/vision/cubes', detectado, 10)



def argumentos_sem_ros():
    """sys.argv sem os --ros-args que o ros2 launch/run acrescentam."""
    try:
        from rclpy.utilities import remove_ros_args
        return remove_ros_args(sys.argv)[1:]
    except ImportError:
        return sys.argv[1:]

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--girar', action='store_true',
                    help='base diferencial: gira e anda para frente (sem andar de lado)')
    ap.add_argument('--assentar', type=float, default=1.0,
                    help='s esperando depois do resultado da base, antes de medir de novo (padrao 1)')
    ap.add_argument('--espera', type=float, default=20.0,
                    help='s maximo esperando o resultado da base (padrao 20)')
    ap.add_argument('--espera-garra', type=float, default=90.0,
                    help='s maximo esperando o resultado do pegar_cubo.py (padrao 90)')
    ap.add_argument('--max-ajustes', type=int, default=4,
                    help='ajustes da base por coleta antes de desistir (padrao 4)')
    ap.add_argument('--max-pegadas', type=int, default=2,
                    help='tentativas da garra por coleta antes de desistir (padrao 2)')
    ap.add_argument('--folga-x', type=float, default=0.0,
                    help='m: aceita cubo ate isto fora da janela em X: longe = manda o x real; perto = X_MIN')
    ap.add_argument('--treino', action='store_true',
                    help='aplica a correcao aprendida (config/treino_pegada.csv) e publica /coleta/detalhe; '
                         'rodar o pegar_cubo com --sem-correcao')
    ap.add_argument('--mesa', type=float, default=0.05, help='altura da mesa (m) ate chegar /camera/apoio')
    ap.add_argument('--plataforma', action='store_true',
                    help='alinha o Y pela plataforma do eixo Y (plataforma_y.py rodando) em vez da base')
    ap.add_argument('--espera-plataforma', type=float, default=20.0,
                    help='s maximo esperando o resultado da plataforma (padrao 20)')
    ap.add_argument('--validade-cubo', type=float, default=60.0,
                    help='s: ao chegar o pedido, usa o ultimo cubo recebido se for mais novo que isso (padrao 60)')
    ap.add_argument('--sempre-ativo', action='store_true',
                    help='age a qualquer momento, sem esperar /coleta/pedido (so para testes!)')
    ap.add_argument('--vision', action='store_true',
                    help='le /vision/cubes do cube_vision (-WORK) em vez de /cubo_detectado')
    ap.add_argument('--id', type=int, default=None, help='com --vision: so o cubo com este ID')
    ap.add_argument('--z-medido', action='store_true',
                    help='com --vision: manda o z medido; sem ele, z = 0.021 (cubo no chao)')
    args = ap.parse_args(argumentos_sem_ros())

    rclpy.init()
    no = rclpy.create_node('alcance_cubo')
    pub_garra = no.create_publisher(Point, TOPICO_GARRA, 10)
    pub_base = no.create_publisher(Pose2D, TOPICO_BASE, 10)
    pub_coleta = no.create_publisher(String, TOPICO_COLETA_RES, 10)
    pub_plataforma = no.create_publisher(Float64, TOPICO_PLATAFORMA_ALVO, 10)
    # ativo: so age durante uma coleta (pedida em /coleta/pedido) ou sempre, com --sempre-ativo.
    # espera: 'base' ou 'garra' enquanto aguarda o resultado delas (a camera e ignorada).
    # y_plano: y atual do plano da garra (muda com a plataforma); cubo: memorizado ao mover a plataforma.
    st = dict(ativo=args.sempre_ativo, espera=None, ate=0.0, ajustes=0, pegadas=0, pedido='',
              y_plano=Y_PLANO, cubo=None, ultimo=None, ultimo_em=0.0,
              ids=[], id_atual=None, ultimo_id=None, cubo_id=None, id_pegando=None)  # ALVO_IDS
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    qos_ids = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub_alvo_ids = no.create_publisher(Int32MultiArray, TOPICO_ALVO_IDS, qos_ids)

    # TREINO_PEGADA (26/11)
    st['mesa'], st['corr'], st['visto'] = args.mesa, (0.0, 0.0, 0.0, 0.0), None
    pub_detalhe = no.create_publisher(String, '/coleta/detalhe', 10)
    no.create_subscription(Float64, '/camera/apoio', lambda m: st.update(mesa=float(m.data)), qos_ids)

    def corrigir(p):
        """Calcula a correcao do treino para o cubo visto em p (guarda em st). Devolve dy."""
        if not args.treino:
            return 0.0
        st['visto'] = (p.x, p.y)
        st['corr'] = treino_pegada.correcao(round(st['mesa'] * 100), p.x, p.y)
        return st['corr'][1]

    def ao_alvo_id(m):
        st['id_atual'] = int(m.data)
    no.create_subscription(Int32, TOPICO_ALVO_ID, ao_alvo_id, 10)

    def mandar_garra(p, agora, id_cubo=None):
        st['id_pegando'] = id_cubo  # ALVO_IDS
        if args.treino:   # TREINO_PEGADA: distancia e altura corrigidas no ponto mandado ao braco
            dx, dy, dz, perto = st['corr']
            vx, vy = st['visto'] or (p.x, p.y)
            pub_detalhe.publish(String(data=json.dumps(dict(
                mesa_cm=round(st['mesa'] * 100), x=round(vx, 4), y=round(vy, 4), dx=round(dx, 4),
                dy=round(dy, 4), dz=round(dz, 4), perto=perto, id=id_cubo))))
            print(f'TREINO: mesa {st["mesa"] * 100:.0f} cm, cubo visto ({vx:.3f}, {vy:.3f}) -> correcao '
                  f'dx={dx * 100:+.1f} dy={dy * 100:+.1f} dz={dz * 100:+.1f} cm (tentativas perto: {perto})',
                  flush=True)
            p = Point(x=p.x + dx, y=p.y, z=st['mesa'] + 0.021 + dz)
        print(f'Cubo {id_cubo if id_cubo is not None else "?"} em x={p.x:.3f} y={p.y:.3f}: ao alcance -> {TOPICO_GARRA}', flush=True)
        if not pub_garra.get_subscription_count():
            print(f'  AVISO: ninguem escutando {TOPICO_GARRA} (o pegar_cubo.py esta rodando?)')
        pub_garra.publish(p)
        st['pegadas'] += 1
        st['espera'], st['ate'] = 'garra', agora + args.espera_garra

    def terminar(resultado):
        print(f'Coleta: {resultado}', flush=True)
        if not args.sempre_ativo:
            pub_coleta.publish(String(data=resultado))
            st['ativo'] = False

    def pedido_coleta(m):
        print(f'Pedido de coleta: {m.data}', flush=True)
        st.update(ativo=True, espera=None, ate=0.0, ajustes=0, pegadas=0, pedido=m.data)
        # ALVO_IDS: a camera passa a mirar so nos pedidos; ultimo cubo de outro ID nao vale.
        st['ids'] = ids_do_pedido(m.data)
        pub_alvo_ids.publish(Int32MultiArray(data=st['ids']))
        if st['ids']:
            print(f'  IDs pedidos: {st["ids"]}', flush=True)
        if not id_aceito(st['ultimo_id'], st['ids']):
            st['ultimo'] = None
        # O camera_cubo (--auto) so reenvia quando o cubo para ou muda de lugar: o envio costuma chegar
        # ANTES do pedido (o robo para, o cubo assenta na imagem, depois o executor pede). Usa o ultimo.
        idade = time.monotonic() - st['ultimo_em']
        if st['ultimo'] is not None and idade <= args.validade_cubo:
            print(f'  usando o ultimo cubo recebido (ha {idade:.1f} s)', flush=True)
            recebido(st['ultimo'], st['ultimo_id'])

    def resultado_base(m):
        print(f'Base: {m.data}', flush=True)
        if st['espera'] == 'base':
            st['espera'], st['ate'] = None, time.monotonic() + args.assentar

    def resultado_garra(m):
        print(f'Garra: {m.data}', flush=True)
        if st['espera'] != 'garra':
            return
        st['espera'], st['ate'] = None, time.monotonic() + args.assentar
        if m.data == 'ok':
            terminar(resposta_ok(st['id_pegando']))  # ALVO_IDS
        elif st['pegadas'] >= args.max_pegadas:
            terminar(f'falhou: garra ({m.data}) em {st["pegadas"]} tentativa(s)')

    def resultado_plataforma(m):
        print(f'Plataforma: {m.data}', flush=True)
        # Qualquer resposta com "y=..." (ok OU erro, inclusive a posicao inicial do launch) atualiza o
        # plano da garra: num erro a plataforma para onde estiver (2026-11-21: "tempo esgotado (y=0.098".
        y_ok = None
        achado = re.search(r'y=([-+]?[0-9]*\.?[0-9]+)', m.data)
        if achado:
            st['y_plano'] = float(achado.group(1))
            if m.data.startswith('ok'):
                y_ok = st['y_plano']
        if st['espera'] != 'plataforma':
            return
        agora = time.monotonic()
        cubo, st['cubo'], st['espera'] = st['cubo'], None, None
        if not m.data.startswith('ok'):
            terminar(f'falhou: plataforma ({m.data})')
            return
        if y_ok is None:
            st['y_plano'] = cubo.y
        mandar_garra(cubo, agora, st['cubo_id'])  # ALVO_IDS

    no.create_subscription(String, TOPICO_COLETA, pedido_coleta, 10)

    def cancelar(_):  # CANCELA_COLETA (26/11): PARAR do painel; um movimento ja enviado termina
        if st['ativo'] and not args.sempre_ativo:
            print('Coleta cancelada.', flush=True)
            st.update(ativo=False, espera=None, cubo=None)
    no.create_subscription(String, '/coleta/cancelar', cancelar, 10)
    if args.plataforma:
        no.create_subscription(String, TOPICO_PLATAFORMA_RES, resultado_plataforma, 10)
    no.create_subscription(String, TOPICO_RESULTADO, resultado_base, 10)
    no.create_subscription(String, TOPICO_GARRA_RES, resultado_garra, 10)

    def recebido(p, id_cubo=None):
        agora = time.monotonic()
        if id_cubo is None:
            id_cubo = st['id_atual']  # ALVO_IDS: a camera publica o ID antes do ponto
        st['ultimo'], st['ultimo_em'], st['ultimo_id'] = Point(x=p.x, y=p.y, z=p.z), agora, id_cubo
        if st['espera'] and agora > st['ate']:
            print(f'Sem resultado da {st["espera"]} a tempo; medindo de novo.', flush=True)
            st['espera'] = None
        if not st['ativo'] or st['espera'] or agora < st['ate']:
            return
        if not id_aceito(id_cubo, st['ids']):  # ALVO_IDS: nunca mexe por um cubo nao pedido
            print(f'Cubo {id_cubo} nao esta no pedido {st["ids"]}: ignorado.', flush=True)
            return
        # FOLGA_X; no treino o x vai como visto (a correcao aprendida decide)
        x_cmd = p.x if args.treino else x_com_folga(p.x, args.folga_x)
        if X_MAX < p.x <= X_MAX + args.folga_x:
            print(f'FOLGA_X: cubo em x={p.x:.3f} esta {(p.x - X_MAX) * 100:.1f} cm alem de {X_MAX:.3f}; '
                  f'mandando a distancia real', flush=True)
        if x_cmd != p.x:
            print(f'FOLGA_X: cubo em x={p.x:.3f} esta {abs(p.x - x_cmd) * 100:.1f} cm fora da janela '
                  f'({X_MIN:.3f}-{X_MAX:.3f}); tentando mesmo assim com x={x_cmd:.3f}', flush=True)
            p = Point(x=x_cmd, y=p.y, z=p.z)
        # Plataforma indo para a direita (y do cubo menor que o plano atual): compensa a folga da garra.
        if args.treino:   # TREINO_PEGADA: o lado aprendido substitui a FOLGA_DIREITA fixa
            y_alvo = p.y + corrigir(p)
        else:
            y_alvo = p.y - FOLGA_DIREITA if args.plataforma and p.y < st['y_plano'] else p.y
        # FORA_DO_CURSO (26/11): com mais de 1,2 cm alem do que a plataforma alcanca, a garra cai sempre no fim do
        # curso e erra igual (correcao nenhuma ajuda): nao tenta, avisa.
        if args.plataforma and not (PLATAFORMA_Y_MIN - 0.012 <= y_alvo <= PLATAFORMA_Y_MAX + 0.012):
            terminar(f'falhou: cubo fora do alcance lateral (y={p.y * 100:+.1f} cm; a garra vai de '
                     f'{PLATAFORMA_Y_MIN * 100:+.1f} a {PLATAFORMA_Y_MAX * 100:+.1f} cm): ponha o cubo mais para o meio ou mova o robo de lado')
            return
        # FOLGA_Y (26/11): cubo ate 2 cm alem do curso da plataforma: tenta na ponta segura (PLATAFORMA_Y_MIN)
        if args.plataforma and not y_no_curso(y_alvo) and (
                PLATAFORMA_Y_MIN - 0.02 <= y_alvo <= PLATAFORMA_Y_MAX + 0.02):
            ponta = max(PLATAFORMA_Y_MIN, min(0.092, y_alvo))
            print(f'FOLGA_Y: cubo pede y={y_alvo:+.3f}, fora do curso; tentando em y={ponta:+.3f} '
                  f'({abs(y_alvo - ponta) * 100:.1f} cm de lado)', flush=True)
            y_alvo = ponta
            if abs(st['y_plano'] - ponta) <= 0.003:   # ja esta la
                mandar_garra(p, agora, id_cubo)
                return
        if alcanca(p.x, y_alvo, st['y_plano'], args.folga_x):
            mandar_garra(p, agora, id_cubo)
            return
        if args.plataforma and x_na_janela(p.x, args.folga_x) and y_no_curso(y_alvo):
            print(f'Cubo em x={p.x:.3f} y={p.y:.3f}: alinhando a plataforma em y={y_alvo:+.3f} (plano em '
                  f'y={st["y_plano"]:+.3f}, folga {(y_alvo - p.y) * 100:+.1f} cm) '
                  f'-> {TOPICO_PLATAFORMA_ALVO}', flush=True)
            if not pub_plataforma.get_subscription_count():
                print(f'  AVISO: ninguem escutando {TOPICO_PLATAFORMA_ALVO} (o plataforma_y.py esta rodando?)')
            st['cubo'], st['cubo_id'] = Point(x=p.x, y=p.y, z=p.z), id_cubo  # ALVO_IDS
            pub_plataforma.publish(Float64(data=y_alvo))
            st['espera'], st['ate'] = 'plataforma', agora + args.espera_plataforma
            return
        if st['ajustes'] >= args.max_ajustes:
            terminar(f'falhou: cubo fora do alcance apos {st["ajustes"]} ajuste(s) da base')
            return
        if args.plataforma and y_no_curso(p.y):
            mover = Pose2D(x=p.x - X_ALVO, y=0.0, theta=0.0)   # o Y fica com a plataforma
        else:
            mover = deslocamento_girando(p.x, p.y) if args.girar else deslocamento_holonomico(p.x, p.y)
        if mover is None:
            print(f'Cubo em x={p.x:.3f} y={p.y:.3f}: em cima da base, nao da para alinhar.', flush=True)
            return
        print(f'Cubo em x={p.x:.3f} y={p.y:.3f}: fora do alcance -> {TOPICO_BASE} '
              f'x={mover.x:+.3f} m y={mover.y:+.3f} m theta={math.degrees(mover.theta):+.1f} graus',
              flush=True)
        if not pub_base.get_subscription_count():
            print(f'  AVISO: ninguem escutando {TOPICO_BASE} (o ajuste_base.py esta rodando?)')
        pub_base.publish(mover)
        st['ajustes'] += 1
        st['espera'], st['ate'] = 'base', agora + args.espera

    if args.vision:
        def recebido_vision(p, id_cubo=None):
            if not args.z_medido:
                p.z = 0.021   # o z medido pela camera sai ~3 cm alto
            recebido(p, id_cubo)  # ALVO_IDS
        ouvir_vision(no, recebido_vision, args.id, lambda: st['ids'])
    else:
        no.create_subscription(Point, TOPICO_CUBO, recebido, 10)

        # O --auto do camera_cubo so reenvia quando o cubo muda de lugar: com o cubo parado desde antes,
        # o pedido nao teria cubo recente. /cubo_visto atualiza o ultimo cubo a cada quadro, so que
        # apenas fora de um movimento (com a garra ou a plataforma andando o tag pode estar tapado).
        def visto(p):
            if not st['espera']:
                st['ultimo'], st['ultimo_em'] = Point(x=p.x, y=p.y, z=p.z), time.monotonic()
                st['ultimo_id'] = st['id_atual']  # ALVO_IDS
        no.create_subscription(Point, TOPICO_VISTO, visto, 10)
    if args.plataforma:
        print(f'Plataforma Y: plano da garra de {PLATAFORMA_Y_MIN:+.3f} a {PLATAFORMA_Y_MAX:+.3f} m.', flush=True)
    print(f'Janela da garra: X {X_MIN:.3f}-{X_MAX:.3f} m, Y {Y_PLANO:+.3f} +- {Y_TOLERANCIA:.3f} m. '
          f'Esperando {"/vision/cubes" if args.vision else TOPICO_CUBO}...', flush=True)
    try:
        rclpy.spin(no)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # 2o Ctrl+C (ros2 launch) nao interrompe o encerramento
        no.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()


