#!/usr/bin/env python3
"""Acha os cubos pelo AprilTag (36h11) com a webcam e manda a posicao para a garra.

Baseado na visao do repositorio niviton/-WORK (vision/cubes/detector.py e grasp.py):
  - camera_calib_webcam.yaml: calibracao da webcam em 1920x1080 (RMS 0,51 px), do -WORK;
  - o tag (quadrado preto de 32 mm) fica no topo do cubo de 42 mm. A posicao sai do PIXEL do centro
    do tag cruzado com a altura conhecida do topo do cubo (chao, ou --apoio para mesa). O metodo
    antigo, pela pose 3D do tag (solvePnP), fica em --pnp: a distancia dele sai ~11% maior;
  - a pose da camera no robo vem de ~/.config/garra/camera_montagem.json (calibrar_camera.py;
    recalibrada em 2026-11-16) ou, sem ele, do robot_config_webcam.yaml / MONTAGEM.
Funciona com o OpenCV 4.6 do ROS Jazzy (API antiga do aruco) e com o >= 4.7.

Frame robo_base: centro da base do robo no chao; X frente, Y esquerda, Z cima (m).
Publica geometry_msgs/Point em /pegar_cubo, que o pegar_cubo.py ja escuta (ou em --topico;
com /cubo_detectado o alcance_cubo.py decide entre a garra e mover a base).

Fluxo:
  terminal 1: ros2 launch ... garra_real.launch.py
  terminal 2: ros2 run garra_coleta pegar_cubo              (escuta /pegar_cubo)
  terminal 3: ros2 run garra_coleta camera_cubo             (aperte P para pegar)

Plataforma Y: com --tag-plataforma ID (e --altura-plataforma), esse tag nao e tratado como cubo;
a posicao dele (pelo pixel, no plano z = altura do tag) sai em /garra/plataforma_y/posicao a cada
quadro, para o plataforma_y.py fechar a malha.

Teclado (na janela): P manda o cubo escolhido   A liga/desliga envio automatico
                     0-9 escolhe o ID do cubo (o mais perto se nenhum)   Q sair

Uso:
  ros2 run garra_coleta camera_cubo --sem-ros            (so ver a camera e as coordenadas)
  ros2 run garra_coleta camera_cubo --id 3          (so o cubo com tag 3)
"""

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import yaml



def achar_caixas(img, area_min=0.008, y_max=0.45):
    """COR_CAIXAS (28/11): [(cor, (x, y, w, h), fracao_da_imagem)] das caixas. So vale mancha grande com o
    centro acima de y_max da altura (embaixo fica a garra, que tambem e laranja)."""
    alt, larg = img.shape[:2]
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    faixas = {'RED': [((0, 140, 60), (14, 255, 255)), ((165, 140, 60), (180, 255, 255))],
              'BLUE': [((88, 120, 40), (130, 255, 255))]}
    achadas = []
    for cor, fs in faixas.items():
        mask = sum(cv2.inRange(hsv, np.array(a), np.array(b)) for a, b in fs)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
        cont = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
        boas = []
        for k in cont:
            x, y, w, h = cv2.boundingRect(k)
            frac = cv2.contourArea(k) / (alt * larg)
            if frac >= area_min and (y + h / 2) < y_max * alt:
                boas.append((cor, (x, y, w, h), round(float(frac), 4)))
        if boas:
            achadas.append(max(boas, key=lambda d: d[2]))
    return sorted(achadas, key=lambda d: d[1][0])   # da esquerda para a direita


def cor_do_cubo(img, cantos):
    """COR_E_ENTREGA: 'RED', 'BLUE' ou None pelo anel em volta da etiqueta (1,2x a 1,9x do quadrado)."""
    centro = cantos.mean(axis=0)
    fora = (centro + (cantos - centro) * 1.9).astype(np.int32)
    x, y, w, h = cv2.boundingRect(fora)
    x0, y0 = max(x, 0), max(y, 0)
    rec = img[y0:y + h, x0:x + w]
    if rec.size == 0:
        return None
    anel = np.zeros(rec.shape[:2], np.uint8)
    cv2.fillConvexPoly(anel, fora - [x0, y0], 255)
    cv2.fillConvexPoly(anel, (centro + (cantos - centro) * 1.2).astype(np.int32) - [x0, y0], 0)
    hsv = cv2.cvtColor(rec, cv2.COLOR_BGR2HSV)
    m, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    forte = (anel > 0) & (s > 90) & (v > 40)
    total = max(int((anel > 0).sum()), 1)
    r = int((forte & ((m <= 10) | (m >= 165))).sum()) / total
    b = int((forte & (m >= 95) & (m <= 135)).sum()) / total
    if max(r, b) < 0.12 or max(r, b) < 2 * min(r, b):
        return None
    return 'RED' if r > b else 'BLUE'


def pasta_config():
    """config/ do pacote: GARRA_CONFIG, a pasta do codigo-fonte ou o share/ instalado."""
    if os.environ.get('GARRA_CONFIG'):
        return Path(os.environ['GARRA_CONFIG'])
    fonte = Path(__file__).resolve().parents[1] / 'config'
    if fonte.is_dir():
        return fonte
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('garra_coleta')) / 'config'


CONFIG = pasta_config()
CALIB = CONFIG / 'camera_calib_webcam.yaml'
TOPICO = '/pegar_cubo'
TOPICO_PLATAFORMA = '/garra/plataforma_y/posicao'
TOPICO_VISTO = '/cubo_visto'   # cubo alvo em TODO quadro (o plataforma_y --seguir-cubo usa)
# IDs de TODOS os tags vistos no quadro (menos o da plataforma), do MAIOR para o menor na imagem:
# o primeiro e o mais perto da camera (o cubo mostrado pela garra). Lista vazia = nenhum tag.
TOPICO_TAGS = '/camera/tags_vistos'
# ALVO_IDS (25/11): o alcance_cubo manda os IDs pedidos pelo executor; a camera so mira neles e
# publica o ID do cubo alvo a cada quadro (antes de /cubo_visto e /cubo_detectado).
TOPICO_ALVO_IDS = '/coleta/alvo_ids'
TOPICO_ALVO_ID = '/cubo_alvo_id'
TAG = 0.032              # m, lado do quadrado PRETO do AprilTag
CUBO = 0.042             # m, aresta do cubo
Z_CHAO = CUBO / 2        # centro do cubo apoiado no chao
PARADO_S = 1.0           # envio automatico: cubo parado por este tempo
PARADO_M = 0.005         # m de tremido aceito como parado
MOVEU_M = 0.02           # envio automatico: so manda de novo se o cubo andou mais que isso
# MEDIDAS COM A TRENA: sempre a partir da BORDA DIANTEIRA da base (x da trena). O codigo trabalha em
# robo_base (centro da base): x_robo_base = x_trena + BORDA_DIANTEIRA. Base de 0,55 m (dimensoes.md).
BORDA_DIANTEIRA = 0.275  # m, do centro do robo ate a borda dianteira


def da_borda(x):
    """x em robo_base -> distancia a frente da borda dianteira (o que a trena mede)."""
    return x - BORDA_DIANTEIRA


def para_robo_base(x_borda):
    """Distancia medida a partir da borda dianteira -> x em robo_base."""
    return x_borda + BORDA_DIANTEIRA


Y_PLANO = -0.029         # m: plano da garra (o braco ainda e planar)
Y_TOLERANCIA = 0.015

# Camera no meio, 44 cm atras do centro da base, lente a 54 cm do chao, 41 graus para baixo,
# olhando para a frente do robo. (Os tags no -WORK deram 39,4 graus: se o x sair deslocado,
# confira a inclinacao primeiro.)
MONTAGEM = dict(x=-0.44, y=0.0, z=0.54, inclinacao=41.0, guinada=0.0)
# Valores calibrados pelo calibrar_camera.py (tecla S) substituem os da trena.
# Fica fora do pacote para valer sem recompilar e sobreviver ao colcon build.
ARQ_MONTAGEM = Path(os.environ.get('GARRA_MONTAGEM',
                                   Path.home() / '.config' / 'garra' / 'camera_montagem.json'))
# Copia versionada da calibracao (2026-11-21: robo no chao + y ajustado em +1,06 cm com um cubo na trena),
# usada quando ~/.config/garra/camera_montagem.json nao existe (ex.: computador novo do robo).
ARQ_MONTAGEM_GIT = CONFIG / 'camera_montagem.json'
_ARQ_USADO = ARQ_MONTAGEM if ARQ_MONTAGEM.exists() else (ARQ_MONTAGEM_GIT if ARQ_MONTAGEM_GIT.exists() else None)
MONTAGEM_CALIBRADA = dict(MONTAGEM, **json.loads(_ARQ_USADO.read_text())) if _ARQ_USADO else None
# Pose calibrada no -WORK (extrinsic_height: tags na mesa + altura 57 cm). O frame dela tem origem no
# chao LOGO ABAIXO da camera (x = para onde ela aponta); somando CAMERA_EM vira robo_base.
ARQ_GIT = CONFIG / 'robot_config_webcam.yaml'
CAMERA_EM = np.array([MONTAGEM['x'], MONTAGEM['y'], 0.0])   # ponto sob a camera, em robo_base


def pose_camera():
    """(R, t, origem) da camera em robo_base: calibrar_camera.py > -WORK > trena."""
    if MONTAGEM_CALIBRADA:
        m = MONTAGEM_CALIBRADA
        origem = 'calibrar_camera.py' if _ARQ_USADO == ARQ_MONTAGEM else f'{ARQ_MONTAGEM_GIT.name} (copia do git)'
        return rotacao_camera(m), np.array([m['x'], m['y'], m['z']]), origem
    if ARQ_GIT.exists():
        T = np.array(yaml.safe_load(ARQ_GIT.read_text())['T_base_cam'], float)
        return T[:3, :3], T[:3, 3] + CAMERA_EM, ARQ_GIT.name + ' (-WORK)'
    m = MONTAGEM
    return rotacao_camera(m), np.array([m['x'], m['y'], m['z']]), 'trena'


def rotacao_camera(m):
    """Colunas = eixos do frame optico (x direita, y baixo, z frente) escritos em robo_base."""
    p, g = math.radians(m['inclinacao']), math.radians(m['guinada'])
    frente = [math.cos(p) * math.cos(g), math.cos(p) * math.sin(g), -math.sin(p)]
    direita = [math.sin(g), -math.cos(g), 0.0]
    baixo = [-math.sin(p) * math.cos(g), -math.sin(p) * math.sin(g), -math.cos(p)]
    return np.array([direita, baixo, frente]).T


def carregar_calibracao(largura, altura):
    d = yaml.safe_load(CALIB.read_text())
    K = np.array(d['camera_matrix'], float)
    dist = np.array(d['dist_coeffs'], float)
    if largura != d['image_width']:
        K[:2] *= largura / d['image_width']   # mesma proporcao, outra resolucao
    return K, dist


class DetectorTags:
    """AprilTag 36h11 com refinamento subpixel (mesmos parametros do -WORK)."""

    def __init__(self, K, dist):
        self.K, self.dist = K, dist
        s = TAG / 2
        self.obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)
        dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        novo = hasattr(cv2.aruco, 'ArucoDetector')
        par = cv2.aruco.DetectorParameters() if novo else cv2.aruco.DetectorParameters_create()
        par.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        par.cornerRefinementWinSize = 5
        par.minMarkerPerimeterRate = 0.03
        par.adaptiveThreshWinSizeMin = 5
        par.adaptiveThreshWinSizeMax = 35
        par.adaptiveThreshWinSizeStep = 15
        if novo:
            det = cv2.aruco.ArucoDetector(dic, par)
            self._detectar = det.detectMarkers
        else:
            self._detectar = lambda g: cv2.aruco.detectMarkers(g, dic, parameters=par)
        # Bits 6x6 de cada ID nas 4 rotacoes, para o resgate pela etiqueta branca
        n = len(dic.bytesList)
        bits = np.array([dic.getBitsFromByteList(dic.bytesList[i:i + 1], 6) for i in range(n)])
        self.codigos = np.stack([np.rot90(bits, k, axes=(1, 2)) for k in range(4)], 1).reshape(n, 4, 36)
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

    def resgatar(self, cinza, quad, celula=12):
        """Le um candidato rejeitado como a ETIQUETA BRANCA inteira (10x10 celulas: margem branca,
        borda preta, 6x6 bits). Acontece com o tag no topo do cubo visto de lado: as celulas ficam
        com ~6 px de altura e o detector so acha o contorno da etiqueta. Devolve (id, cantos) ou None."""
        if cv2.contourArea(quad) < 400:
            return None
        S = 10 * celula
        H = cv2.getPerspectiveTransform(quad, np.float32([[0, 0], [S, 0], [S, S], [0, S]]))
        w = cv2.warpPerspective(cinza, H, (S, S))
        _, b = cv2.threshold(w, 0, 1, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        m = celula // 4
        grade = np.array([[b[y * celula + m:(y + 1) * celula - m, x * celula + m:(x + 1) * celula - m].mean() > 0.5
                           for x in range(10)] for y in range(10)], np.uint8)
        anel = lambda k: np.concatenate([grade[k, k:10 - k], grade[9 - k, k:10 - k],
                                         grade[k:10 - k, k], grade[k:10 - k, 9 - k]])
        if anel(0).mean() < 0.8 or anel(1).mean() > 0.2:      # margem branca e borda preta
            return None
        erros = (self.codigos != grade[2:8, 2:8].ravel()).sum(2)
        i, k = np.unravel_index(erros.argmin(), erros.shape)
        if erros[i, k] > 1:
            return None
        # Cantos do quadrado preto (1 celula para dentro), na ordem do OpenCV para a rotacao k
        dentro = np.float32([[[celula, celula], [9 * celula, celula], [9 * celula, 9 * celula], [celula, 9 * celula]]])
        c = cv2.perspectiveTransform(dentro, np.linalg.inv(H)).reshape(4, 2)
        c = np.roll(c, k, axis=0).astype(np.float32)
        cv2.cornerSubPix(cinza, c, (3, 3), (-1, -1),
                         (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
        return int(i), c

    def detectar(self, frame):
        """Lista de (id, cantos 4x2, rvec, tvec) no frame optico da camera."""
        cinza = self.clahe.apply(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        cantos, ids, rejeitados = self._detectar(cinza)
        cantos = list(cantos) if ids is not None else []
        ids = list(ids.ravel()) if ids is not None else []
        for c in rejeitados:
            achado = self.resgatar(cinza, c.reshape(4, 2).astype(np.float32))
            if achado and achado[0] not in ids:
                ids.append(achado[0])
                cantos.append(achado[1])
        saida = []
        if not ids:
            return saida
        for c, i in zip(cantos, ids):
            c = c.reshape(4, 2).astype(np.float32)
            ok, rvec, tvec = cv2.solvePnP(self.obj, c, self.K, self.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                saida.append((int(i), c, rvec.ravel(), tvec.ravel()))
        return saida


def centro_pelo_pixel(cantos, K, dist, R_base_cam, t_base_cam, apoio=0.0):
    """Centro do cubo em robo_base pelo PIXEL do centro do tag e pela altura conhecida do topo do cubo.

    O tag fica no centro da face de cima: o raio da camera pelo centro do tag (cruzamento das
    diagonais, correto em perspectiva) encontra o plano z = apoio + CUBO no centro dessa face, e o
    centro do cubo fica meia aresta abaixo. So depende da pose calibrada da camera; nao usa a
    distancia do solvePnP, que em 2026-11-16 saiu ~11% maior que a real (erro de varios cm em x/y).
    apoio: altura da superficie onde o cubo esta (0 = chao; mesa: altura do tampo).
    """
    topo = ponto_no_plano(cantos, K, dist, R_base_cam, t_base_cam, apoio + CUBO)
    if topo is None:
        return None
    return np.array([topo[0], topo[1], apoio + CUBO / 2])


def ponto_no_plano(cantos, K, dist, R_base_cam, t_base_cam, z):
    """Centro do tag em robo_base, sabendo que ele esta no plano horizontal de altura z (m)."""
    p0, p1, p2, p3 = np.asarray(cantos, float).reshape(4, 2)
    d1, d2 = p2 - p0, p3 - p1                       # diagonais 0-2 e 1-3
    s = np.cross(p1 - p0, d2) / np.cross(d1, d2)
    centro = p0 + s * d1
    n = cv2.undistortPoints(centro.reshape(1, 1, 2), K, dist).ravel()
    raio = R_base_cam @ np.array([n[0], n[1], 1.0])
    if raio[2] >= 0:
        return None                                  # raio nao desce ate o plano (acima do horizonte)
    return t_base_cam + raio * (z - t_base_cam[2]) / raio[2]


def centro_do_cubo(rvec, tvec, R_base_cam, t_base_cam):
    """Centro do cubo em robo_base pela pose 3D do tag (solvePnP): meia aresta atras da face do tag.

    Metodo antigo (--pnp): mede o z, mas a distancia sai ~11% maior; prefira centro_pelo_pixel."""
    R_tag, _ = cv2.Rodrigues(rvec)
    centro_cam = tvec + R_tag @ np.array([0.0, 0.0, -CUBO / 2])
    return R_base_cam @ centro_cam + t_base_cam


def escolher_cubo(cubos, id_alvo=None, ids_alvo=None):
    """Cubo alvo. ALVO_IDS (25/11): com ids_alvo (pedido do executor), o mais perto da base entre
    os pedidos; nenhum pedido visivel -> None (nunca mira num cubo que nao e para pegar)."""
    if ids_alvo:
        cubos = [c for c in cubos if c['id'] in ids_alvo]
    elif id_alvo is not None:
        return next((c for c in cubos if c['id'] == id_alvo), None)
    if not cubos:
        return None
    return min(cubos, key=lambda c: c['xyz'][0])   # o mais perto da base


class Publicador:
    def __init__(self, sem_ros, topico=TOPICO):
        self.no = None
        self.topico = topico
        if sem_ros:
            return
        import rclpy
        from geometry_msgs.msg import Point
        rclpy.init()
        self.rclpy, self.Point = rclpy, Point
        self.no = rclpy.create_node('camera_cubo')
        self.pub = self.no.create_publisher(Point, topico, 10)
        self.pub_plataforma = self.no.create_publisher(Point, TOPICO_PLATAFORMA, 10)
        self.pub_visto = self.no.create_publisher(Point, TOPICO_VISTO, 10)
        from std_msgs.msg import Int32MultiArray
        self.Int32MultiArray = Int32MultiArray
        self.pub_tags = self.no.create_publisher(Int32MultiArray, TOPICO_TAGS, 10)
        # ALVO_IDS (25/11)
        from std_msgs.msg import Int32
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        self.Int32 = Int32
        self.pub_alvo_id = self.no.create_publisher(Int32, TOPICO_ALVO_ID, 10)
        self.ids_alvo, self.ids_mudou = None, False
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.no.create_subscription(Int32MultiArray, TOPICO_ALVO_IDS, self._ao_ids, qos)
        # TREINO_PEGADA (26/11): altura da mesa (m) escolhida no painel, sem reiniciar a camera
        from std_msgs.msg import Float64
        self.apoio = None
        self.no.create_subscription(Float64, '/camera/apoio', self._ao_apoio, qos)

    def _ao_apoio(self, m):
        self.apoio = float(m.data)
        print(f'Mesa (apoio) = {self.apoio:.3f} m', flush=True)

    def _ao_ids(self, m):
        """ALVO_IDS: lista vazia = volta ao alvo da camera (--id ou o mais perto)."""
        self.ids_alvo = [int(i) for i in m.data] or None
        self.ids_mudou = True
        print(f'Alvo pedido pela coleta: {self.ids_alvo or "mais perto"}', flush=True)

    def alvo_id(self, i):
        if self.no is not None and self.rclpy.ok():
            self.pub_alvo_id.publish(self.Int32(data=int(i)))

    def ativo(self):
        return self.no is None or self.rclpy.ok()

    def enviar(self, x, y, z):
        if self.no is not None and self.rclpy.ok():
            if not self.pub.get_subscription_count():
                print(f'AVISO: ninguem escutando {self.topico}', flush=True)
            self.pub.publish(self.Point(x=x, y=y, z=z))
            self.rclpy.spin_once(self.no, timeout_sec=0.0)

    def plataforma(self, x, y, z):
        if self.no is not None and self.rclpy.ok():
            self.pub_plataforma.publish(self.Point(x=x, y=y, z=z))
            self.rclpy.spin_once(self.no, timeout_sec=0.0)

    def visto(self, x, y, z):
        if self.no is not None and self.rclpy.ok():
            self.pub_visto.publish(self.Point(x=x, y=y, z=z))

    def tags(self, ids):
        if self.no is not None and self.rclpy.ok():
            self.pub_tags.publish(self.Int32MultiArray(data=[int(i) for i in ids]))
            self.rclpy.spin_once(self.no, timeout_sec=0.0)  # ALVO_IDS: recebe /coleta/alvo_ids

    def cores(self, d):
        if self.no is not None and self.rclpy.ok():
            import json
            from std_msgs.msg import String
            if not hasattr(self, 'pub_cores'):
                self.pub_cores = self.no.create_publisher(String, '/camera/tags_cores', 10)
            self.pub_cores.publish(String(data=json.dumps({str(k): v for k, v in d.items() if v})))

    def posicoes(self, d):   # TELA_CUBOS: {id: x do centro na imagem}
        if self.no is not None and self.rclpy.ok():
            import json
            from std_msgs.msg import String
            if not hasattr(self, 'pub_x'):
                self.pub_x = self.no.create_publisher(String, '/camera/tags_x', 10)
            self.pub_x.publish(String(data=json.dumps({str(k): v for k, v in d.items()})))

    def caixas(self, lista):   # COR_CAIXAS
        if self.no is not None and self.rclpy.ok():
            import json
            from std_msgs.msg import String
            if not hasattr(self, 'pub_caixas'):
                self.pub_caixas = self.no.create_publisher(String, '/camera/caixas', 10)
            self.pub_caixas.publish(String(data=json.dumps(
                [{'cor': k, 'x': r[0] + r[2] // 2, 'y': r[1] + r[3] // 2, 'area': f} for k, r, f in lista])))

    def fechar(self):
        if self.no is not None:
            self.no.destroy_node()
            if self.rclpy.ok():
                self.rclpy.shutdown()


def achar_webcam(nome='Web Camera'):
    """Menor /dev/videoN com esse nome (o numero muda quando a webcam e reconectada)."""
    for d in sorted(Path('/sys/class/video4linux').glob('video*'), key=lambda d: int(d.name[5:])):
        if nome in (d / 'name').read_text():
            return int(d.name[5:])
    return 0


def abrir_camera(indice):
    cam = cv2.VideoCapture(indice, cv2.CAP_V4L2)
    # 1080p a 60 Hz: a maioria das webcams so chega la em MJPG.
    cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    # CAM_RES (23/11): GARRA_CAM_RES=LxA (ex.: 1280x720) baixa a resolucao; manter 16:9, a mesma
    # proporcao da calibracao (1920x1080), que e reescalada em carregar_calibracao.
    largura, altura = (int(v) for v in os.environ.get('GARRA_CAM_RES', '1920x1080').lower().split('x'))
    cam.set(cv2.CAP_PROP_FRAME_WIDTH, largura)
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT, altura)
    cam.set(cv2.CAP_PROP_FPS, int(os.environ.get('GARRA_CAM_FPS', '30')))   # CAM_FPS (27/11)
    cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cam


class App:
    def __init__(self, args):
        self.args = args
        self.pub = Publicador(args.sem_ros, args.topico)
        self.R, self.t, origem = pose_camera()
        incl = math.degrees(math.asin(-self.R[2, 2]))
        print(f'Pose da camera: {origem}; lente em {np.round(self.t * 100, 1)} cm, '
              f'{incl:.1f} graus para baixo', flush=True)
        self.id_alvo = args.id
        self.auto = args.auto
        self.ultimo_enviado = None
        self.parado = (None, 0.0)       # (posicao, desde quando)
        self.mensagem = 'P envia o cubo, A automatico, 0-9 escolhe o ID, Q sai.'

    def escolher(self, cubos):
        return escolher_cubo(cubos, self.id_alvo, getattr(self.pub, 'ids_alvo', None))

    def posicao_final(self, cubo):
        x, y, z = (float(v) for v in cubo['xyz'])
        # pixel: z ja e o da superficie informada; pnp: z medido so com --z-medido.
        if self.args.pnp and not self.args.z_medido:
            z = Z_CHAO
        return x, y, z

    def enviar(self, cubo):
        x, y, z = self.posicao_final(cubo)
        texto = (f'Cubo {cubo["id"]}: {da_borda(x) * 100:.1f} cm da borda dianteira, y={y * 100:.1f} cm '
                 f'(robo_base x={x:.3f} y={y:.3f} z={z:.3f})')
        if abs(y - Y_PLANO) > Y_TOLERANCIA:
            texto += f'  AVISO: fora do plano da garra (y~{Y_PLANO:.3f}); y e ignorado'
        print(('Enviado ' if not self.args.sem_ros else '[sem ROS] ') + texto, flush=True)
        self.pub.alvo_id(cubo['id'])  # ALVO_IDS: o ID vai antes do ponto
        self.pub.enviar(x, y, z)
        self.ultimo_enviado = (x, y)
        self.mensagem = 'Enviado: ' + texto

    def automatico(self, cubo):
        if cubo is None:
            self.parado = (None, 0.0)
            return
        xy, agora = cubo['xyz'][:2], time.time()
        if self.parado[0] is None or np.linalg.norm(xy - self.parado[0]) > PARADO_M:
            self.parado = (xy, agora)
            return
        longe = self.ultimo_enviado is None or math.dist(xy, self.ultimo_enviado) > MOVEU_M
        if self.auto and agora - self.parado[1] >= PARADO_S and longe:
            self.enviar(cubo)

    def desenhar(self, img, cubos, alvo, det, fps):
        for c in cubos:
            cor = (0, 255, 0) if c is alvo else (0, 200, 255)
            cv2.polylines(img, [c['cantos'].astype(int)], True, cor, 3)
            cv2.drawFrameAxes(img, det.K, det.dist, c['rvec'], c['tvec'], 0.03)
            x, y, z = c['xyz']
            org = tuple(int(v) for v in c['cantos'][0] - [0, 14])
            cv2.putText(img, f'ID {c["id"]} da borda: x={da_borda(x) * 100:.1f} y={y * 100:.1f} cm  '
                        f'(centro: x={x * 100:.1f} z={z * 100:.1f})',
                        org, cv2.FONT_HERSHEY_SIMPLEX, 0.9, cor, 2)
        h, w = img.shape[:2]
        cv2.rectangle(img, (0, h - 50), (w, h), (20, 20, 20), -1)
        alvo_txt = 'mais perto' if self.id_alvo is None else f'ID {self.id_alvo}'
        cv2.putText(img, f'[{"AUTO" if self.auto else "MANUAL"}] alvo: {alvo_txt}  {fps:.0f} fps  '
                    f'{"SEM ROS" if self.args.sem_ros else self.args.topico}  | {self.mensagem}',
                    (12, h - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (230, 230, 230), 2)

    def rodar(self):
        if self.args.camera is None:
            self.args.camera = achar_webcam()
        cam = abrir_camera(self.args.camera)
        ok, frame = cam.read()
        if not ok:
            print(f'Nao abriu a camera {self.args.camera} (ocupada por outro programa, como Cheese '
                  'ou o navegador? ou outro indice: --camera 0, 2...)', flush=True)
            return
        h, w = frame.shape[:2]
        print(f'Camera {self.args.camera}: {w}x{h} @ {cam.get(cv2.CAP_PROP_FPS):.0f} fps pedidos',
              flush=True)
        det = DetectorTags(*carregar_calibracao(w, h))
        janela = 'Camera - AprilTag'
        cv2.namedWindow(janela, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(janela, 1280, 720)
        t_ant, fps = time.time(), 0.0
        try:
            while True:
                if not self.pub.ativo():
                    break                         # Ctrl+C / ROS encerrado
                ok, frame = cam.read()
                if not ok:
                    print('A camera parou de mandar imagens.', flush=True)
                    break
                agora = time.time()
                fps = 0.9 * fps + 0.1 / max(agora - t_ant, 1e-3)
                t_ant = agora

                cubos = []
                deteccoes = det.detectar(frame)
                vistos = sorted((d for d in deteccoes if d[0] != self.args.tag_plataforma),
                                key=lambda d: -cv2.contourArea(d[1]))
                self.pub.tags([d[0] for d in vistos])
                self.pub.cores({d[0]: cor_do_cubo(frame, d[1]) for d in vistos})   # COR_E_ENTREGA
                self.pub.posicoes({d[0]: int(d[1][:, 0].mean()) for d in vistos})   # TELA_CUBOS
                caixas = achar_caixas(frame)   # COR_CAIXAS
                self.pub.caixas(caixas)
                for k, (x, y, w, h), _ in caixas:
                    tinta = (0, 0, 255) if k == 'RED' else (255, 0, 0)
                    cv2.rectangle(frame, (x, y), (x + w, y + h), tinta, 3)
                    cv2.putText(frame, 'CAIXA ' + ('VERMELHA' if k == 'RED' else 'AZUL'), (x, max(25, y - 8)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.9, tinta, 2)
                for i, c, r, t in deteccoes:
                    if i == self.args.tag_plataforma:
                        p = ponto_no_plano(c, det.K, det.dist, self.R, self.t, self.args.altura_plataforma)
                        if p is not None:
                            self.pub.plataforma(*(float(v) for v in p))
                            cv2.polylines(frame, [c.astype(int)], True, (255, 0, 255), 3)
                            cv2.putText(frame, f'PLATAFORMA y={p[1] * 100:.1f} cm',
                                        tuple(int(v) for v in c[0] - [0, 14]),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 0, 255), 2)
                        continue
                    xyz = (centro_do_cubo(r, t, self.R, self.t) if self.args.pnp else
                           centro_pelo_pixel(c, det.K, det.dist, self.R, self.t,
                                             self.pub.apoio if getattr(self.pub, 'apoio', None) is not None
                                             else self.args.apoio))
                    if xyz is not None:
                        cubos.append(dict(id=i, cantos=c, rvec=r, tvec=t, xyz=xyz))
                if getattr(self.pub, 'ids_mudou', False):  # ALVO_IDS: pedido novo -> reenvia
                    self.pub.ids_mudou, self.ultimo_enviado, self.parado = False, None, (None, 0.0)
                alvo = self.escolher(cubos)
                if alvo is not None:
                    self.pub.alvo_id(alvo['id'])  # ALVO_IDS
                    self.pub.visto(*self.posicao_final(alvo))
                self.automatico(alvo)
                self.desenhar(frame, cubos, alvo, det, fps)
                cv2.imshow(janela, frame)

                k = cv2.waitKey(1) & 0xFF
                if k == ord('q') or cv2.getWindowProperty(janela, cv2.WND_PROP_VISIBLE) < 1:
                    break
                if k == ord('p'):
                    if alvo is None:
                        self.mensagem = 'Nenhum cubo alvo visivel.'
                    else:
                        self.enviar(alvo)
                elif k == ord('a'):
                    self.auto, self.ultimo_enviado = not self.auto, None
                    self.mensagem = 'Automatico LIGADO.' if self.auto else 'Automatico desligado.'
                elif ord('0') <= k <= ord('9'):
                    n = k - ord('0')
                    self.id_alvo = None if self.id_alvo == n else n
                    self.mensagem = f'Alvo: ID {n}.' if self.id_alvo is not None else 'Alvo: mais perto.'
        except KeyboardInterrupt:
            pass
        finally:
            cam.release()
            cv2.destroyAllWindows()
            self.pub.fechar()



def argumentos_sem_ros():
    """sys.argv sem os --ros-args que o ros2 launch/run acrescentam."""
    try:
        from rclpy.utilities import remove_ros_args
        return remove_ros_args(sys.argv)[1:]
    except ImportError:
        return sys.argv[1:]

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--camera', type=int, default=None,
                    help='indice /dev/videoN; sem ele, procura a "Web Camera"')
    ap.add_argument('--id', type=int, default=None, help='ID do AprilTag do cubo; sem ele, o mais perto')
    ap.add_argument('--apoio', type=float, default=0.0,
                    help='altura (m) da superficie onde estao os cubos: 0 = chao (padrao); mesa = tampo')
    ap.add_argument('--pnp', action='store_true',
                    help='metodo antigo: posicao pela pose 3D do tag (distancia ~11%% maior)')
    ap.add_argument('--z-medido', action='store_true',
                    help=f'com --pnp: usa o z medido em vez do cubo no chao (z={Z_CHAO})')
    ap.add_argument('--auto', action='store_true',
                    help='ja comeca enviando sozinho (cubo parado 1 s e que andou > 2 cm)')
    ap.add_argument('--topico', default=TOPICO,
                    help=f'onde publicar (padrao {TOPICO}; use /cubo_detectado com o alcance_cubo.py)')
    ap.add_argument('--tag-plataforma', type=int, default=None,
                    help=f'ID do AprilTag preso na plataforma Y; publica a posicao em {TOPICO_PLATAFORMA}')
    # 0.257: ajustada em 2026-11-20 pelo curso medido na trena, com a calibracao da camera feita com o robo
    # num suporte de ~5 cm. 2026-11-21, camera recalibrada no chao: 0.174 (com a 0.257 a camera via a
    # plataforma andar 12,35 cm quando andou 16 cm na trena, de -3 a +13 cm). ATENCAO: 0.174 e um valor
    # EFETIVO, nao a altura fisica (o tag esta a ~24 cm do chao): compensa o erro da calibracao da camera para
    # pontos altos. Ajustado junto com o --deslocamento -0.0346 do plataforma_y; recalibrando a camera, refazer.
    ap.add_argument('--altura-plataforma', type=float, default=0.174,
                    help='altura (m) do tag da plataforma em relacao ao chao (medir com a trena)')
    ap.add_argument('--sem-ros', action='store_true', help='nao publica no ROS, so mostra/imprime')
    App(ap.parse_args(argumentos_sem_ros())).rodar()


if __name__ == '__main__':
    main()
