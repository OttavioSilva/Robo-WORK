"""Replay SO LEITURA das decisoes do destravar no bag arena_start_20261113: Estado reconstruido do bag ->
decidir() com Config antiga (como rodou) e nova (ORIENTAR_CAMINHO). Nao publica nada."""
import sys, math, datetime as dt, importlib.util, json
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from pathlib import Path
WS = Path.home() / 'robo_jazzy_ws'
BAG = sys.argv[1]
def carregar(p, nome):
    s = importlib.util.spec_from_file_location(nome, p); m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m
ra_novo = carregar(WS / 'src/robo_navigation/scripts/recuperacao_avancada.py', 'ra_novo')
ra_velho = carregar(WS / 'entregas/alinhador_autonomo_20261113/backup_antes/recuperacao_avancada.py', 'ra_velho')
sys.path.insert(0, str(WS / 'src/robo_navigation/scripts'))
import destravar_node as geo
# (hora da DECISAO no log, causas do DIAGNOSTICO, planner do diagnostico, apos_re, decisao registrada)
EVENTOS = [
 ('11:41:26.044', ['caminho_invalido', 'sem_caminho_global'], False, False, 'giro +40 (caminho +162)'),
 ('11:41:41.904', ['caminho_invalido', 'sem_caminho_global'], False, False, 're 30 cm'),
 ('11:41:52.954', ['caminho_invalido', 'dwb_sem_trajetoria', 'oscilacao'], True, False, 'giro +40 (caminho +157)'),
 ('11:42:34.478', ['caminho_invalido', 'dwb_sem_trajetoria', 'sem_progresso_fisico', 'frente_barrada'], True, False, 'giro -40 (caminho -53)'),
 ('11:43:50.516', ['caminho_invalido', 'sem_caminho_global'], False, False, 'lateral 40 cm dir'),
 ('11:44:20.280', ['caminho_invalido', 'dwb_sem_trajetoria', 'sem_progresso_fisico', 'frente_barrada'], True, False, 're 30 cm'),
 ('11:47:24.024', ['caminho_invalido', 'dwb_sem_trajetoria', 'sem_progresso_fisico', 'frente_barrada'], True, False, 're 30 cm'),
 ('11:47:56.427', ['caminho_invalido', 'dwb_sem_trajetoria', 'sem_progresso_fisico', 'frente_barrada'], True, False, 're 30 cm'),
]
def ns(h): return dt.datetime.strptime('2026-11-13 ' + h, '%Y-%m-%d %H:%M:%S.%f').timestamp() * 1e9
alvos = [ns(e[0]) for e in EVENTOS]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=BAG, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/scan_nav', '/plan', '/tf']))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
yawq = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
last = {}; snaps = {}; i = 0
while r.has_next() and i < len(alvos):
    t, data, tm = r.read_next()
    while i < len(alvos) and tm > alvos[i] - 0.5e9:   # foto: scan do robo parado, ~0,5 s antes da decisao
        snaps[i] = dict(last); i += 1
    m = deserialize_message(data, get_message(types[t]))
    if t == '/tf':
        for tr in m.transforms:
            k = (tr.header.frame_id, tr.child_frame_id)
            if k in (('map', 'odom'), ('odom', 'base_link')):
                last[k] = (tr.transform.translation.x, tr.transform.translation.y, yawq(tr.transform.rotation))
    else:
        last[t] = m
def compor(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])
cfg_base = dict(permitir_re=True, cobertura_re=0.65, re_max=0.30)
for k, (h, causas, plok, apos_re, registrado) in enumerate(EVENTOS):
    s = snaps.get(k, {})
    sc, pl = s.get('/scan_nav'), s.get('/plan')
    pose = compor(s[('map', 'odom')], s[('odom', 'base_link')])
    raios = ra_novo.Raios(sc.angle_min, sc.angle_increment, tuple(sc.ranges), max(sc.range_min, 0.146), sc.range_max, ra_novo.LASER, 0.0)
    pts = [(p.pose.position.x, p.pose.position.y) for p in pl.poses]
    x, y, yaw = pose
    alvo = next(((px, py) for px, py in pts if math.hypot(px - x, py - y) > 0.45), pts[-1])
    ang = math.atan2(math.sin(math.atan2(alvo[1] - y, alvo[0] - x) - yaw), math.cos(math.atan2(alvo[1] - y, alvo[0] - x) - yaw))
    out = []
    for nome, mod, extra in (('antes', ra_velho, {}), ('agora', ra_novo, {'giro_orientar': True})):
        rr = mod.Raios(sc.angle_min, sc.angle_increment, tuple(sc.ranges), max(sc.range_min, 0.146), sc.range_max, mod.LASER, 0.0)
        pts0 = rr.pontos()
        es = mod.Estado(raios=rr, ang_caminho=ang, causas=causas, bloqueadas=set(), planner_ok=plok, apos_re=apos_re,
                        dist=0.40, quina=mod.detectar_quina(pts0))
        d = mod.decidir(es, mod.Config(**cfg_base, **extra), getattr(geo, 'plano_contornar', None))
        out.append((nome, d))
    print('%s robo (%.2f, %.2f) yaw %+.0f | caminho %+.0f graus | planner %s | LOG: %s' % (h, x, y, math.degrees(yaw), math.degrees(ang), 'ok' if plok else 'sem', registrado))
    for nome, d in out:
        rec = '; '.join('%s: %s' % r for r in d.recusas if r[0] in ('orientar', 'giro'))
        print('    %-5s -> %-9s %s' % (nome, d.acao, d.motivo[:110]))
        if nome == 'agora' and rec: print('             recusas giro/orientar: ' + rec[:230])
