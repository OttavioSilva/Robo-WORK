"""GARRA_VARREDURA (28/11): a missao usa a tela da varredura (http://localhost:8092) para pegar/guardar/deixar.
O robo (dominio 0) so se ajusta de leve (frente/tras e de lado) para o cubo cair no alcance da garra."""
import json
import math
import os
import time
import urllib.request

URL = os.environ.get('VARREDURA_URL', 'http://localhost:8092')
FRENTE = 0.275          # borda da frente do robo no referencial da garra (m)
LIDAR_X = 0.33
MAX_FRENTE, MAX_LADO = 0.12, 0.15


def estado():
    return json.load(urllib.request.urlopen(URL + '/estado', timeout=4))


def post(acao, **v):
    r = urllib.request.Request(URL + '/' + acao, data=json.dumps(v).encode(), headers={'Content-Type': 'application/json'})
    return json.load(urllib.request.urlopen(r, timeout=8))['msg']


def pronta():
    """(True, '') se da para usar na missao; senao (False, motivo)."""
    try:
        s = estado()
    except Exception as e:   # noqa: BLE001
        return False, 'tela :8092 fora do ar (%s)' % type(e).__name__
    if s.get('simulado') and not os.environ.get('VARREDURA_PERMITE_SIM'):
        return False, 'tela em modo simulado'
    if s.get('sem_garra'):
        return False, s['sem_garra']
    c = s['cfg'].get('calibrado') or {}
    if not (c.get('esq') and c.get('dir')):
        return False, 'lado da plataforma nao calibrado'
    return True, ''


def fazer(acao, timeout, **v):
    """Executa uma acao da tela e espera. -> (ok, mensagem). No tempo esgotado manda PARAR."""
    msg = post(acao, **v)
    if not msg.endswith('...'):
        return False, msg
    fim = time.monotonic() + timeout
    while time.monotonic() < fim:
        time.sleep(0.4)
        s = estado()
        if not s.get('fazendo') and s.get('ultimo') and s['ultimo'][0] == acao:
            return s['ultimo'][1], s['ultimo'][2]
    post('parar')
    time.sleep(1.5)
    return False, 'tempo esgotado em %s' % acao


def braco_recolhido():
    """Antes de o robo andar: braco na pronta."""
    try:
        post('parar') if estado().get('fazendo') else None
        time.sleep(0.5)
        return fazer('pronta', 20.0)
    except Exception as e:   # noqa: BLE001
        return False, str(e)


def ajuste(cubo_xy, cfg):
    """Quanto o robo precisa andar (frente, esquerda) para o cubo cair no alcance. (0, 0) = ja esta."""
    x, y = cubo_xy
    m = cfg['mesas'][str(cfg['mesa'])]
    xa, xb = m['ini'][0] + 0.01, m['fim'][0] - 0.005
    frente = x - xb if x > xb else x - xa if x < xa else 0.0
    ya, yb = cfg['plat_min'] + 0.01, cfg['plat_max'] - 0.01
    lado = y - yb if y > yb else y - ya if y < ya else 0.0
    return frente, lado


def lado_livre(pontos, d):
    """pontos (x, y) do LiDAR no referencial do robo: ha 7 cm de folga para andar d metros de lado?"""
    return not any(-0.215 < x < 0.375 and 0.30 < math.copysign(1, d) * y < 0.325 + abs(d) + 0.07 for x, y in pontos)


def pegar(cubo, mesa_cm, andar, log, timeout=100.0):
    """andar(frente_m, lado_m) move o robo. -> (resultado, slot): resultado 'ok' ou o motivo."""
    post('mesa', cm=mesa_cm)
    for tentativa in (1, 2):
        time.sleep(0.6)   # GARRA_RAPIDA_VARREDURA
        s = estado()
        if str(mesa_cm) not in s['cfg']['mesas']:
            return 'sem varredura para a mesa de %s cm' % mesa_cm, None
        c = s.get('cubo')
        if c:
            f, l = ajuste(c, s['cfg'])
            if abs(f) > MAX_FRENTE or abs(l) > MAX_LADO:
                return 'cubo longe demais para ajustar (frente %.0f cm, lado %.0f cm)' % (f * 100, l * 100), None
            if f or l:
                log('ajusto o robo: %.0f cm a frente, %.0f cm a esquerda' % (f * 100, l * 100))
                andar(f, l)
                time.sleep(1.0)
        antes = list(estado()['cfg']['ocupados'])
        ok, msg = fazer('pegar_guardar', timeout, id=cubo)
        if ok:
            depois = estado()['cfg']['ocupados']
            slot = next((i for i, (a, b) in enumerate(zip(antes, depois)) if not a and b), None)
            return 'ok', slot
        if 'NA GARRA' in msg:   # COR_E_ENTREGA: nao tentar de novo (abriria a pinca)
            log(msg)
            return 'na_garra', None
        log('tentativa %d: %s' % (tentativa, msg))
        braco_recolhido()
        if 'tempo esgotado' in msg or 'slots' in msg or '/joint_states' in msg:
            break
    return msg, None


def deixar(slot, mesa_cm, timeout=80.0):
    post('mesa', cm=mesa_cm)
    ok, msg = (fazer('deixar', timeout) if slot == 'garra' else fazer('tirar_deixar', timeout, n=slot))
    if not ok:
        braco_recolhido()
    return 'ok' if ok else msg
