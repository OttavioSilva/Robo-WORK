#!/usr/bin/env python3
"""MISSAO_MESAS (26/11): vai a cada mesa, identifica os cubos pela camera (AprilTag) e fica parado
`pausa_s` segundos (simula a garra pegando); no fim volta ao FINISH. NAO mexe no braco.

Navegacao no dominio 0 (/ir_para_area); camera no dominio 42 (/camera/tags_vistos).
Uso:  python3 missao_mesas.py ~/missoes/inspecao_fusion.yaml [--so-plano]
Ctrl+C para so a missao: o alinhador termina o movimento em andamento.
"""
import argparse
import os
import subprocess
import sys
import time

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from missao_identificar import olhar  # noqa: E402
from pegar_cubo_missao import pegar, definir_apoio  # noqa: E402
from avanco_fino import avancar  # noqa: E402

AVISO = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'aviso_tela.py')


def avisar(titulo, texto, cor='#00c853', segundos=15):
    subprocess.Popen([sys.executable, AVISO, titulo, texto, str(segundos), cor],
                     stderr=subprocess.DEVNULL, start_new_session=True)

AREAS = os.path.expanduser('~/mapas/service_areas.yaml')
PLATAFORMA = 256


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('missao')
    ap.add_argument('--so-plano', action='store_true')
    ap.add_argument('--timeout', type=float, default=200.0)
    ap.add_argument('--dominio-camera', type=int, default=42)
    a = ap.parse_args()
    m = yaml.safe_load(open(a.missao))
    mesas = [str(x).upper() for x in m['mesas']]
    cubos = [int(x) for x in m.get('cubos') or []]
    pausa = float(m.get('pausa_s', 8))
    voltar = bool(m.get('voltar', True))
    avanco = min(0.06, max(0.0, float(m.get('avancar_cm', 0)) / 100.0))
    altura = m.get('altura_mesa_cm')
    alvo_folga = None if m.get('folga_cm') is None else max(0.04, float(m['folga_cm']) / 100.0)   # FOLGA_ALVO
    quer_pegar, tentativas = bool(m.get('pegar', False)), int(m.get('tentativas', 2))
    cad = (yaml.safe_load(open(AREAS)) or {}).get('service_areas') or {}
    falta = [x for x in mesas if x not in cad]
    print('Rota: %s%s' % (' -> '.join(mesas), ' -> FINISH' if voltar else ''))
    print('Cubos: %s | parado %.0f s em cada mesa' % (cubos or 'qualquer', pausa))
    if quer_pegar:
        print('PEGAR: ligado, ate %d tentativas; o BRACO VAI SE MOVER' % tentativas)
    if falta:
        sys.exit('!!! Mesas que nao existem no mapa carregado: %s (tem: %s)' % (falta, sorted(cad)))
    if a.so_plano:
        return 0

    import rclpy
    from std_msgs.msg import String
    rclpy.init()
    no = rclpy.create_node('missao_mesas')
    pub = no.create_publisher(String, '/ir_para_area', 10)
    res = []
    no.create_subscription(String, '/ir_para_area/resultado', lambda msg: res.append(msg.data), 10)
    from geometry_msgs.msg import TwistStamped   # AVANCO_FINO
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    scans = []
    no.create_subscription(LaserScan, '/scan_front', scans.append, qos_profile_sensor_data)
    pub_vel = no.create_publisher(TwistStamped, '/cmd_vel', 10)
    if altura is not None:
        definir_apoio(a.dominio_camera, float(altura) / 100.0)
        print('Altura da mesa para a camera e a garra: %.0f cm' % float(altura))

    def ir(area):
        t0 = time.monotonic()
        while pub.get_subscription_count() == 0 and time.monotonic() - t0 < 15:
            rclpy.spin_once(no, timeout_sec=0.2)
        if pub.get_subscription_count() == 0:
            print('!!! alinhador nao esta rodando')
            return False
        for _ in range(10):
            rclpy.spin_once(no, timeout_sec=0.1)
        res.clear()
        pub.publish(String(data=area))
        print('\n>>> indo para %s ...' % area, flush=True)
        t0 = time.monotonic()
        while time.monotonic() - t0 < a.timeout:
            rclpy.spin_once(no, timeout_sec=0.2)
            r = next((x for x in res if x.split()[0] == area), None)
            if r:
                print('<<< ' + r, flush=True)
                return r.split()[1] == 'SUCESSO'
        print('<<< %s sem resposta' % area)
        return False

    inicio, tabela, pegadas, parar = time.monotonic(), [], [], False
    for mesa in mesas:
        if not ir(mesa):
            tabela.append((mesa, 'NAO ALINHOU', []))
            break
        if avanco > 0 or alvo_folga is not None:
            avancar(no, pub_vel, avanco, scans, folga_alvo=alvo_folga)
        print('    parado em %s por %.0f s: identificando (simulando a pegada)...' % (mesa, pausa), flush=True)
        t0 = time.monotonic()
        # minimo impossivel: le a camera durante a pausa inteira
        vistos, quadros = olhar(a.dominio_camera, cubos or [-1], pausa, minimo=10 ** 6)
        time.sleep(max(0.0, pausa - (time.monotonic() - t0)))
        ids = sorted(i for i, n in vistos.items() if n >= 3 and i != PLATAFORMA and (not cubos or i in cubos))
        if quadros == 0:
            print('    !!! camera sem leituras (camera_cubo rodando no dominio %d?)' % a.dominio_camera)
        print('    %s: cubos identificados: %s (%d leituras)' % (mesa, ids or 'nenhum', quadros), flush=True)
        for i in ids:   # AVISO_CUBO (26/11): janela verde grande por 15 s
            print('\n' + '*' * 46 + '\n***  CUBO %d IDENTIFICADO na %s\n' % (i, mesa) + '*' * 46, flush=True)
            avisar('CUBO %d IDENTIFICADO' % i, 'na %s' % mesa)
        if quer_pegar:   # PEGAR_NA_MISSAO (26/11)
            if not ids:
                pegadas.append((mesa, None, 'nao identificado: nao tentei pegar'))
            for i in ids[:1]:   # a garra leva um cubo por vez
                r = pegar(a.dominio_camera, i, tentativas)
                pegadas.append((mesa, i, r))
                if r == 'sem_confirmacao':
                    avisar('CUBO %d: CONFIRA NA GARRA' % i, 'a garra terminou, mas nao da para confirmar se pegou', '#ff8f00')
                else:
                    avisar('NAO PEGUEI O CUBO %d' % i, r, '#d50000')
                if r == 'sem_resposta':
                    parar = True
        tabela.append((mesa, 'OK', ids))
        if parar:
            print('!!! Braco em estado desconhecido: o robo NAO vai sair da mesa. Recolha o braco antes.')
            break
    voltou = ir('FINISH') if voltar and not parar and tabela and tabela[-1][1] == 'OK' else None
    print('\n===== RESUMO (%.0f s) =====' % (time.monotonic() - inicio))
    for mesa, estado, ids in tabela:
        print('  %-6s %-12s cubos: %s' % (mesa, estado, ids or '-'))
    for mesa, i, r in pegadas:
        print('  pegada %s cubo %s: %s' % (mesa, i, r))
    for mesa in mesas[len(tabela):]:
        print('  %-6s nao visitada' % mesa)
    print('  FINISH %s' % {True: 'SUCESSO', False: 'FALHOU', None: 'nao enviado'}[voltou])
    no.destroy_node()
    rclpy.shutdown()
    return 0 if voltou is not False and all(e == 'OK' for _, e, _ in tabela) else 1


if __name__ == '__main__':
    sys.exit(main())
