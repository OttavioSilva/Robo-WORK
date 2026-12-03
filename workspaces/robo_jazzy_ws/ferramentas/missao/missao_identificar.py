#!/usr/bin/env python3
"""MISSAO_IDENTIFICAR (26/11): le a tarefa YAML dos juizes, vai a mesa de origem dos cubos pedidos,
identifica pela camera (AprilTag) SO os IDs pedidos e volta ao FINISH. Nao mexe no braco.

Pedidos = objetos cuja mesa no finish_state e diferente da do start_state.
Navegacao no dominio 0 (/ir_para_area); camera no dominio --dominio-camera (/camera/tags_vistos).
Uso:  python3 missao_identificar.py tarefa.yaml --so-plano --traduzir WS_15=WS05
      python3 missao_identificar.py tarefa.yaml --traduzir WS_15=WS05
      python3 missao_identificar.py tarefa.yaml --so-camera      (so le a camera, robo parado)
"""
import argparse
import os
import sys
import time
from collections import Counter

import yaml

sys.path.insert(0, os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts'))
from executor_prova import chave_area, ler_tarefa  # noqa: E402

AREAS = os.path.expanduser('~/mapas/service_areas.yaml')


def olhar(dominio, pedidos, segundos, minimo=3):
    """Le /camera/tags_vistos por ate `segundos`. -> (Counter de quadros por ID, quadros recebidos)."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import Int32MultiArray
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=dominio)
    no = rclpy.create_node('missao_identificar_camera', context=ctx)
    vistos, quadros = Counter(), [0]

    def ao(m):
        quadros[0] += 1
        vistos.update(set(m.data))

    no.create_subscription(Int32MultiArray, '/camera/tags_vistos', ao, 10)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(no)
    fim = time.monotonic() + segundos
    while time.monotonic() < fim and not all(vistos[o] >= minimo for o in pedidos):
        ex.spin_once(timeout_sec=0.1)
    ex.shutdown()
    no.destroy_node()
    rclpy.shutdown(context=ctx)
    return vistos, quadros[0]


def relatar(pedidos, cores, vistos, quadros, minimo=3):
    print('Camera: %d leituras' % quadros)
    achados = [o for o in pedidos if vistos[o] >= minimo]
    for o in pedidos:
        print('  cubo %3d %-5s %s' % (o, cores.get(o, '?'),
              'IDENTIFICADO (%d leituras)' % vistos[o] if o in achados else 'NAO visto'))
    outros = sorted(i for i in vistos if i not in pedidos and vistos[i] >= minimo)
    if outros:
        print('  ignorados (nao pedidos): %s' % outros)
    return achados


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('tarefa')
    ap.add_argument('--traduzir', action='append', default=[], metavar='ARQ=MAPA')
    ap.add_argument('--so-plano', action='store_true')
    ap.add_argument('--so-camera', action='store_true')
    ap.add_argument('--tempo-camera', type=float, default=12.0)
    ap.add_argument('--dominio-camera', type=int, default=42)
    ap.add_argument('--timeout', type=float, default=200.0)
    a = ap.parse_args()
    t = ler_tarefa(a.tarefa)
    cores = {int(o['id']): o.get('color') for o in yaml.safe_load(open(a.tarefa)).get('objects') or []}
    pedidos = sorted(o for o in t['origem'] if o in t['destino'] and t['origem'][o] != t['destino'][o])
    if not pedidos:
        sys.exit('Nenhum cubo pedido na tarefa.')
    origens = sorted({t['origem'][o] for o in pedidos})
    trad = {chave_area(k): v.upper() for k, v in (x.split('=', 1) for x in a.traduzir)}
    cad = {chave_area(n): n for n in (yaml.safe_load(open(AREAS)) or {}).get('service_areas') or {}}
    rota = []
    for o in origens:
        k = trad.get(chave_area(o), o)
        rota.append((o, cad.get(chave_area(k))))
    print('Tarefa %s: cubos pedidos %s' % (t['id'], ', '.join('%d(%s)' % (o, cores.get(o)) for o in pedidos)))
    for orig, mesa in rota:
        print('  ir a %s%s' % (orig, ' (mesa %s no mapa)' % mesa if mesa else ' -> SEM MESA NO MAPA (use --traduzir)'))
    print('  identificar pela camera e voltar ao FINISH')
    if a.so_camera:
        relatar(pedidos, cores, *olhar(a.dominio_camera, pedidos, a.tempo_camera))
        return 0
    if any(m is None for _, m in rota):
        return 1
    if a.so_plano:
        return 0

    import rclpy
    from std_msgs.msg import String
    rclpy.init()
    no = rclpy.create_node('missao_identificar')
    pub = no.create_publisher(String, '/ir_para_area', 10)
    res = []
    no.create_subscription(String, '/ir_para_area/resultado', lambda m: res.append(m.data), 10)

    def ir(area):
        t0 = time.monotonic()
        while pub.get_subscription_count() == 0 and time.monotonic() - t0 < 15:
            rclpy.spin_once(no, timeout_sec=0.2)
        for _ in range(10):
            rclpy.spin_once(no, timeout_sec=0.1)
        res.clear()
        pub.publish(String(data=area))
        print('>>> indo para %s ...' % area, flush=True)
        t0 = time.monotonic()
        while time.monotonic() - t0 < a.timeout:
            rclpy.spin_once(no, timeout_sec=0.2)
            r = next((x for x in res if x.split()[0] == area), None)
            if r:
                print('<<< ' + r, flush=True)
                return r.split()[1] == 'SUCESSO'
        print('<<< %s sem resposta' % area)
        return False

    inicio, achados = time.monotonic(), []
    faltam = list(pedidos)
    for orig, mesa in rota:
        aqui = [o for o in faltam if t['origem'][o] == orig]
        if ir(mesa):
            achados += relatar(aqui, cores, *olhar(a.dominio_camera, aqui, a.tempo_camera))
    voltou = ir('FINISH')
    print('\n===== RESULTADO (%.0f s) =====' % (time.monotonic() - inicio))
    print('Identificados: %s | nao vistos: %s | FINISH: %s' % (
        achados or '-', [o for o in pedidos if o not in achados] or '-', 'SUCESSO' if voltou else 'FALHOU'))
    no.destroy_node()
    rclpy.shutdown()
    return 0 if voltou and len(achados) == len(pedidos) else 1


if __name__ == '__main__':
    sys.exit(main())
