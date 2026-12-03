#!/usr/bin/env python3
"""TESTE_SLOTS_MESAS (26/11): movimentos de guardar nos 3 slots e entregar nas mesas de 5/10/15 cm.

Teste SEM cubo nos dedos (o cubo fica na mao de quem testa). Cada movimento espera Enter;
's' + Enter pula o passo, 'q' + Enter encerra. Nao mexe na base do robo.

Precisa rodando (mesmo ROS_DOMAIN_ID): garra_real.launch.py e, para os slots, plataforma_y +
camera_cubo (a camera mede o tag da plataforma). Entregas: chama
  ros2 run garra_coleta pegar_cubo <x> <altura+0.021> --entregar
que e o mesmo caminho do /entregar_cubo usado pelo executor_prova.

    python3 scripts/teste_slots_mesas.py                  # slots e mesas
    python3 scripts/teste_slots_mesas.py --so-mesas       # pula os slots
    python3 scripts/teste_slots_mesas.py --so-slots --slots 1
"""

import argparse
import os
import subprocess
import sys
import time

import rclpy
import yaml
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from std_msgs.msg import Float64, String

from garra_coleta.cliente_garra import LIMITES, PRONTA, SUCESSO, ClienteGarra

ARQ = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'garra_coleta', 'config', 'slots.yaml')
ABERTA, FECHADA = 1.0471975511965976, 1.5707963267948966
MEIO_CUBO = 0.021


def perguntar(texto):
    r = input('\n>>> %s  [Enter = faz | s = pula | q = sai] ' % texto).strip().lower()
    if r == 'q':
        raise KeyboardInterrupt
    return r != 's'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--slots', type=int, nargs='*', default=[0, 1, 2])
    ap.add_argument('--alturas', type=float, nargs='*', default=[0.05, 0.10, 0.15])
    ap.add_argument('--x', type=float, default=0.445, help='x da entrega (m, robo_base), o do executor')
    ap.add_argument('--velocidade', type=float, default=0.1)
    ap.add_argument('--so-slots', action='store_true')
    ap.add_argument('--so-mesas', action='store_true')
    args = ap.parse_args()
    cfg = yaml.safe_load(open(ARQ)) or {}

    rclpy.init()
    c = ClienteGarra('teste_slots_mesas')
    c.aguardar()
    dedos = ActionClient(c, GripperCommand, '/garra_dedos_controller/gripper_cmd')
    pub_plat = c.create_publisher(Float64, '/garra/plataforma_y/alvo', 10)
    res_plat = []
    c.create_subscription(String, '/garra/plataforma_y/resultado', lambda m: res_plat.append(m.data), 10)
    log = []

    def mover(nome, alvo):
        if not all(lo <= v <= hi for v, (lo, hi) in zip(alvo, LIMITES)):
            raise RuntimeError('%s fora dos limites das juntas' % nome)
        if not c.valido(alvo):
            raise RuntimeError('%s em colisao (MoveIt)' % nome)
        traj, cod = c.planejar_juntas(c.juntas_atuais(), alvo, velocidade=args.velocidade)
        if cod != SUCESSO:
            raise RuntimeError('planejamento de %s falhou (%d)' % (nome, cod))
        cod = c.executar(traj)
        if cod != SUCESSO:
            raise RuntimeError('execucao de %s falhou (%d)' % (nome, cod))

    def garra(pos):
        if not dedos.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('sem /garra_dedos_controller/gripper_cmd')
        g = GripperCommand.Goal()
        g.command.position, g.command.max_effort = pos, 1.0
        f = dedos.send_goal_async(g)
        rclpy.spin_until_future_complete(c, f, timeout_sec=5.0)
        if f.result() and f.result().accepted:
            rclpy.spin_until_future_complete(c, f.result().get_result_async(), timeout_sec=10.0)

    def plataforma(y, timeout=25.0):
        if not pub_plat.get_subscription_count():
            raise RuntimeError('ninguem escutando /garra/plataforma_y/alvo (plataforma_y rodando?)')
        del res_plat[:]
        pub_plat.publish(Float64(data=float(y)))
        fim = time.monotonic() + timeout
        while time.monotonic() < fim and not res_plat:
            rclpy.spin_once(c, timeout_sec=0.1)
        if not res_plat:
            raise RuntimeError('plataforma sem resposta em %.0f s' % timeout)
        if not res_plat[0].startswith('ok'):
            raise RuntimeError('plataforma: %s' % res_plat[0])
        return res_plat[0]

    def passo(nome, func):
        if not perguntar(nome):
            log.append((nome, 'pulado'))
            return
        t0 = time.monotonic()
        try:
            r = func()
            log.append((nome, 'ok %.1f s %s' % (time.monotonic() - t0, r or '')))
            print('    ok (%.1f s) %s' % (time.monotonic() - t0, r or ''))
        except RuntimeError as e:
            log.append((nome, 'FALHOU: %s' % e))
            print('    FALHOU: %s' % e)

    try:
        passo('braco para PRONTA e fechar os dedos', lambda: (mover('pronta', PRONTA), garra(FECHADA))[0])
        if not args.so_mesas:
            for s in args.slots:
                sl = (cfg.get('slots') or {}).get(s) or {}
                q, y = sl.get('juntas'), sl.get('y_plataforma')
                if q is None:
                    print('slot %d sem juntas em slots.yaml: pulado' % s)
                    continue
                if y is not None:
                    passo('SLOT %d: plataforma Y para %+.3f m' % (s, y), lambda y=y: plataforma(y))
                passo('SLOT %d: braco ate o slot (dedos fechados, como se tivesse o cubo)' % s,
                      lambda q=q, s=s: mover('slot %d' % s, [float(v) for v in q]))
                passo('SLOT %d: abrir os dedos (soltar no slot)' % s, lambda: garra(ABERTA))
                passo('SLOT %d: voltar para PRONTA e fechar os dedos' % s,
                      lambda: (mover('pronta', PRONTA), garra(FECHADA))[0])
        if not args.so_slots:
            for h in args.alturas:
                z = round(h + MEIO_CUBO, 3)
                passo('MESA %.0f cm: fechar os dedos (cubo "na mao")' % (h * 100), lambda: garra(FECHADA))

                def entregar(z=z):
                    r = subprocess.run(['ros2', 'run', 'garra_coleta', 'pegar_cubo', '%.3f' % args.x, '%.3f' % z,
                                        '--entregar', '--velocidade', '%.2f' % args.velocidade])
                    if r.returncode != 0:
                        raise RuntimeError('pegar_cubo --entregar saiu com %d' % r.returncode)
                passo('MESA %.0f cm: entregar em x=%.3f z=%.3f (desce, abre, recua, PRONTA)'
                      % (h * 100, args.x, z), entregar)
    except KeyboardInterrupt:
        print('\nencerrado')
    finally:
        print('\n===== resumo =====')
        for nome, r in log:
            print('%-70s %s' % (nome, r))
        c.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
