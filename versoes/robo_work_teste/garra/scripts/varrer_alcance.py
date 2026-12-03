#!/usr/bin/env python3
"""VARRER_ALCANCE (27/11): grade de pontos a frente do robo -> quais o MoveIt (o mesmo teste do pegar_cubo:
IK da pega + pre-pega + entrada reta + subida) consegue, e com quais inclinacoes. SO CONSULTA: o braco nao mexe.
Dominio 42 com a garra rodando. Uso: varrer_alcance.py [altura_mesa_m=0.05] [x_ini x_fim passo]
Saida: tabela na tela + CSV em ~/logs/alcance_<hora>.csv"""
import math
import os
import sys
import time

import rclpy

from garra_coleta import pegar_cubo as pc
from garra_coleta.cliente_garra import ClienteGarra

MESA = float(sys.argv[1]) if len(sys.argv) > 1 else 0.05
X0, X1, DX = (float(v) for v in sys.argv[2:5]) if len(sys.argv) > 4 else (0.36, 0.76, 0.02)
Z = MESA + 0.0225          # centro do cubo de 4,5 cm
Y = -0.029                 # plano da garra (Y_PLANO)


def main():
    rclpy.init()
    c = ClienteGarra('varrer_alcance')
    c.aguardar(20.0)
    col = pc.Coleta(c, 0.3)
    nome = os.path.expanduser('~/logs/alcance_%s.csv' % time.strftime('%Y%m%d_%H%M%S'))
    linhas = ['x,z,so_ik,completo,inclinacoes']
    print('Mesa %.3f m (cubo z=%.3f), y=%.3f. "IK" = so a pose da pega; "COMPLETO" = pega+pre-pega+entrada+subida' % (MESA, Z, Y))
    x = X0
    while x <= X1 + 1e-9:
        so_ik = [g for g in range(-90, 1, 10) if c.ik(pc.pose(x, Y, Z, math.radians(g)), pc.PRONTA, frame=pc.FRAME) is not None]
        val = [v['graus'] for v in col._inclinacoes_validas(x, Y, Z)] if so_ik else []
        print('x=%.2f (%2.0f cm da borda c/ robo a 6 cm)  IK:%-28s COMPLETO:%s' % (
            x, 100 * (x - 0.375 - 0.06), ','.join(map(str, so_ik)) or '-', ','.join(map(str, val)) or 'NAO'), flush=True)
        linhas.append('%.3f,%.3f,%d,%d,%s' % (x, Z, len(so_ik), len(val), ' '.join(map(str, val))))
        x += DX
    open(nome, 'w').write('\n'.join(linhas) + '\n')
    print('CSV:', nome)
    c.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
