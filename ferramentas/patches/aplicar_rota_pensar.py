#!/usr/bin/env python3
"""ROTA_PENSAR (27/11): planner bem mais longo que a rota do mapa -> parado, limpa os costmaps e replaneja
ate 3x antes de aceitar a volta; fica com o caminho mais curto. Uso: [--desfazer] [--arquivo copia]"""
import argparse, glob, os, shutil, sys, time
ap = argparse.ArgumentParser()
ap.add_argument('--desfazer', action='store_true')
ap.add_argument('--arquivo', default=os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts/alinhador_passagem.py'))
a = ap.parse_args()
f = a.arquivo
if a.desfazer:
    b = sorted(glob.glob(f + '.bak_rota_pensar_*'))
    if not b:
        sys.exit('sem backup')
    shutil.copy(b[-1], f)
    sys.exit(print('voltei', b[-1]))
s = open(f).read()
if 'ROTA_PENSAR' in s:
    sys.exit(print('ja aplicado'))
A = "                livre_v2 = False   # PLANNER_LIVRE_V2 (26/11)\n"
B = "            self.declare_parameter('rota_mapa', True)           # ROTA_MAPA\n"
if s.count(A) != 1 or s.count(B) != 1:
    sys.exit('trecho nao encontrado: nada mudado')
novo = '''                # ROTA_PENSAR (27/11): antes de aceitar a volta longa, parado: limpa costmaps e replaneja
                espera = float(self.p('rota_pensar_s'))
                if rota is not None and pontos is not None and espera > 0:
                    limite = 1.3 * _comp_rota(rota) + 0.5
                    for k in range(3):
                        if _comp_rota(pontos) <= limite or self._novo_goal_chegou():
                            break
                        self.get_logger().info('ROTA_PENSAR %d/3: planner %.1f m x mapa %.1f m: parado, limpo e '
                                               'replanejo' % (k + 1, _comp_rota(pontos), _comp_rota(rota)))
                        self._parar()
                        self._limpar_costmaps()
                        time.sleep(espera)
                        novo_c = self._caminho(goal)
                        if novo_c and _comp_rota(novo_c) < _comp_rota(pontos):
                            pontos = novo_c
                            self.get_logger().info('ROTA_PENSAR: achei um caminho de %.1f m' % _comp_rota(pontos))
'''
s = s.replace(A, novo + A).replace(B, B + "            self.declare_parameter('rota_pensar_s', 2.0)       # ROTA_PENSAR (27/11): s parado por tentativa; 0 = como antes\n")
compile(s, f, 'exec')
shutil.copy(f, f + '.bak_rota_pensar_' + time.strftime('%Y%m%d_%H%M%S'))
open(f, 'w').write(s)
print('ROTA_PENSAR aplicado')
