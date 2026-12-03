#!/usr/bin/env python3
"""OBSTACULO_CONFIRMA (27/11/2026) - encosto: 'obstaculo antes da face' so com >= 2 pontos em 2 scans seguidos.

Log 27/11 11:29 WS06: face a 20 cm, alinhado, 0,5 s depois 'Encosto abortado: obstaculo antes da face WS'.
O teste abortava com 1 retorno em 1 scan na faixa para-choque..face-5 cm (x 0,365-0,52), justo onde comeca o
alcance minimo do Delta-2D (LiDAR em x 0,33 + 0,15 m). Hipotese (sem bag): retorno espurio. Caixa real 5x5 cm a
<= 50 cm = ~5 raios: continua pega em 2 scans (~0,34 s, ~1 cm a 0,03 m/s).
Desligar: ros2 param set /alinhador_passagem obstaculo_confirma false
Uso: python3 aplicar_obstaculo_confirma.py [--desfazer]   (mexe em face_ws.py e alinhador_passagem.py)"""
import os, sys, subprocess
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _patch_texto import rodar
D = os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts/')
FACE = [
    ("def obstaculo_antes_da_face(pts,med,para_choque=.365):\n"
     "    \"\"\"Um retorno entre para-choque e WS no corredor frontal basta para parar.\"\"\"\n",
     "def obstaculo_antes_da_face(pts,med,para_choque=.365,min_pts=1):   # OBSTACULO_CONFIRMA: min_pts\n"
     "    \"\"\"Retornos (>= min_pts) entre para-choque e WS no corredor frontal: distancia do mais perto.\"\"\"\n"),
    ("    return min(gaps) if gaps else None\n",
     "    return min(gaps) if len(gaps)>=max(1,min_pts) else None   # OBSTACULO_CONFIRMA\n"),
]
ALI = [
    ("            self.declare_parameter('giro_final_alinhador', True)  # v3.32 GIRO_FINAL nas mesas\n",
     "            self.declare_parameter('giro_final_alinhador', True)  # v3.32 GIRO_FINAL nas mesas\n"
     "            self.declare_parameter('obstaculo_confirma', True)   # OBSTACULO_CONFIRMA (27/11): 2 pontos x 2 scans\n"),
    ("                        enc.obstaculo = obstaculo_antes_da_face(sc[1],med,enc.pc)\n",
     "                        if self.p('obstaculo_confirma'):   # OBSTACULO_CONFIRMA (27/11)\n"
     "                            obs_c = obstaculo_antes_da_face(sc[1],med,enc.pc,min_pts=2)\n"
     "                            enc.obs_n = getattr(enc, 'obs_n', 0) + 1 if obs_c is not None else 0\n"
     "                            if obs_c is not None and enc.obs_n < 2:\n"
     "                                self.get_logger().info('ENCOSTAR %s: OBSTACULO_CONFIRMA: retorno a %.0f cm antes da face: confiro no proximo scan' % (nome, 100 * obs_c))\n"
     "                            enc.obstaculo = obs_c if enc.obs_n >= 2 else None\n"
     "                        else:\n"
     "                            enc.obstaculo = obstaculo_antes_da_face(sc[1],med,enc.pc)\n"),
]
if __name__ == '__main__':
    arg = sys.argv[1:]
    if '--arquivo' in arg: sys.exit('use --face/--ali para copias')
    fa = [D + 'face_ws.py']; al = [D + 'alinhador_passagem.py']
    for i, a in enumerate(arg):
        if a == '--face': fa = [arg[i + 1]]
        if a == '--ali': al = [arg[i + 1]]
    desf = ['--desfazer'] if '--desfazer' in arg else []
    sys.argv = [sys.argv[0], '--arquivo', fa[0]] + desf
    try: rodar('obstaculo_confirma', 'OBSTACULO_CONFIRMA', fa[0], FACE, doc=__doc__)
    except SystemExit as e:
        if e.code: raise
    sys.argv = [sys.argv[0], '--arquivo', al[0]] + desf
    rodar('obstaculo_confirma', 'OBSTACULO_CONFIRMA', al[0], ALI, doc=__doc__)
