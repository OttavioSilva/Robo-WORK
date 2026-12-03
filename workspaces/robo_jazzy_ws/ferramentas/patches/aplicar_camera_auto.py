#!/usr/bin/env python3
"""CAMERA_AUTO (28/11): sem o Arduino da garra, o painel sobe so a camera junto com o Nav2
e libera o 'SO RECONHECENDO OS CUBOS'. Uso: python3 aplicar_camera_auto.py [--pasta DIR] [--desfazer]"""
import argparse, datetime, glob, os, py_compile, shutil, sys, tempfile
M = 'CAMERA_AUTO'
ap = argparse.ArgumentParser(); ap.add_argument('--pasta', default=os.path.expanduser('~/MISSAO_TAREFA'))
ap.add_argument('--desfazer', action='store_true'); a = ap.parse_args()
P, H, S = (os.path.join(a.pasta, n) for n in ('painel_robo.py', 'painel_robo.html', 'camera.sh'))
if a.desfazer:
    for f in (P, H):
        b = sorted(glob.glob(f + '.bak_camera_auto_*'))
        if not b: sys.exit('sem backup de ' + f)
        shutil.copy2(b[-1], f); print('voltou', b[-1])
    if os.path.exists(S): os.remove(S)
    sys.exit()
p, h = open(P).read(), open(H).read()
if M in p or M in h: sys.exit('ja aplicado. Nada feito.')
def troca(t, de, por):
    assert t.count(de) == 1, 'trecho nao encontrado (ou repetido): ' + de
    return t.replace(de, por)
p = troca(p, "def pasta_garra_interna(pasta):", """def pronta_camera():   # CAMERA_AUTO
    return bool(pgrep('lib/garra_coleta/[c]amera_cubo'))


def pasta_garra_interna(pasta):""")
p = troca(p, "    # MAPA_RODANDO:", """    comp['camera'] = {'pronto': pronta_camera()}   # CAMERA_AUTO
    # MAPA_RODANDO:""")
p = troca(p, """        garra = 'bash %s/garra.sh' % D
""", """        garra = 'bash %s/garra.sh' % D
        if not os.path.exists(GARRA_PORTA):   # CAMERA_AUTO: sem braco, so a camera
            garra = 'bash %s/camera.sh' % D
""")
p = troca(p, """        if nome == 'nav':
            return subir('nav', nav)
""", """        if nome == 'nav':
            r = subir('nav', nav)
            if not pronta_camera():   # CAMERA_AUTO
                r += ' | ' + subir('garra', garra)
            return r
""")
p = troca(p, """            if not forcar and not (s['comp']['nav']['pronto'] and s['comp']['garra']['pronto']):
""", """            olho = 'garra' if q.get('garra', ['0'])[0] == '1' else 'camera'   # CAMERA_AUTO
            if not forcar and not (s['comp']['nav']['pronto'] and (s['comp'][olho]['pronto'] or s['comp']['garra']['pronto'])):
""")
h = troca(h, """  el.querySelector('small').textContent=c.pronto?'PRONTO':c.vivo?'subindo...':'parado'}""",
          """  el.querySelector('small').textContent=c.pronto?'PRONTO':id=='garra'&&s.comp.camera.pronto?'SÓ CÂMERA':c.vivo?'subindo...':'parado'}""")
h = troca(h, """$('m_com').disabled=$('m_rec').disabled=!ok;""",
          """$('m_com').disabled=!ok;/* CAMERA_AUTO */$('m_rec').disabled=!(s.comp.nav.pronto&&(s.comp.camera.pronto||s.comp.garra.pronto)&&!s.comp.missao.vivo&&!!s.tarefa);""")
with tempfile.NamedTemporaryFile('w', suffix='.py', delete=False) as t: t.write(p)
py_compile.compile(t.name, doraise=True); os.remove(t.name)
d = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
for f, txt in ((P, p), (H, h)):
    shutil.copy2(f, f + '.bak_camera_auto_' + d); open(f, 'w').write(txt)
open(S, 'w').write("""#!/usr/bin/env bash
# CAMERA_AUTO (28/11): so a camera (dominio 42), para reconhecer cubos sem o braco.
source /opt/ros/jazzy/setup.bash; source ~/robo_work_teste/garra/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONUNBUFFERED=1 DISPLAY=${DISPLAY:-:0} GARRA_CAM_RES=1280x720
echo ">>> so a camera (garra desligada)"
exec ros2 launch garra_coleta camera_cubo.launch.py apoio:=0.15
""")
os.chmod(S, 0o755); print('aplicado em', a.pasta)
