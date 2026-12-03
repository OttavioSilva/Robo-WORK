#!/usr/bin/env python3
"""TELA_CUBOS (28/11): no modo so reconhecimento, uma tela unica com os cubos, da esquerda para a
direita. A camera publica /camera/tags_x. Uso: [--camera ARQ] [--missao ARQ] [--desfazer]"""
import argparse, datetime, glob, os, shutil, sys
ap = argparse.ArgumentParser()
ap.add_argument('--camera', default=os.path.expanduser('~/robo_work_teste/garra/garra_coleta/garra_coleta/camera_cubo.py'))
ap.add_argument('--missao', default=os.path.expanduser('~/robo_jazzy_ws/ferramentas/missao/missao_tarefa_garra.py'))
ap.add_argument('--desfazer', action='store_true'); a = ap.parse_args(); C, M = a.camera, a.missao
if a.desfazer:
    for f in (C, M):
        b = sorted(glob.glob(f + '.bak_tela_cubos_*'))
        if not b: sys.exit('sem backup de ' + f)
        shutil.copy2(b[-1], f); print('voltou', b[-1])
    sys.exit()
c, m = open(C).read(), open(M).read()
if 'TELA_CUBOS' in c or 'TELA_CUBOS' in m: sys.exit('ja aplicado. Nada feito.')
def troca(t, de, por):
    assert t.count(de) == 1, 'trecho nao encontrado: ' + de
    return t.replace(de, por)
c = troca(c, "    def caixas(self, lista):   # COR_CAIXAS\n", '''    def posicoes(self, d):   # TELA_CUBOS: {id: x do centro na imagem}
        if self.no is not None and self.rclpy.ok():
            import json
            from std_msgs.msg import String
            if not hasattr(self, 'pub_x'):
                self.pub_x = self.no.create_publisher(String, '/camera/tags_x', 10)
            self.pub_x.publish(String(data=json.dumps({str(k): v for k, v in d.items()})))

    def caixas(self, lista):   # COR_CAIXAS
''')
c = troca(c, "                caixas = achar_caixas(frame)   # COR_CAIXAS\n",
"""                self.pub.posicoes({d[0]: int(d[1][:, 0].mean()) for d in vistos})   # TELA_CUBOS
                caixas = achar_caixas(frame)   # COR_CAIXAS
""")
m = troca(m, "def main():\n", '''def x_cubos(segundos=1.0):
    """TELA_CUBOS (28/11): {id: x na imagem} lido de /camera/tags_x."""
    import json
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=DOM_GARRA)
    no = rclpy.create_node('missao_posicoes', context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(no)
    xs = {}
    no.create_subscription(String, '/camera/tags_x',
                           lambda x: xs.update({int(k): v for k, v in json.loads(x.data).items()}), 10)
    fim = time.monotonic() + segundos
    while time.monotonic() < fim:
        ex.spin_once(timeout_sec=0.1)
    ex.shutdown()
    no.destroy_node()
    rclpy.shutdown(context=ctx)
    return xs


def main():
''')
m = troca(m, "    def identificado(cubo, mesa, extra=''):\n", "    def identificado(cubo, mesa, extra='', tela=True):\n")
m = troca(m, "        avisar('CUBO %d %s' % (cubo, nome), 'na %s%s' % (mesa, extra), tom)\n",
"""        if tela:   # TELA_CUBOS
            avisar('CUBO %d %s' % (cubo, nome), 'na %s%s' % (mesa, extra), tom)
        return nome
""")
m = troca(m, """                for c in todos:
                    if vistos.get(c, 0) >= 3:
                        identificado(c, mesa)
                    else:
                        evento('AVISO', 'cubo %d NAO visto na %s' % (c, mesa))
""", """                try:   # TELA_CUBOS: da esquerda para a direita
                    xs = x_cubos() if todos else {}
                except Exception as e:
                    xs = {}
                    evento('AVISO', 'sem a posicao dos cubos: %s' % e)
                colunas = []
                for c in sorted(todos, key=lambda k: (xs.get(k, 1e9), k)):
                    if vistos.get(c, 0) >= 3:
                        colunas.append('%d:%s' % (c, identificado(c, mesa, tela=False)))
                    else:
                        evento('AVISO', 'cubo %d NAO visto na %s' % (c, mesa))
                if colunas:
                    import subprocess
                    subprocess.Popen([sys.executable, os.path.join(AQUI, 'aviso_cubos.py'), mesa] + colunas,
                                     stderr=subprocess.DEVNULL, start_new_session=True)
""")
compile(c, C, 'exec'); compile(m, M, 'exec')
d = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
for f, t in ((C, c), (M, m)):
    shutil.copy2(f, f + '.bak_tela_cubos_' + d); open(f, 'w').write(t); print('aplicado', f)
