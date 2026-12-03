#!/usr/bin/env python3
"""COR_CAIXAS (28/11): a camera reconhece as caixas azul e vermelha (manchas grandes de cor na parte
de cima da imagem), publica /camera/caixas e a missao registra. Uso: [--garra DIR] [--missao ARQ] [--desfazer]"""
import argparse, datetime, glob, os, shutil, sys
ap = argparse.ArgumentParser()
ap.add_argument('--camera', default=os.path.expanduser('~/robo_work_teste/garra/garra_coleta/garra_coleta/camera_cubo.py'))
ap.add_argument('--missao', default=os.path.expanduser('~/robo_jazzy_ws/ferramentas/missao/missao_tarefa_garra.py'))
ap.add_argument('--desfazer', action='store_true'); a = ap.parse_args(); C, M = a.camera, a.missao
if a.desfazer:
    for f in (C, M):
        b = sorted(glob.glob(f + '.bak_cor_caixas_*'))
        if not b: sys.exit('sem backup de ' + f)
        shutil.copy2(b[-1], f); print('voltou', b[-1])
    sys.exit()
c, m = open(C).read(), open(M).read()
if 'COR_CAIXAS' in c or 'COR_CAIXAS' in m: sys.exit('ja aplicado. Nada feito.')
def troca(t, de, por):
    assert t.count(de) == 1, 'trecho nao encontrado: ' + de
    return t.replace(de, por)
c = troca(c, "def cor_do_cubo(img, cantos):", '''def achar_caixas(img, area_min=0.008, y_max=0.45):
    """COR_CAIXAS (28/11): [(cor, (x, y, w, h), fracao_da_imagem)] das caixas. So vale mancha grande com o
    centro acima de y_max da altura (embaixo fica a garra, que tambem e laranja)."""
    alt, larg = img.shape[:2]
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    faixas = {'RED': [((0, 140, 60), (14, 255, 255)), ((165, 140, 60), (180, 255, 255))],
              'BLUE': [((88, 120, 40), (130, 255, 255))]}
    achadas = []
    for cor, fs in faixas.items():
        mask = sum(cv2.inRange(hsv, np.array(a), np.array(b)) for a, b in fs)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
        cont = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
        boas = []
        for k in cont:
            x, y, w, h = cv2.boundingRect(k)
            frac = cv2.contourArea(k) / (alt * larg)
            if frac >= area_min and (y + h / 2) < y_max * alt:
                boas.append((cor, (x, y, w, h), round(float(frac), 4)))
        if boas:
            achadas.append(max(boas, key=lambda d: d[2]))
    return sorted(achadas, key=lambda d: d[1][0])   # da esquerda para a direita


def cor_do_cubo(img, cantos):''')
c = troca(c, "    def fechar(self):\n        if self.no is not None:", '''    def caixas(self, lista):   # COR_CAIXAS
        if self.no is not None and self.rclpy.ok():
            import json
            from std_msgs.msg import String
            if not hasattr(self, 'pub_caixas'):
                self.pub_caixas = self.no.create_publisher(String, '/camera/caixas', 10)
            self.pub_caixas.publish(String(data=json.dumps(
                [{'cor': k, 'x': r[0] + r[2] // 2, 'y': r[1] + r[3] // 2, 'area': f} for k, r, f in lista])))

    def fechar(self):
        if self.no is not None:''')
c = troca(c, "   # COR_E_ENTREGA\n                for i, c, r, t in deteccoes:", """   # COR_E_ENTREGA
                caixas = achar_caixas(frame)   # COR_CAIXAS
                self.pub.caixas(caixas)
                for k, (x, y, w, h), _ in caixas:
                    tinta = (0, 0, 255) if k == 'RED' else (255, 0, 0)
                    cv2.rectangle(frame, (x, y), (x + w, y + h), tinta, 3)
                    cv2.putText(frame, 'CAIXA ' + ('VERMELHA' if k == 'RED' else 'AZUL'), (x, max(25, y - 8)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.9, tinta, 2)
                for i, c, r, t in deteccoes:""")
m = troca(m, "def main():\n", '''def caixas_camera(segundos=2.0):
    """COR_CAIXAS (28/11): cores de caixa vistas em pelo menos metade das leituras, esquerda -> direita."""
    import json
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=DOM_GARRA)
    no = rclpy.create_node('missao_caixas', context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(no)
    lidas = []
    no.create_subscription(String, '/camera/caixas', lambda x: lidas.append(json.loads(x.data)), 10)
    fim = time.monotonic() + segundos
    while time.monotonic() < fim:
        ex.spin_once(timeout_sec=0.1)
    ex.shutdown()
    no.destroy_node()
    rclpy.shutdown(context=ctx)
    xs = {}
    for leitura in lidas:
        for d in leitura:
            xs.setdefault(d['cor'], []).append(d['x'])
    return sorted((c for c, v in xs.items() if len(v) >= max(3, len(lidas) / 2)), key=lambda c: sum(xs[c]) / len(xs[c]))


def main():
''')
m = troca(m, """                if not todos:
                    evento('AVISO', 'nenhum cubo visto na %s' % mesa)
""", """                if not todos:
                    evento('AVISO', 'nenhum cubo visto na %s' % mesa)
                try:   # COR_CAIXAS
                    nomes = [{'RED': 'VERMELHA', 'BLUE': 'AZUL'}[k] for k in caixas_camera()]
                    if nomes:
                        evento('CAIXA', 'na %s, da esquerda para a direita: %s' % (mesa, ', '.join(nomes)))
                    else:
                        evento('AVISO', 'nenhuma caixa vista na %s' % mesa)
                except Exception as e:
                    evento('AVISO', 'leitura das caixas falhou: %s' % e)
""")
compile(c, C, 'exec'); compile(m, M, 'exec')
d = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
for f, t in ((C, c), (M, m)):
    shutil.copy2(f, f + '.bak_cor_caixas_' + d); open(f, 'w').write(t); print('aplicado', f)
