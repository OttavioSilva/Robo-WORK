#!/usr/bin/env python3
"""COR_E_ENTREGA (28/11): a garra nao fica mais com o cubo sem destino, e o cubo aparece na cor dele.

Falha 13:34: tela :8092 fechada -> metodo antigo sem resposta -> entrega simulada com o cubo na garra.
- garra.sh sobe a tela da varredura e passa a plataforma para a camera;
- painel "com garra": so parte com a varredura pronta e um slot livre alcancavel (sem cair no metodo antigo);
- slot livre = so os que a plataforma alcanca; se falhar ao guardar, o cubo e entregue direto da garra;
- camera publica a cor (/camera/tags_cores); aviso e painel ficam vermelhos ou azuis (cinza = nao sei).

Uso: aplicar_cor_slot.py [--desfazer] [--casa DIR]. Depois: reiniciar painel e garra.
"""
import argparse
import glob
import os
import shutil
import subprocess
import sys
import time

MARCA = 'COR_E_ENTREGA'
WEB = 'robo_work_teste/garra/scripts/varredura_web.py'
CAM = 'robo_work_teste/garra/garra_coleta/garra_coleta/camera_cubo.py'
GV = 'robo_jazzy_ws/ferramentas/missao/garra_varredura.py'
MIS = 'robo_jazzy_ws/ferramentas/missao/missao_tarefa_garra.py'
PPY = 'MISSAO_TAREFA/painel_robo.py'
PHT = 'MISSAO_TAREFA/painel_robo.html'
GSH = 'MISSAO_TAREFA/garra.sh'

T = {
    WEB: [
        ("        livres = [i for i, v in enumerate(self.cfg['ocupados']) if v is None]\n        if livres:\n",
         "        s = yaml.safe_load(open(SLOTS))['slots']   # COR_E_ENTREGA: so os que a plataforma alcanca\n"
         "        livres = [i for i, v in enumerate(self.cfg['ocupados']) if v is None and self.cfg['plat_min'] - 0.005\n"
         "                  <= (s[i].get('y_plataforma') or 0.0) <= self.cfg['plat_max'] + 0.005]\n"
         "        if livres:\n"),
        ("            s = yaml.safe_load(open(SLOTS))['slots']\n            return min(", "            return min("),
        ("        raise RuntimeError('os 3 slots estao marcados como ocupados')\n",
         "        raise RuntimeError('sem slot livre ao alcance: esvazie os slots ou calibre o lado')\n"),
        ("        t1 = time.monotonic()\n        self.guardar()\n",
         "        t1 = time.monotonic()\n"
         "        antes = list(self.cfg['ocupados'])\n"
         "        try:\n"
         "            self.guardar()\n"
         "        except Parado:\n"
         "            raise\n"
         "        except Exception as e:   # slot ainda nao marcado = o cubo continua nos dedos\n"
         "            if self.cfg['ocupados'] == antes:\n"
         "                raise RuntimeError('NA GARRA: %s' % e)\n"
         "            raise\n"),
    ],
    CAM: [
        ("class DetectorTags", None),
        ("                self.pub.tags([d[0] for d in vistos])\n",
         "                self.pub.tags([d[0] for d in vistos])\n"
         "                self.pub.cores({d[0]: cor_do_cubo(frame, d[1]) for d in vistos})   # COR_E_ENTREGA\n"),
        ("    def fechar(self):\n        if self.no is not None:\n",
         "    def cores(self, d):\n"
         "        if self.no is not None and self.rclpy.ok():\n"
         "            import json\n"
         "            from std_msgs.msg import String\n"
         "            if not hasattr(self, 'pub_cores'):\n"
         "                self.pub_cores = self.no.create_publisher(String, '/camera/tags_cores', 10)\n"
         "            self.pub_cores.publish(String(data=json.dumps({str(k): v for k, v in d.items() if v})))\n"
         "\n"
         "    def fechar(self):\n        if self.no is not None:\n"),
        ("def pasta_config():\n",
         "def cor_do_cubo(img, cantos):\n"
         "    \"\"\"COR_E_ENTREGA: 'RED', 'BLUE' ou None pelo anel em volta da etiqueta (1,2x a 1,9x do quadrado).\"\"\"\n"
         "    centro = cantos.mean(axis=0)\n"
         "    fora = (centro + (cantos - centro) * 1.9).astype(np.int32)\n"
         "    x, y, w, h = cv2.boundingRect(fora)\n"
         "    x0, y0 = max(x, 0), max(y, 0)\n"
         "    rec = img[y0:y + h, x0:x + w]\n"
         "    if rec.size == 0:\n"
         "        return None\n"
         "    anel = np.zeros(rec.shape[:2], np.uint8)\n"
         "    cv2.fillConvexPoly(anel, fora - [x0, y0], 255)\n"
         "    cv2.fillConvexPoly(anel, (centro + (cantos - centro) * 1.2).astype(np.int32) - [x0, y0], 0)\n"
         "    hsv = cv2.cvtColor(rec, cv2.COLOR_BGR2HSV)\n"
         "    m, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]\n"
         "    forte = (anel > 0) & (s > 90) & (v > 40)\n"
         "    total = max(int((anel > 0).sum()), 1)\n"
         "    r = int((forte & ((m <= 10) | (m >= 165))).sum()) / total\n"
         "    b = int((forte & (m >= 95) & (m <= 135)).sum()) / total\n"
         "    if max(r, b) < 0.12 or max(r, b) < 2 * min(r, b):\n"
         "        return None\n"
         "    return 'RED' if r > b else 'BLUE'\n"
         "\n\n"
         "def pasta_config():\n"),
    ],
    GV: [
        ("        log('tentativa %d: %s' % (tentativa, msg))\n",
         "        if 'NA GARRA' in msg:   # COR_E_ENTREGA: nao tentar de novo (abriria a pinca)\n"
         "            log(msg)\n"
         "            return 'na_garra', None\n"
         "        log('tentativa %d: %s' % (tentativa, msg))\n"),
        ("def deixar(slot, mesa_cm, timeout=80.0):\n    post('mesa', cm=mesa_cm)\n    ok, msg = fazer('tirar_deixar', timeout, n=slot)\n",
         "def deixar(slot, mesa_cm, timeout=80.0):\n    post('mesa', cm=mesa_cm)\n"
         "    ok, msg = (fazer('deixar', timeout) if slot == 'garra' else fazer('tirar_deixar', timeout, n=slot))\n"),
    ],
    MIS: [
        ("    slots_cubo = {}   # id -> slot onde foi guardado\n",
         "    slots_cubo = {}   # id -> slot onde foi guardado ('garra' = ficou nos dedos)\n"
         "\n"
         "    def identificado(cubo, mesa, extra=''):\n"
         "        \"\"\"COR_E_ENTREGA: cor do arquivo da tarefa; sem ela, a que a camera ve.\"\"\"\n"
         "        cor = cores_tarefa.get(cubo) or cor_camera(cubo)\n"
         "        nome, tom = {'RED': ('VERMELHO', '#d32f2f'), 'BLUE': ('AZUL', '#1565c0')}.get(cor, ('cor?', '#616161'))\n"
         "        evento('CUBO', 'cubo %d %s IDENTIFICADO na %s' % (cubo, nome, mesa))\n"
         "        avisar('CUBO %d %s' % (cubo, nome), 'na %s%s' % (mesa, extra), tom)\n"
         "\n"
         "    cores_tarefa = {}\n"
         "    if a.tarefa != 'teste':\n"
         "        for o in (yaml.safe_load(open(a.tarefa)) or {}).get('objects') or []:\n"
         "            if isinstance(o, dict) and o.get('color'):\n"
         "                cores_tarefa[int(o['id'])] = str(o['color']).upper()\n"),
        ("                    evento('CUBO', 'cubo %d IDENTIFICADO na %s' % (c, mesa))\n"
         "                    avisar('CUBO %d IDENTIFICADO' % c, 'na %s' % mesa)\n",
         "                    identificado(c, mesa)\n"),
        ("                evento('CUBO', 'cubo %d IDENTIFICADO na %s' % (cubo, mesa))\n"
         "                avisar('CUBO %d IDENTIFICADO' % cubo, 'na %s: pegando' % mesa)\n"
         "                try:\n",
         "                identificado(cubo, mesa, ': pegando')\n"
         "                if 'garra' in slots_cubo.values():\n"
         "                    evento('PULADO', 'cubo %d: a garra ainda esta com um cubo' % cubo)\n"
         "                    return\n"
         "                try:\n"),
        ("                else:\n                    evento('PULADO', 'cubo %d: %s' % (cubo, r))\n",
         "                elif r == 'na_garra':\n"
         "                    slots_cubo[cubo] = 'garra'\n"
         "                    evento('AVISO', 'cubo %d nao foi para o slot: vou entregar direto da garra' % cubo)\n"
         "                else:\n                    evento('PULADO', 'cubo %d: %s' % (cubo, r))\n"),
        ("                evento('CUBO', 'cubo %d IDENTIFICADO na %s' % (cubo, mesa))\n"
         "                avisar('CUBO %d IDENTIFICADO' % cubo, 'na %s: pegando' % mesa)\n",
         "                identificado(cubo, mesa, ': pegando')\n"),
        ("def main():\n    ap = ",
         "def cor_camera(cubo, segundos=1.0):\n"
         "    \"\"\"COR_E_ENTREGA: cor mais lida em /camera/tags_cores para o cubo, ou None.\"\"\"\n"
         "    import json\n"
         "    from collections import Counter\n"
         "    import rclpy\n"
         "    from rclpy.executors import SingleThreadedExecutor\n"
         "    from std_msgs.msg import String\n"
         "    ctx = rclpy.Context()\n"
         "    rclpy.init(context=ctx, domain_id=DOM_GARRA)\n"
         "    no = rclpy.create_node('missao_cor', context=ctx)\n"
         "    ex = SingleThreadedExecutor(context=ctx)\n"
         "    ex.add_node(no)\n"
         "    votos = Counter()\n"
         "    no.create_subscription(String, '/camera/tags_cores',\n"
         "                           lambda m: votos.update([c for c in [json.loads(m.data).get(str(cubo))] if c]), 10)\n"
         "    fim = time.monotonic() + segundos\n"
         "    while time.monotonic() < fim and sum(votos.values()) < 8:\n"
         "        ex.spin_once(timeout_sec=0.1)\n"
         "    ex.shutdown()\n"
         "    no.destroy_node()\n"
         "    rclpy.shutdown(context=ctx)\n"
         "    return votos.most_common(1)[0][0] if votos else None\n"
         "\n\n"
         "def main():\n    ap = "),
    ],
    PPY: [
        ("    ('Alcance cubo', 'alcance_cubo', 'garra'),\n",
         "    ('Alcance cubo', 'alcance_cubo', 'garra'),\n    ('Tela varredura', 'varredura_web', 'garra'),   # COR_E_ENTREGA\n"),
        ("def acao(nome, q):\n",
         "def varredura_problema():\n"
         "    \"\"\"COR_E_ENTREGA: '' se a pegada por varredura pode rodar.\"\"\"\n"
         "    import urllib.request\n"
         "    try:\n"
         "        s = json.load(urllib.request.urlopen('http://localhost:8092/estado', timeout=4))\n"
         "        c = s['cfg']\n"
         "        if s.get('simulado') or s.get('sem_garra'):\n"
         "            return s.get('sem_garra') or 'varredura em modo simulado'\n"
         "        ys = yaml_slots()\n"
         "        if not any(o is None and c['plat_min'] - 0.005 <= ys[i] <= c['plat_max'] + 0.005\n"
         "                   for i, o in enumerate(c['ocupados'])):\n"
         "            return 'sem slot livre ao alcance: na tela :8092 esvazie os slots (ou calibre o lado)'\n"
         "    except Exception as ex:   # noqa: BLE001\n"
         "        return 'tela da varredura (:8092) fora do ar: %s' % type(ex).__name__\n"
         "    return ''\n"
         "\n\n"
         "def yaml_slots():\n"
         "    import yaml\n"
         "    d = yaml.safe_load(open(H + '/robo_work_teste/garra/garra_coleta/config/slots.yaml'))\n"
         "    return {i: s.get('y_plataforma') or 0.0 for i, s in d['slots'].items()}\n"
         "\n\n"
         "def acao(nome, q):\n"),
        ("            r = subir('missao', ROS + 'python3 %s \"%s\" %s--eventos",
         "            if com_garra and varredura_problema():\n"
         "                return 'NAO INICIEI: %s' % varredura_problema()\n"
         "            r = subir('missao', ROS + 'python3 %s \"%s\" %s--eventos"),
        ("% (MISSAO, t, '' if com_garra else '--sem-manipulacao ', extra))",
         "% (MISSAO, t, '--garra varredura ' if com_garra else '--sem-manipulacao ', extra))"),
    ],
    PHT: [
        ("</style></head><body>\n",
         "/* COR_E_ENTREGA */\n.cubo{background:#616161;color:#fff}.cubo.VERMELHO{background:#d32f2f}.cubo.AZUL{background:#1565c0}\n"
         ".CUBO .tag{background:#616161;color:#fff}.CUBO.VERMELHO .tag{background:#d32f2f}.CUBO.AZUL .tag{background:#1565c0}\n"
         "</style></head><body>\n"),
        (".map(e=>e.texto.match(/cubo (\\d+)/)[1]))].map(c=>`<span class=\"cubo\">✔ cubo ${c}</span>`).join('');",
         ".map(e=>e.texto.match(/cubo (\\d+( VERMELHO| AZUL)?)/)[1]))].map(c=>`<span class=\"cubo ${c.split(' ')[1]||''}\">✔ cubo ${c}</span>`).join('');"),
        ('box.innerHTML=ev.map(e=>`<div class="e ${e.tipo}">',
         'box.innerHTML=ev.map(e=>`<div class="e ${e.tipo} ${(e.texto.match(/VERMELHO|AZUL/)||[\'\'])[0]}">'),
    ],
    GSH: [
        ('touch /tmp/garra_pronta_$$; ',
         '# COR_E_ENTREGA: tela da varredura (a missao pega por ela) e plataforma pela camera\n'
         'sobe varredura python3 -u $HOME/robo_work_teste/garra/scripts/varredura_web.py\n'
         '(for i in $(seq 8); do sleep 5; pgrep -f "[p]lataforma_y --y-min [-0-9.]+ --y-max" >/dev/null && break\n'
         '   curl -s -m 20 -H "Content-Type: application/json" -d "{}" localhost:8092/usar_camera; echo; done) > $L/usar_camera.log 2>&1 &\n'
         'touch /tmp/garra_pronta_$$; '),
        ('echo "garra parada"; }', 'pkill -f "[p]lataforma_y --y-min"; echo "garra parada"; }'),
    ],
}
T[CAM] = [t for t in T[CAM] if t[1] is not None]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--casa', default=os.path.expanduser('~'))
    ap.add_argument('--desfazer', action='store_true')
    a = ap.parse_args()
    arqs = {r: os.path.join(a.casa, r) for r in T}
    if a.desfazer:
        baks = {r: sorted(glob.glob(f + '.bak_corslot_*')) for r, f in arqs.items()}
        if not all(baks.values()):
            sys.exit('RECUSADO: sem backup para desfazer')
        for r, f in arqs.items():
            shutil.copy2(baks[r][-1], f)
            print('restaurado', f)
        return
    textos = {r: open(f, encoding='utf-8').read() for r, f in arqs.items()}
    if any(MARCA in t for t in textos.values()):
        print('Ja aplicado (%s). Nada feito.' % MARCA)
        return
    novos = dict(textos)
    for r, lista in T.items():
        for velho, novo in lista:
            if novos[r].count(velho) != 1:
                sys.exit('RECUSADO: %s: esperava 1 ocorrencia, achei %d: %r' % (r, novos[r].count(velho), velho[:70]))
            novos[r] = novos[r].replace(velho, novo)
        if r.endswith('.py'):
            compile(novos[r], r, 'exec')
        if r.endswith('.sh'):
            subprocess.run(['bash', '-n'], input=novos[r], text=True, check=True)
    data = time.strftime('%Y%m%d_%H%M%S')
    for r, f in arqs.items():
        shutil.copy2(f, f + '.bak_corslot_' + data)
        open(f, 'w', encoding='utf-8').write(novos[r])
        print('aplicado', os.path.basename(f))


if __name__ == '__main__':
    main()
