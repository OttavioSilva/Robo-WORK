#!/usr/bin/env python3
"""DIAG_BASE (28/11): quando a conferencia da base recusa, diz o que faltou, a causa provavel e o que fazer.

So acrescenta diagnostico ao aguardar_base.py: o criterio de aceite NAO muda e nada e publicado.
As linhas comecam com '!!!' para aparecerem no quadro de erros do painel.

Uso: aplicar_diag_base.py [--arquivo ARQ] [--desfazer]   (vale na proxima subida do Nav2)
"""
import argparse
import glob
import os
import shutil
import sys
import time

MARCA = 'DIAG_BASE'
PADRAO = os.path.expanduser('~/logs/reabertura_20261116_100105/aguardar_base.py')

CLASSE = '''class Diagnostico:   # DIAG_BASE (28/11): so leitura
    TOPICOS = ('imu', 'raw', 'scan', 'odom')

    def __init__(self, node, buffer):
        from sensor_msgs.msg import Imu
        from diagnostic_msgs.msg import DiagnosticArray
        self.node, self.buffer, self.inicio = node, buffer, time.monotonic()
        self.dados = {k: {'n': 0, 'ultimo': None, 'buraco': 0.0, 'idade': None} for k in self.TOPICOS}
        self.ponte = {}
        self.subs = [node.create_subscription(tipo, topico, self.contar(k), qos_profile_sensor_data)
                     for k, tipo, topico in (('imu', Imu, '/imu/data'), ('raw', LaserScan, '/scan_raw'),
                                             ('scan', LaserScan, '/scan_front'), ('odom', Odometry, '/odom'))]
        self.subs.append(node.create_subscription(DiagnosticArray, '/diagnostics', self.da_ponte, 10))

    def contar(self, k):
        def cb(msg):
            d, agora = self.dados[k], time.monotonic()
            if d['ultimo'] is not None:
                d['buraco'] = max(d['buraco'], agora - d['ultimo'])
            d['n'] += 1
            d['ultimo'] = agora
            s = msg.header.stamp
            d['idade'] = self.node.get_clock().now().nanoseconds / 1e9 - (s.sec + s.nanosec * 1e-9)
        return cb

    def da_ponte(self, msg):
        for item in msg.status:
            for kv in item.values:
                if kv.key in ('lidar_scan_hz', 'valid_scan_bins', 'published_scans'):
                    self.ponte[kv.key] = kv.value

    def tem_tf(self, pai, filho):
        try:
            s = self.buffer.lookup_transform(pai, filho, rclpy.time.Time()).header.stamp
            return -.1 <= self.node.get_clock().now().nanoseconds / 1e9 - (s.sec + s.nanosec * 1e-9) <= 1.
        except Exception:
            return False

    def causa(self, tem_mapa, odom_base, map_odom):
        d, agora = self.dados, time.monotonic()
        mudo = {k: not d[k]['n'] or agora - d[k]['ultimo'] > 1.5 for k in self.TOPICOS}
        if mudo['imu'] and mudo['raw'] and not self.ponte:
            return ('a ponte nao entrega nada (base/Mega/USB)',
                    'confira energia da base e o cabo USB na mesma porta (ls /dev/serial/by-path/); Parar Nav2 e subir de novo')
        if mudo['raw']:
            return ('LiDAR sem scan (/scan_raw), ponte viva',
                    'veja se o LiDAR esta girando; confira cabo e alimentacao dele; desligue a base 10 s, ligue e suba de novo')
        if mudo['scan']:
            return ('filtro do LiDAR nao entrega /scan_front', 'Parar Nav2 e subir de novo; veja scan_filter no base.log')
        if mudo['imu']:
            return ('IMU sem dados (/imu/data)', 'confira o cabo do BNO055; desligue a base 10 s, ligue e suba de novo')
        if mudo['odom'] or not odom_base:
            return ('odometria sem /odom ou sem TF odom->base_link', 'veja command_imu_odometry no base.log; subir de novo')
        atrasados = [k for k in ('raw', 'scan', 'odom') if not -.1 <= d[k]['idade'] <= 1.]
        if atrasados:
            return ('horario das mensagens fora da janela: %s' % ', '.join(atrasados),
                    'dados atrasados ou relogio mudou; confira carga do notebook (uptime) e subir de novo')
        if not tem_mapa:
            return ('mapa nao chegou (/map)', 'veja map_server no amcl.log')
        if not map_odom:
            return ('AMCL nao publica TF map->odom', 'veja amcl.log; confira a caixa START e subir de novo')
        return ('dados chegam, mas com falhas intermitentes (ver maior buraco acima)',
                'se o buraco do scan passar de 1 s, tratar como falha do LiDAR/cabo')

    def imprimir(self, tem_mapa):
        dur = time.monotonic() - self.inicio
        partes = []
        for k in self.TOPICOS:
            d = self.dados[k]
            partes.append('%s=0 msgs' % k if not d['n'] else '%s=%d msgs (%.1f Hz, buraco max %.1f s, idade %.2f s)'
                          % (k, d['n'], d['n'] / dur, d['buraco'], d['idade']))
        ob, mo = self.tem_tf('odom', 'base_link'), self.tem_tf('map', 'odom')
        print('!!! DIAG_BASE em %.0f s: %s' % (dur, ' | '.join(partes)))
        print('!!! DIAG_BASE ponte: %s | TF odom->base=%s map->odom=%s mapa=%s' % (self.ponte or 'sem diagnostico', ob, mo, tem_mapa))
        causa, solucao = self.causa(tem_mapa, ob, mo)
        print('!!! DIAG_BASE CAUSA: %s' % causa)
        print('!!! DIAG_BASE SOLUCAO: %s' % solucao, flush=True)


def main():
'''

TROCAS = [
    ("def main():\n    rclpy.init()", CLASSE + "    rclpy.init()"),
    ("    started = time.monotonic()\n    stable_since = None\n",
     "    diag = Diagnostico(node, buffer)   # DIAG_BASE\n    started = time.monotonic()\n    stable_since = None\n"),
    ("        if not accepted:\n",
     "        if not accepted:\n"
     "            if not reason.startswith('navega'):\n"
     "                diag.imprimir('map' in seen)   # DIAG_BASE\n"),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--arquivo', default=PADRAO)
    ap.add_argument('--desfazer', action='store_true')
    a = ap.parse_args()
    if a.desfazer:
        baks = sorted(glob.glob(a.arquivo + '.bak_diag_*'))
        if not baks:
            sys.exit('RECUSADO: sem backup')
        shutil.copy2(baks[-1], a.arquivo)
        print('restaurado', a.arquivo)
        return
    texto = open(a.arquivo, encoding='utf-8').read()
    if MARCA in texto:
        print('Ja aplicado (%s). Nada feito.' % MARCA)
        return
    for velho, novo in TROCAS:
        if texto.count(velho) != 1:
            sys.exit('RECUSADO: trecho nao encontrado uma unica vez: %r' % velho[:50])
        texto = texto.replace(velho, novo)
    compile(texto, a.arquivo, 'exec')
    shutil.copy2(a.arquivo, a.arquivo + '.bak_diag_' + time.strftime('%Y%m%d_%H%M%S'))
    open(a.arquivo, 'w', encoding='utf-8').write(texto)
    print('aplicado', a.arquivo)


if __name__ == '__main__':
    main()
