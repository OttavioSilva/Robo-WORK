#!/usr/bin/env python3
"""MEDIR_LIDAR (28/11): so leitura. Mede /scan_raw por 60 s com a base ligada e diz se o LiDAR esta estavel."""
import math
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

rclpy.init()
no = rclpy.create_node('medir_lidar')
scans = []
no.create_subscription(LaserScan, '/scan_raw',
                       lambda m: scans.append((time.monotonic(), sum(map(math.isfinite, m.ranges)))),
                       qos_profile_sensor_data)
inicio = bloco = time.monotonic()
buraco, anterior, n = 0.0, inicio, 0
while time.monotonic() - inicio < 60:
    rclpy.spin_once(no, timeout_sec=0.1)
    if time.monotonic() - bloco >= 5:
        novos = scans[n:]
        n, bloco = len(scans), time.monotonic()
        media = sum(v for _, v in novos) / len(novos) if novos else 0
        print('%2.0f s: %.1f scans/s, %.0f pontos validos de 180' % (bloco - inicio, len(novos) / 5, media), flush=True)
for t, _ in scans + [(time.monotonic(), 0)]:
    buraco, anterior = max(buraco, t - anterior), t
ok = buraco < 1.0
print('maior buraco: %.1f s | %s' % (buraco, 'LIDAR ESTAVEL' if ok else 'LIDAR FALHANDO: nao rodar missao'))
rclpy.shutdown()
raise SystemExit(0 if ok else 1)
