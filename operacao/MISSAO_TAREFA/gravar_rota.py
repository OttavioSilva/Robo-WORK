#!/usr/bin/env python3
"""Grava a rota do robo durante a missao: TF map->base_link a 5 Hz + correcoes em /initialpose. Uso: gravar_rota.py saida.csv"""
import math, sys, time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_ros import Buffer, TransformListener

def yaw(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

class G(Node):
    def __init__(self, arq):
        super().__init__('gravar_rota')
        self.f = open(arq, 'w', buffering=1); self.f.write('t,tipo,x,y,yaw\n')
        self.buf = Buffer(); self.tl = TransformListener(self.buf, self)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.corr, 10)
        self.create_timer(0.2, self.tick)
    def linha(self, tipo, x, y, a): self.f.write('%.2f,%s,%.3f,%.3f,%.3f\n' % (time.time(), tipo, x, y, a))
    def tick(self):
        try:
            t = self.buf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception:
            return
        p = t.transform.translation; self.linha('pose', p.x, p.y, yaw(t.transform.rotation))
    def corr(self, m):
        p = m.pose.pose; self.linha('correcao', p.position.x, p.position.y, yaw(p.orientation))

rclpy.init(); n = G(sys.argv[1])
try: rclpy.spin(n)
except (KeyboardInterrupt, Exception): pass
