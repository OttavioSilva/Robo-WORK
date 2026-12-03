"""Cinematica do braco (3 juntas no mesmo plano) SEM MoveIt, lida da URDF. Frame: robo_base.
Pose da ponta (tool0): x (frente), z (altura), inc (inclinacao da garra em graus: 0 = deitada, -90 = para baixo)."""
import math
import os
import subprocess
import xml.etree.ElementTree as ET

import numpy as np

JUNTAS = ['Revolucionar_46', 'Revolucionar_49', 'Revolucionar_72']
LIMITES = [(-0.69, 2.29), (-1.55, 1.79), (-1.99, 1.22)]   # = cliente_garra.py
XACRO = os.path.expanduser('~/robo_work_teste/garra/garra_moveit_config/config/garra_final.urdf.xacro')
PASSO_M = 0.005


def _t(xyz, rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    m = np.eye(4)
    m[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    m[:3, 3] = xyz
    return m


def _eixo(a, q):
    a = np.asarray(a, float) / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    m = np.eye(4)
    m[:3, :3] = np.eye(3) + math.sin(q) * k + (1 - math.cos(q)) * k @ k
    return m


def ler_urdf(xml=None):
    """Cadeia robo_base -> tool0: lista de (matriz fixa, nome da junta ou None, eixo)."""
    if xml is None:
        xml = subprocess.run(['xacro', XACRO], check=True, capture_output=True, text=True).stdout
    por_filho = {j.find('child').get('link'): j for j in ET.fromstring(xml).findall('joint')}
    cadeia, link = [], 'tool0'
    while link != 'robo_base':
        j = por_filho[link]
        o, e = j.find('origin'), j.find('axis')
        v = lambda n: [float(s) for s in (o.get(n) if o is not None and o.get(n) else '0 0 0').split()]
        nome = j.get('name') if j.get('type') != 'fixed' and j.get('name') in JUNTAS else None
        cadeia.append((_t(v('xyz'), v('rpy')), nome, [float(s) for s in e.get('xyz').split()] if e is not None else None))
        link = j.find('parent').get('link')
    return cadeia[::-1]


class Braco:
    def __init__(self, xml=None):
        self.cadeia = ler_urdf(xml)

    def matriz(self, q):
        m = np.eye(4)
        for fixa, nome, eixo in self.cadeia:
            m = m @ fixa
            if nome:
                m = m @ _eixo(eixo, q[JUNTAS.index(nome)])
        return m

    def pose(self, q):
        """(x, z, inc_graus) da ponta."""
        m = self.matriz(q)
        d = m[:3, 2]   # Z do tool0 = direcao de aproximacao
        return float(m[0, 3]), float(m[2, 3]), math.degrees(math.atan2(d[2], d[0]))

    def y(self, q):
        return float(self.matriz(q)[1, 3])

    def ik(self, x, z, inc, semente, extras=True):
        """Juntas (rad) para a pose, partindo de 'semente' (fica no mesmo ramo), ou None."""
        outras = ([0.35, -0.63, 1.05], [0.5, 0.5, 0.0], [1.0, 0.0, -0.5]) if extras else ()
        for s in (semente,) + outras:
            q, antes = np.array(s, float), 9.0
            for it in range(40):
                e = self._erro(q, x, z, inc)
                n = np.linalg.norm(e)
                if n < 2e-4 or (it % 8 == 7 and n > 0.8 * antes):   # chegou, ou nao esta andando
                    break
                if it % 8 == 7:
                    antes = n
                j = np.array([(self._erro(q + d, x, z, inc) - e) / 1e-6 for d in np.eye(3) * 1e-6]).T
                dq = -np.linalg.solve(j.T @ j + 1e-6 * np.eye(3), j.T @ e)
                q = q + dq * min(1.0, 0.3 / max(np.abs(dq).max(), 1e-9))
                q = np.clip(q, [a for a, _ in LIMITES], [b for _, b in LIMITES])
            if np.linalg.norm(self._erro(q, x, z, inc)) < 1e-3:
                return [float(v) for v in q]
        return None

    def _erro(self, q, x, z, inc):
        px, pz, pi = self.pose(q)
        a = (pi - inc + 180) % 360 - 180
        return np.array([px - x, pz - z, math.radians(a) * 0.1])   # 0,1 m por radiano

    def reta(self, q_ini, alvo, passo=PASSO_M):
        """Lista de juntas em linha reta da pose atual ate alvo=(x, z, inc). Erro se algum ponto nao existir."""
        ini = self.pose(q_ini)
        d_inc = (alvo[2] - ini[2] + 180) % 360 - 180
        n = max(1, int(math.ceil(max(math.hypot(alvo[0] - ini[0], alvo[1] - ini[1]) / passo, abs(d_inc) / 2.0))))
        saida, q = [], list(q_ini)
        for i in range(1, n + 1):
            t = i / n
            p = (ini[0] + (alvo[0] - ini[0]) * t, ini[1] + (alvo[1] - ini[1]) * t, ini[2] + d_inc * t)
            nq = self.ik(*p, q)
            if nq is None:
                raise ValueError('fora do alcance em x=%.3f z=%.3f inc=%.0f' % p)
            if max(abs(a - b) for a, b in zip(nq, q)) > 0.35:
                raise ValueError('a reta exige um salto das juntas em x=%.3f z=%.3f' % p[:2])
            saida.append(nq)
            q = nq
        return saida

    def juntas(self, q_ini, q_fim, passo_rad=0.04):
        """Interpolacao nas juntas (nao e reta na ponta)."""
        n = max(1, int(math.ceil(max(abs(a - b) for a, b in zip(q_ini, q_fim)) / passo_rad)))
        return [[a + (b - a) * i / n for a, b in zip(q_ini, q_fim)] for i in range(1, n + 1)]

    def varredura_auto(self, mesa_m, folga_z=0.0225, limite_s=40.0):
        """Reta horizontal mais comprida na altura mesa+folga_z; a inclinacao pode mudar ao longo dela.
        Devolve ((x_ini, inc_ini), (x_fim, inc_fim)) ou None."""
        import time
        z, fim_t = mesa_m + folga_z, time.monotonic() + limite_s
        alc = {}
        for inc in range(0, -80, -5):
            q = [0.35, -0.63, 1.05]
            for k, x in enumerate([0.36 + 0.01 * i for i in range(27)]):
                nq = self.ik(x, z, inc, q, extras=k % 5 == 0)
                if nq is not None:
                    q = nq
                    alc.setdefault(round(x, 2), []).append((inc, nq))
        xs = sorted(alc)
        pares = sorted(((a, b) for a in xs for b in xs if b - a >= 0.03), key=lambda p: (-(p[1] - p[0]), p[0]))
        for a, b in pares:
            # da mais deitada para a mais inclinada no fim; no inicio, a mais parecida com ela
            for fim, _ in alc[b][:6:2]:
                for ini, qa in sorted(alc[a], key=lambda v: abs(v[0] - fim))[:8:2]:
                    try:
                        self.reta(qa, (b, z, fim), passo=0.01)
                        return (a, ini), (b, fim)
                    except ValueError:
                        pass
            if time.monotonic() > fim_t:
                break
        return None
