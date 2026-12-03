#!/usr/bin/env python3
"""RETAS_ESPACADAS (27/11): (1) rota de retas com mais tempo para pensar (3 s estourava no robo carregado:
10:46); (2) o trecho do meio de cada rota e levado para o centro do vao livre (ate 30 cm). [--desfazer]"""
import glob, os, shutil, sys, time
D = os.path.expanduser('~/robo_jazzy_ws/src/robo_navigation/scripts/')
R, A = D + 'rota_retas.py', D + 'alinhador_passagem.py'
if '--desfazer' in sys.argv:
    for f in (R, A):
        b = sorted(glob.glob(f + '.bak_retas_esp_*'))
        if not b:
            sys.exit('sem backup de ' + f)
        shutil.copy(b[-1], f)
        print('voltei', b[-1])
    sys.exit()
r, a = open(R).read(), open(A).read()
if 'RETAS_ESPACADAS' in r or 'RETAS_ESPACADAS' in a:
    sys.exit(print('ja aplicado'))
func = '''def espacar(g, plano, inicio, max_desvio=0.30, passo=0.025):
    """RETAS_ESPACADAS (27/11): cada reta do meio (com reta antes e depois) vai para o centro do intervalo
    em que ela e as duas vizinhas continuam livres e os giros continuam cabendo."""
    plano = list(plano)
    giro = g.livre_giro()

    def trajeto(p):
        """-> [(a, b, k)] das retas e se todos os giros cabem."""
        pos, k, retas, ok = (inicio[0], inicio[1]), round(inicio[2] / (math.pi / 2)) % 4, [], True
        for q in p:
            if q[0] == 'girar':
                k = round(q[1] / (math.pi / 2)) % 4
                ok &= g.ok(giro, *pos)
            else:
                retas.append((pos, (q[1], q[2]), k))
                pos = (q[1], q[2])
        return retas, ok

    movs = [i for i, q in enumerate(plano) if q[0] == 'mover']
    for n in range(1, len(movs) - 1):
        i0, i1 = movs[n - 1], movs[n]
        a, b = plano[i0][1:], plano[i1][1:]
        eixo = 1 if abs(a[1] - b[1]) < 1e-6 else 0 if abs(a[0] - b[0]) < 1e-6 else None
        if eixo is None:
            continue

        def mudar(d):
            p = list(plano)
            for i in (i0, i1):
                pt = [p[i][1], p[i][2]]
                pt[eixo] += d
                p[i] = ('mover', pt[0], pt[1])
            return p

        def serve(d):
            p = mudar(d)
            retas, ok = trajeto(p)
            return ok and all((abs(u[0] - v[0]) < 1e-6 or abs(u[1] - v[1]) < 1e-6) and g.reta_livre(k, u, v)
                              for u, v, k in retas[n - 1:n + 2])

        if not serve(0.0):
            continue
        lim = [0.0, 0.0]
        for s, sinal in enumerate((-1, 1)):
            d = passo
            while d <= 2 * max_desvio and serve(sinal * d):
                lim[s] = sinal * d
                d += passo
        centro = max(-max_desvio, min(max_desvio, (lim[0] + lim[1]) / 2))
        if abs(centro) >= passo and serve(centro):
            plano = mudar(centro)
    return plano


def descrever(plano):
'''
c1 = "def descrever(plano):\n"
c2 = "    return None if melhor is None else melhor[1]\n\n\n"
c3 = "                return None if melhor is None else melhor[1]\n"
if r.count(c1) != 1 or r.count(c2) != 1 or r.count(c3) != 1:
    sys.exit('rota_retas.py: trecho nao encontrado')
r = r.replace(c3, "                return None if melhor is None else espacar(g, melhor[1], inicio)\n")
r = r.replace(c2, "    return None if melhor is None else espacar(g, melhor[1], inicio)   # RETAS_ESPACADAS\n\n\n")
r = r.replace(c1, func)
a1 = "                plano = RR.plano_retas(mapa, pm, (gx, gy, gyaw), pose_livre=pose_livre)\n"
a2 = "            self.declare_parameter('rota_retas', True)          # ROTA_RETAS (25/11): retas nos eixos; Nav2 de reserva\n"
if a.count(a1) != 1 or a.count(a2) != 1:
    sys.exit('alinhador: trecho nao encontrado')
a = a.replace(a1, """                plano = None
                for margem in (0.02,):   # RETAS_ESPACADAS (27/11): 2 cm nas pontas; o trecho do meio e centralizado no vao
                    plano = RR.plano_retas(mapa, pm, (gx, gy, gyaw), pose_livre=pose_livre, margem=margem,
                                           limite_s=float(self.p('retas_limite_s')))
                    if plano:
                        break
""")
a = a.replace(a2, a2 + "            self.declare_parameter('retas_limite_s', 8.0)       # RETAS_ESPACADAS (27/11): era 3 s fixo\n")
t = time.strftime('%Y%m%d_%H%M%S')
for f, s in ((R, r), (A, a)):
    compile(s, f, 'exec')
for f, s in ((R, r), (A, a)):
    shutil.copy(f, f + '.bak_retas_esp_' + t)
    open(f, 'w').write(s)
print('RETAS_ESPACADAS aplicado')
