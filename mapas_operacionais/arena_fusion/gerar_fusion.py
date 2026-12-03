"""Arena de teste Fusion 25/11 (arena_cotada-3.pdf). Origem no canto interno inferior-esquerdo, x direita, y cima.
Cota 2260 = parede esquerda ate o lado DIREITO do pilar (pela escala do desenho); caixa START 2,26-2,93 x 0-0,69."""
import math, yaml
W, LX, LY, RES, OX, OY = 0.16, 2.93, 3.44, 0.02, -0.40, -0.40
PAREDES = [(-W, 2.03, -W, 0.0), (-W, LX + W, LY, LY + W), (LX, LX + W, -W, LY + W), (-W, 0.0, -W, LY),
           (1.87, 2.03, 0.0, 0.90)]            # pilar da caixa START/FINISH (CAIXA90 25/11: caixa real 0,90 x 0,90; PDF dizia 0,67 x 0,69)
SH = (LX - 0.9 / (2 * math.sqrt(2)), LY - 0.9 / (2 * math.sqrt(2)))
EST = {   # nome: (centro, yaw da aproximacao, prof, larg, tipo)
    # DUAS_MESAS (26/11): as 3 antigas trocadas por 2 mesas de 85 x 50 cm encostadas na parede esquerda
    'MESA1': ((0.25, 2.34), math.pi, 0.50, 0.85, 'workstation'),
    'MESA2': ((0.25, 0.81), math.pi, 0.50, 0.85, 'workstation'),
}
def ret(cx, cy, yaw, sx, sy):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + c * dx - s * dy, cy + s * dx + c * dy) for dx, dy in ((sx/2, sy/2), (-sx/2, sy/2), (-sx/2, -sy/2), (sx/2, -sy/2))]
def dentro(p, poly):
    x, y, r = p[0], p[1], False
    for i in range(4):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % 4]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            r = not r
    return r
polys = [[(a, c), (b, c), (b, d), (a, d)] for a, b, c, d in PAREDES]
polys.append([(2.03, -W), (LX, -W), (LX, 0.0), (2.03, 0.0)])   # SO NO MAPA: fecha a boca de baixo da caixa
est_y, areas = {}, {}
for n, ((cx, cy), yaw, prof, larg, tipo) in EST.items():
    polys.append(ret(cx, cy, yaw, prof, larg))   # mesa vira mesa no mapa (yaw da aproximacao aponta para ela)
    # o retangulo usa sx ao longo do yaw: face = centro - prof/2 na direcao do yaw
    fx, fy = cx - math.cos(yaw) * prof / 2, cy - math.sin(yaw) * prof / 2
    ax, ay = fx - math.cos(yaw) * 0.455, fy - math.sin(yaw) * 0.455
    est_y[n] = dict(centro=[round(cx, 3), round(cy, 3)], aproximacao=[round(ax, 3), round(ay, 3), round(yaw, 3)],
                    prof=prof, larg=larg)
    areas[n] = dict(type=tipo, table=dict(width=larg, depth=prof, height=0.15),
                    face=dict(x=round(fx, 3), y=round(fy, 3), yaw=round(yaw, 3), largura_medida=larg),
                    aproximacao=dict(x=round(ax, 3), y=round(ay, 3), yaw=round(yaw, 3)))
w, h = int(round((LX + W + 0.40 - OX) / RES)), int(round((LY + W + 0.40 - OY) / RES))
pix = bytearray()
for j in range(h):
    y = OY + (h - 1 - j + 0.5) * RES
    for i in range(w):
        x = OX + (i + 0.5) * RES
        if any(dentro((x, y), p) for p in polys): pix.append(0)
        elif 0 <= x <= LX and 0 <= y <= LY: pix.append(254)
        else: pix.append(205)
open('arena.pgm', 'wb').write(b'P5\n%d %d\n255\n' % (w, h) + bytes(pix))
open('arena.yaml', 'w').write('image: arena.pgm\nmode: trinary\nresolution: %.2f\norigin: [%.3f, %.3f, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n' % (RES, OX, OY))
st = dict(x=2.48, y=0.37, yaw=round(math.pi / 2, 3))   # CAIXA90: centro da caixa 2,48/0,45; corpo de frente p/ cima   # corpo x -0,215..0,375 ao longo de +y: y 0,05-0,64; x 2,27-2,92
fin = dict(x=2.48, y=0.37, yaw=round(math.pi / 2, 3))   # CAIXA90: cabe de frente (15 cm de cada lado)   # FINISH de lado (CAIXA_LATERAL): corpo x 2,30-2,89 (4 cm), y 0,02-0,67; FINISH_PERPENDICULAR soma pi -> entra virado a leste
yaml.safe_dump(dict(pontos=dict(START=st, FINISH=fin)), open('arena_fusion_pontos.yaml', 'w'), sort_keys=False)
yaml.safe_dump(dict(frame='map', service_areas=areas), open('arena_fusion_service_areas.yaml', 'w'), sort_keys=False)
yaml.safe_dump(dict(estacoes=est_y, paredes=[list(p) for p in PAREDES], LX=LX, LY=LY), open('estacoes_arena.yaml', 'w'), sort_keys=False)
print(w, h); print(yaml.safe_dump(areas))
