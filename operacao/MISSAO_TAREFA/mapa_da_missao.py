#!/usr/bin/env python3
"""Desenha a rota gravada (gravar_rota.py) no mapa da arena. Uso: mapa_da_missao.py rota.csv [log_da_missao] -> rota.png"""
import csv, sys, yaml, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from PIL import Image
D = '/home/marcos/mapas/arena_manual/'
csvf = sys.argv[1]; out = csvf.rsplit('.', 1)[0] + '.png'
m = yaml.safe_load(open(D + 'arena.yaml')); im = np.array(Image.open(D + m['image'])); r = m['resolution']; ox, oy = m['origin'][:2]
fig, ax = plt.subplots(figsize=(8, 11)); ax.imshow(im, cmap='gray', extent=[ox, ox + im.shape[1] * r, oy, oy + im.shape[0] * r])
A = yaml.safe_load(open(D + 'arena_manual_service_areas.yaml'))['service_areas']
for n, a in A.items():
    f = a['face']; ax.plot(f['x'], f['y'], 's', color='tab:blue', ms=6); ax.annotate(n, (f['x'], f['y']), xytext=(3, 3), textcoords='offset points', fontsize=7, color='tab:blue')
rows = list(csv.DictReader(open(csvf)))
P = [r_ for r_ in rows if r_['tipo'] == 'pose']; C = [r_ for r_ in rows if r_['tipo'] == 'correcao']
if P:
    t0 = float(P[0]['t']); x = np.array([float(p['x']) for p in P]); y = np.array([float(p['y']) for p in P]); t = np.array([float(p['t']) - t0 for p in P])
    # quebra a linha onde a pose salta (correcao do AMCL): salto vira seta roxa
    salto = np.hypot(np.diff(x), np.diff(y)) > 0.08
    ini = 0
    for i in list(np.nonzero(salto)[0]) + [len(x) - 1]:
        ax.plot(x[ini:i + 1], y[ini:i + 1], '-', color='orange', lw=2)
        if i < len(x) - 1:
            ax.annotate('', xy=(x[i + 1], y[i + 1]), xytext=(x[i], y[i]), arrowprops=dict(arrowstyle='->', color='purple'))
        ini = i + 1
    ax.plot(x[0], y[0], 'g^', ms=12); ax.plot(x[-1], y[-1], 'rs', ms=10)
    for k in range(0, len(t), 50):   # marca de tempo a cada ~10 s
        ax.annotate('%ds' % t[k], (x[k], y[k]), fontsize=6, color='k')
    tit = 'rota gravada: %d s, %.1f m' % (t[-1], np.hypot(np.diff(x), np.diff(y))[~salto].sum())
else:
    tit = 'sem pose gravada (TF map->base_link ausente)'
for c in C:
    ax.plot(float(c['x']), float(c['y']), 'x', color='purple', ms=9, mew=2)
ax.set_title('%s\n%s | laranja = trajeto, roxo = correcao de pose (%d)' % (csvf.split('/')[-1], tit, len(C)), fontsize=9)
fig.tight_layout(); fig.savefig(out, dpi=110); print(out)
