"""Mini-sim da saida lateral (TravessiaLateral) em malha fechada, sem paredes (fim da saida)."""
import importlib.util, math, sys
from pathlib import Path
WS = Path.home() / 'robo_jazzy_ws'
sys.path.insert(0, str(WS / 'src/robo_navigation/scripts'))

def carregar(caminho, nome):
    spec = importlib.util.spec_from_file_location(nome, caminho)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m

def rodar(mod, adapta=None, deriva=-2.0, lag=0.35, w=math.radians(9.0), tmax=150.0, dist=1.0):
    logs = []
    x = mod.TravessiaLateral(1, fundido=True, log=logs.append)
    if adapta is not None:
        x.pulso_adapta = adapta
    x.t0 = 0.0; x.yaw_ref = 0.0
    x._mudar('deslizar', 0.0, (0.0, 0.0, 0.0))
    px = py = th = 0.0; t = 0.0; giro_desde = None; cmds = []
    while t < tmax and x.estado not in ('fim', 'abortar'):
        x.nova_folga(t, 0.20, 0.20, False, False)
        restante = dist - py
        vx, vy, wz = x.passo(t, (px, py, th), restante)
        cmds.append((round(t, 2), round(vx, 4), round(vy, 4), round(wz, 4)))
        dt = 0.05
        if abs(wz) > 1e-6 and abs(vx) < 1e-6 and abs(vy) < 1e-6:
            giro_desde = t if giro_desde is None else giro_desde
            if t - giro_desde >= lag:
                th += math.copysign(w, wz) * dt
        else:
            giro_desde = None
        if abs(vy) > 1e-6:
            py += 0.6 * vy * dt
            th += math.radians(deriva) * dt * (1 if abs(vy) > 0 else 0)
        t += dt
    return dict(estado=x.estado, t=t, th=math.degrees(th), logs=logs, cmds=cmds,
                rumo=sum('Rumo saiu' in m for m in logs), adapta=sum('PULSO_GIRO_ADAPTA' in m for m in logs))
