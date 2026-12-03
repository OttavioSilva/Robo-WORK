"""Candidato offline: girar apenas se abre continuacao no caminho atual, sem publicar comandos."""
import math
from dataclasses import replace

def escolher(ra,es,cfg):
    if (not es.planner_ok or es.ang_caminho is None or not es.cm_ativo or not es.exclusivo
            or not cfg.permitir_giro or 'giro' in es.bloqueadas):
        return None
    pts=es.raios.pontos(); ang=es.ang_caminho
    if ra.cm_barraria(pts,'stopped'):return None
    f0=ra.folga_direcao(pts,math.cos(ang),math.sin(ang),alcance=.50)
    opts=[]
    for deg in (-40,-30,-20,-10,10,20,30,40):
        g=math.radians(deg);newang=ra.ang_norm(ang-g)
        if abs(newang)>ra.DWB_DIRECAO_MAX:continue
        c,s=math.cos(g),math.sin(g);lx,ly,lt=es.raios.laser
        rotated=replace(es.raios,angle_min=es.raios.angle_min-g,
                        laser=(c*lx+s*ly,-s*lx+c*ly,lt))
        pp=rotated.pontos();f1=ra.folga_direcao(pp,math.cos(newang),math.sin(newang),alcance=.50)
        if f1<cfg.continuacao or f1<f0+.04:continue
        continuation=ra.avaliar(rotated,[(cfg.continuacao*math.cos(newang),cfg.continuacao*math.sin(newang),0.)],cobertura_min=cfg.cobertura_lateral)
        if not continuation.livre:continue
        sweep=ra.avaliar(es.raios,[(0.,0.,g)],margem=.045,cobertura_min=cfg.cobertura_giro)
        if sweep.livre:opts.append((f1,-abs(g),g,sweep.cobertura))
    if not opts:return None
    f1,_,g,cov=max(opts)
    return {'giro_graus':math.degrees(g),'folga_antes_m':f0,'folga_depois_m':f1,'cobertura':cov}
