from pathlib import Path
import json,ast,math
import numpy as np
from matplotlib.path import Path as Polygon
root=Path(__file__).parent
p=sorted(root.glob('captura_*'))[-1]
meta=json.loads((p/'captura.json').read_text())
params=json.loads((root/'parametros_reais.json').read_text())['collision_monitor']
report={'capture':str(p),'pose':meta['map_base_link'],'note':'Contagens candidatas na captura parada; nao sao evidencia dos pontos da falha de ontem.'}
points={}
for name in ['scan_front','scan_nav']:
 d=np.load(p/(name+'.npz'));r=d['ranges'];a=float(d['angle_min'])+np.arange(len(r))*float(d['angle_increment']);valid=np.isfinite(r)&(r>=float(d['range_min']))&(r<=float(d['range_max']))
 tr=meta['base_link_laser_raw'];a=a[valid]+tr['yaw'];r=r[valid];xy=np.column_stack((tr['x']+r*np.cos(a),tr['y']+r*np.sin(a)))
 points[name]=xy
 report[name]={}
 for key in ['left','right','diag_esq','diag_dir','stopped']:
  polygon=ast.literal_eval(params['VelocityPolygonStop.'+key+'.points']['value'])
  inside=Polygon(polygon).contains_points(xy)
  report[name][key]={'count':int(inside.sum()),'xy_base_m':xy[inside].tolist()}
 if name=='scan_nav':
  front=points['scan_front'];dist=np.sqrt(((xy[:,None,:]-front[None,:,:])**2).sum(axis=2)).min(axis=1) if len(front) else np.full(len(xy),np.inf)
  report['nav_sem_frontal_a_3cm']={'count':int((dist>.03).sum()),'note':'Scans separados por ~12 ms; diferenca pode ser memoria/reestruturacao, nao prova retorno falso.'}
m=np.load(p/'map.npz');c=np.load(p/'global_costmap_costmap_raw.npz')
if m['grid'].shape==c['grid'].shape and np.allclose(m['origin'],c['origin']) and np.allclose(m['res'],c['res']):
 lethal=c['grid']==254;static=m['grid']>=65
 report['costmap_global']={'lethal_total':int(lethal.sum()),'sobre_mapa_ocupado':int((lethal&static).sum()),'sobre_mapa_livre':int((lethal&(m['grid']==0)).sum()),'sobre_desconhecido_ou_intermediario':int((lethal&~static&(m['grid']!=0)).sum())}
(root/'analise_captura.json').write_text(json.dumps(report,indent=2))
print(json.dumps({k:v for k,v in report.items() if k not in ('scan_front','scan_nav')},indent=2))
for name in points:print(name,{k:v['count'] for k,v in report[name].items()})
