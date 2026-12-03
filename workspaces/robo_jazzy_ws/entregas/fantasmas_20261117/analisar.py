from pathlib import Path
import json,math
import numpy as np
from scipy.ndimage import distance_transform_edt
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=sorted(x for x in Path(__file__).parent.iterdir() if x.is_dir())[-1];s=json.loads((p/'captura.json').read_text());m=np.load(p/'map.npz');g=m['grid'];res=float(m['res']);o=m['origin'];pose=s['map_base_link'];laser=s['base_link_laser_raw']
dist=distance_transform_edt(g<65)*res
fig,ax=plt.subplots(figsize=(10,10));ax.imshow(g,origin='lower',extent=[o[0],o[0]+g.shape[1]*res,o[1],o[1]+g.shape[0]*res],cmap='gray_r',vmin=-10,vmax=100)
report={}
for name,color in [('scan_front','red'),('scan_nav','cyan')]:
 d=np.load(p/(name+'.npz'));rr=d['ranges'];aa=d['angle_min']+np.arange(len(rr))*d['angle_increment'];v=np.isfinite(rr)&(rr>=d['range_min'])&(rr<=d['range_max']);r=rr[v];a=aa[v]+laser['yaw'];bx=laser['x']+r*np.cos(a);by=laser['y']+r*np.sin(a);c=math.cos(pose['yaw']);ss=math.sin(pose['yaw']);x=pose['x']+c*bx-ss*by;y=pose['y']+ss*bx+c*by
 ix=np.floor((x-o[0])/res).astype(int);iy=np.floor((y-o[1])/res).astype(int);inside=(ix>=0)&(ix<g.shape[1])&(iy>=0)&(iy<g.shape[0]);j=np.where(inside)[0];bad=j[(dist[iy[j],ix[j]]>.15)&(g[iy[j],ix[j]]==0)]
 report[name]=[{'index':int(np.flatnonzero(v)[k]),'angle_deg':float(np.degrees(aa[v][k])),'range_m':float(r[k]),'xy_map':[float(x[k]),float(y[k])],'map_distance_m':float(dist[iy[k],ix[k]])}for k in bad]
 if name=='scan_front':
  ax.scatter(x,y,c=color,s=8,label=name)
  for k in bad:ax.annotate(str(np.flatnonzero(v)[k]),(x[k],y[k]),fontsize=7,color='blue')
for layer,color in [('global_costmap_obstacle_layer_raw','orange'),('global_costmap_static_layer_raw','green')]:
 d=np.load(p/(layer+'.npz'));iy,ix=np.where(d['grid']==254);ax.scatter(d['origin'][0]+(ix+.5)*d['res'],d['origin'][1]+(iy+.5)*d['res'],s=9,facecolors='none',edgecolors=color,label=layer)
ax.scatter([pose['x']],[pose['y']],marker='x',s=100,c='blue',label='robo');ax.axis('equal');ax.legend(fontsize=7);ax.set_xlim(-1,4);ax.set_ylim(-1,5);ax.grid();fig.savefig(p/'mapa_scans.png',dpi=150)
(p/'pontos_divergentes.json').write_text(json.dumps(report,indent=2));print('captura',p);print(json.dumps(report,indent=2))
