from pathlib import Path
import json,math,numpy as np
from scipy.spatial import cKDTree
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=Path(__file__).parent;episodes=json.loads((p/'episodes.json').read_text());results=[]
fig,axs=plt.subplots(2,4,figsize=(16,8))
for ax,e in zip(axs.flat,episodes):
 t=e['t'];sc=np.load(p/f'scan_{t}.npz');r=sc['ranges'];ang=float(sc['angle_min'])+np.arange(len(r))*float(sc['angle_increment']);valid=np.isfinite(r)&(r>=float(sc['range_min']))&(r<=float(sc['range_max']));pts=np.c_[.33+r[valid]*np.cos(ang[valid]),.005+r[valid]*np.sin(ang[valid])];row={'t':t,'scan_dt':e['scan_t']-t};o=e['odom'];th=o[3];c,s=math.cos(th),math.sin(th)
 for name in ['local_costmap_costmap','global_costmap_costmap']:
  z=np.load(p/f'{name}_{t}.npz');a=z['grid'];res=float(z['res']);org=z['origin'];iy,ix=np.where(a==100);world=np.c_[org[0]+(ix+.5)*res,org[1]+(iy+.5)*res]
  if name.startswith('global'):
   tr=e['tf_map_odom'];ct,st=math.cos(tr[3]),math.sin(tr[3]);v=world-np.array(tr[1:3]);world=np.c_[ct*v[:,0]+st*v[:,1],-st*v[:,0]+ct*v[:,1]]
  v=world-np.array(o[1:3]);b=np.c_[c*v[:,0]+s*v[:,1],-s*v[:,0]+c*v[:,1]]
  near=np.hypot(b[:,0],b[:,1])<1.5;b=b[near];dist=cKDTree(pts).query(b)[0] if len(b) else np.array([])
  rx,ry=b[:,0]-.33,b[:,1]-.005;rr=np.hypot(rx,ry);aa=np.arctan2(ry,rx);idx=np.rint(((aa-float(sc['angle_min']))%(2*math.pi))/float(sc['angle_increment'])).astype(int)%len(r)
  clear=np.ones(len(b),dtype=bool)
  for k in (-1,0,1):
   rv=r[(idx+k)%len(r)];clear &= np.isfinite(rv)&(rv>rr+.10)
  clear &= dist>.15
  row[name]={'lethal_near_15m':len(b),'unsupported_15cm':int((dist>.15).sum()),'ray_sees_beyond_10cm':int(clear.sum())}
  if name.startswith('local'):
   yy,xx=np.indices(a.shape);v=np.c_[org[0]+(xx.ravel()+.5)*res-o[1],org[1]+(yy.ravel()+.5)*res-o[2]];x=c*v[:,0]+s*v[:,1];y=-s*v[:,0]+c*v[:,1]
   ax.scatter(x,y,c=a.ravel(),vmin=0,vmax=100,cmap='Greys',s=5,marker='s');ax.scatter(b[clear,0],b[clear,1],c='red',s=14,label='marca contradita por raios')
 ax.scatter(pts[:,0],pts[:,1],s=4,c='dodgerblue',label='LiDAR atual');ax.plot([-.215,.375,.375,-.215,-.215],[-.325,-.325,.325,.325,-.325],c='green');ax.set(xlim=(-1.5,1.5),ylim=(-1.5,1.5),aspect='equal',title=f'09:{int((t-1794830400)//60):02d}:{int(t%60):02d}')
 results.append(row)
fig.suptitle('Costmap local (cinza), LiDAR (azul), marcas em espaco observado livre (vermelho)\nComparacao aproximada: scan/grade/odom mais proximos; vermelho nao prova ausencia fisica')
fig.tight_layout();fig.savefig(p/'costmaps_lidar.png',dpi=160)
tf=np.asarray(json.loads((p/'tf_map_odom.json').read_text()));dt=np.diff(tf[:,0]);dxy=np.hypot(*np.diff(tf[:,1:3],axis=0).T);da=np.arctan2(np.sin(np.diff(tf[:,3])),np.cos(np.diff(tf[:,3])));j=np.flatnonzero((dxy>.1)|(np.abs(da)>math.radians(5)))
report={'episodes':results,'tf_jumps_over_10cm_or_5deg':len(j),'tf_max_translation_step_m':float(dxy.max()),'tf_max_yaw_step_deg':float(np.degrees(abs(da)).max()),'tf_jumps':[{'t':float(tf[i+1,0]),'dt':float(dt[i]),'m':float(dxy[i]),'deg':float(np.degrees(da[i]))} for i in j]}
(p/'grades.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
