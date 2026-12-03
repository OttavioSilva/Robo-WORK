from pathlib import Path
import numpy as np,json,math,sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0,'/home/marcos/robo_jazzy_ws/ferramentas/analise')
from ler_mcap_parcial import mensagens
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
p=Path(__file__).parent;frames=json.loads((p/'snapshots.json').read_text())
for top,typ,ts,data in mensagens('/home/marcos/bags/alinhador_operacional_16-11_20261116_102111_620196/bag/bag_0.mcap',{'/virtual_wall/keepout_mask'}):
 m=deserialize_message(data,get_message(typ));print('Mask occupied',sum(x>0 for x in m.data),'stamp',ts/1e9);(p/'mascara_resumo.json').write_text(json.dumps({'occupied':sum(x>0 for x in m.data),'time':ts/1e9}));break
fig,axs=plt.subplots(2,3,figsize=(15,10))
for row,e in enumerate([frames[1],frames[3]]):
 t=e['t'];tr=e['map_odom'];od=e['odom_base_link'];c,s=math.cos(tr['yaw']),math.sin(tr['yaw']);bx=tr['x']+c*od['x']-s*od['y'];by=tr['y']+s*od['x']+c*od['y'];yaw=tr['yaw']+od['yaw'];c,s=math.cos(yaw),math.sin(yaw)
 z=np.load(p/f'scan_front_{t}.npz');r=z['ranges'];a=float(z['angle_min'])+np.arange(len(r))*float(z['angle_increment']);v=np.isfinite(r)&(r>=z['range_min'])&(r<=z['range_max']);x=.33+r[v]*np.cos(a[v]);y=.005+r[v]*np.sin(a[v]);wx=bx+c*x-s*y;wy=by+s*x+c*y
 for ax,name in zip(axs[row],['map','global_costmap_costmap_raw','local_costmap_costmap_raw']):
  z=np.load(p/f'{name}_{t}.npz');g=z['grid'];org=z['origin'];res=float(z['res']);yy,xx=np.indices(g.shape);xx=org[0]+(xx.ravel()+.5)*res;yy=org[1]+(yy.ravel()+.5)*res
  if name.startswith('local'):
   ct,st=math.cos(tr['yaw']),math.sin(tr['yaw']);xx,yy=tr['x']+ct*xx-st*yy,tr['y']+st*xx+ct*yy
  if name=='map':
   ax.scatter(xx,yy,c=g.ravel(),cmap='Greys',s=6,marker='s',vmin=0,vmax=100)
  else:
   from matplotlib.colors import ListedColormap,BoundaryNorm
   cm=ListedColormap(['white','lavender','orange','black','gray']);norm=BoundaryNorm([0,1,253,254,255,256],cm.N)
   ax.scatter(xx,yy,c=g.ravel(),cmap=cm,norm=norm,s=6,marker='s')
  ax.scatter(wx,wy,s=5,c='deepskyblue',label='LiDAR')
  px=np.array([-.215,.375,.375,-.215,-.215]);py=np.array([-.325,-.325,.325,.325,-.325]);ax.plot(bx+c*px-s*py,by+s*px+c*py,c='green',lw=2)
  ax.set(xlim=(bx-1.4,bx+1.4),ylim=(by-1.8,by+1),aspect='equal',title=f'{name}; t={t%10000:.0f}')
fig.suptitle('Mapa e costmaps versus LiDAR atual (azul); footprint fisico (verde)\nCostmaps: lilas = custo suave; laranja = 253; preto = letal 254. Comparacao temporal aproximada.')
fig.tight_layout();fig.savefig(p/'comparacao_entrada.png',dpi=150)
for e in frames:
 z=np.load(p/f'map_{e["t"]}.npz');g=z['grid'];org=z['origin'];res=float(z['res'])
 print('map',e['t'],'shape',g.shape,'origin',org)
