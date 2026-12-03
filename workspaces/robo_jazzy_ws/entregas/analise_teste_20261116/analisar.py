import sys,json,math,collections,time
from pathlib import Path
sys.path.insert(0,'/home/marcos/robo_jazzy_ws/ferramentas/analise')
from ler_mcap_parcial import mensagens
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import numpy as np
out=Path(__file__).parent
counts=collections.Counter(); classes={}; latest={}; logs=[]; scan_stats=[]; events=[]; walls=[]; cost=[]
topics={'/rosout','/scan_front','/scan_nav','/scan_raw','/odom','/plan','/local_costmap/costmap','/global_costmap/costmap','/map','/destravar/estado','/virtual_wall/detections','/bloqueio_virtual'}
start=time.monotonic()
for top,typ,tns,data in mensagens('/home/marcos/bags/teste_16-11_20261116_091904_976525/bag/bag_0.mcap',topics):
 counts[top]+=1;t=tns/1e9
 if top.startswith('/scan') and counts[top]%10: continue
 classes.setdefault(typ,get_message(typ));m=deserialize_message(data,classes[typ]);latest[top]=(t,m)
 if top=='/rosout':
  if m.name in ('destravar','alinhador_passagem','bt_navigator','controller_server','collision_monitor','slam_toolbox','filtro_corpo_scan','global_costmap.global_costmap','local_costmap.local_costmap'):
   logs.append({'t':t,'node':m.name,'text':m.msg})
 elif top=='/destravar/estado':
  events.append({'t':t,'data':m.data})
 elif top=='/virtual_wall/detections':
  if counts[top]%30==0:
   d=json.loads(m.data);walls.append({'t':t,'n':len(d.get('detections',[])),'metric':d.get('metric_frame'),'valid':d.get('perception_valid')})
 elif top=='/scan_nav':
  a=latest.get('/scan_front'); r=np.asarray(m.ranges);n=len(r)
  row={'t':t,'finite':int(np.isfinite(r).sum()),'range_min':m.range_min}
  if a and len(a[1].ranges)==n and abs(t-a[0])<.3:
   f=np.asarray(a[1].ranges); injected=np.isfinite(r)&(~np.isfinite(f)|(r<f-.03));idx=np.flatnonzero(injected)
   row.update(injected=int(len(idx)),front_age=t-a[0],injected_min=float(r[idx].min()) if len(idx) else None)
  scan_stats.append(row)
 elif top in ('/local_costmap/costmap','/global_costmap/costmap'):
  if counts[top]%5: continue
  grid=np.asarray(m.data,dtype=np.int16).reshape(m.info.height,m.info.width)
  cost.append({'t':t,'topic':top,'lethal':int((grid==100).sum()),'inflated':int(((grid>0)&(grid<100)).sum()),'size':[m.info.width,m.info.height]})
(out/'rosout.jsonl').write_text(''.join(json.dumps(v,ensure_ascii=False)+'\n' for v in logs))
for name,rows in [('scans',scan_stats),('events',events),('walls',walls),('costmaps',cost)]: (out/(name+'.json')).write_text(json.dumps(rows,ensure_ascii=False))
summary={'counts':dict(counts),'processing_s':time.monotonic()-start,'logs':len(logs),'events':len(events),'scan_samples':len(scan_stats),'cost_samples':len(cost)}
(out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary))
