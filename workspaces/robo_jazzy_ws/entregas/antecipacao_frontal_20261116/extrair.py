import sys,json,numpy as np
from pathlib import Path
sys.path.insert(0,'/home/marcos/robo_jazzy_ws/ferramentas/analise')
from ler_mcap_parcial import mensagens
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
p=Path(__file__).parent;targets=[1794835750.,1794835780.,1794835815.,1794835935.];snap={};logs=[];types={};tf={};count={}
topics={'/rosout','/scan_raw','/scan_front','/scan_nav','/map','/local_costmap/costmap','/global_costmap/costmap','/local_costmap/costmap_raw','/global_costmap/costmap_raw','/virtual_wall/keepout_mask','/virtual_wall/detections','/odom','/plan','/tf','/bloqueio_virtual'}
for top,typ,tns,data in mensagens('/home/marcos/bags/alinhador_operacional_16-11_20261116_102111_620196/bag/bag_0.mcap',topics):
 t=tns/1e9;count[top]=count.get(top,0)+1
 if top!='/rosout' and top!='/tf' and not any(abs(t-target)<1. for target in targets):continue
 types.setdefault(typ,get_message(typ));m=deserialize_message(data,types[typ])
 if top=='/rosout':
  if m.name in ('alinhador_passagem','destravar','bt_navigator','controller_server','collision_monitor'):logs.append({'t':t,'node':m.name,'text':m.msg})
 elif top=='/tf':
  for tr in m.transforms:
   if (tr.header.frame_id,tr.child_frame_id) not in [('map','odom'),('odom','base_link')]:continue
   for target in targets:
    k=(target,tr.header.frame_id,tr.child_frame_id)
    if abs(t-target)<1 and (k not in tf or abs(t-target)<abs(tf[k][0]-target)):tf[k]=(t,tr)
 else:
  for target in targets:
   k=(target,top)
   if abs(t-target)<1 and (k not in snap or abs(t-target)<abs(snap[k][0]-target)):snap[k]=(t,m)
summary=[]
for target in targets:
 row={'t':target}
 for (tt,top),(t,m) in snap.items():
  if tt!=target:continue
  key=top.strip('/').replace('/','_');row[key]={'t':t,'type':str(type(m))}
  if top in ['/map','/local_costmap/costmap','/global_costmap/costmap','/virtual_wall/keepout_mask']:
   a=np.asarray(m.data).reshape(m.info.height,m.info.width);row[key].update(occupied=int((a>0).sum()),lethal=int((a==100).sum()))
   np.savez_compressed(p/f'{key}_{target}.npz',grid=a,res=m.info.resolution,origin=[m.info.origin.position.x,m.info.origin.position.y],t=t)
  elif top.endswith('costmap_raw'):
   a=np.asarray(m.data).reshape(m.metadata.size_y,m.metadata.size_x)
   np.savez_compressed(p/f'{key}_{target}.npz',grid=a,res=m.metadata.resolution,origin=[m.metadata.origin.position.x,m.metadata.origin.position.y],t=t)
  elif top.startswith('/scan'):
   np.savez_compressed(p/f'{key}_{target}.npz',ranges=m.ranges,angle_min=m.angle_min,angle_increment=m.angle_increment,range_min=m.range_min,range_max=m.range_max,t=t)
  elif top=='/virtual_wall/detections':row[key]['data']=json.loads(m.data)
  elif top=='/plan':row[key]['poses']=[[v.pose.position.x,v.pose.position.y] for v in m.poses]
 for (tt,fr,ch),(t,tr) in tf.items():
  if tt!=target:continue
  import math
  q=tr.transform.rotation;row[fr+'_'+ch]={'t':t,'x':tr.transform.translation.x,'y':tr.transform.translation.y,'yaw':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))}
 summary.append(row)
(p/'rosout.jsonl').write_text(''.join(json.dumps(x,ensure_ascii=False)+'\n' for x in logs));(p/'snapshots.json').write_text(json.dumps(summary,indent=2));print(json.dumps({'counts':count,'snapshots':[{k:v for k,v in r.items() if k in ('t','virtual_wall_keepout_mask','map_odom','odom_base_link')} for r in summary]},indent=2))
