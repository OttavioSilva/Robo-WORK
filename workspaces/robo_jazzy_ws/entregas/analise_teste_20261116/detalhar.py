exec(open('/home/marcos/robo_jazzy_ws/entregas/analise_teste_20261116/analisar.py').read().split('start=time.monotonic()')[0])
import bisect
scans={}; paired=[]; tf=[]; odoms=[]; snapshots={}; clouds=[]; plans=[]
targets=[1794832141.74,1794832262.,1794832287.,1794832307.,1794832346.,1794832443.8,1794832504.3,1794832529.4]
for top,typ,tns,data in mensagens('/home/marcos/bags/teste_16-11_20261116_091904_976525/bag/bag_0.mcap',topics|{'/tf'}):
 if top in ('/rosout','/virtual_wall/detections','/destravar/estado'):continue
 classes.setdefault(typ,get_message(typ)); m=deserialize_message(data,classes[typ]); t=tns/1e9
 if top in ('/scan_front','/scan_nav'):
  key=(m.header.stamp.sec,m.header.stamp.nanosec);e=scans.setdefault(key,{});e[top]=(t,m)
 elif top=='/tf':
  for tr in m.transforms:
   if tr.header.frame_id=='map' and tr.child_frame_id=='odom':
    q=tr.transform.rotation;tf.append([t,tr.transform.translation.x,tr.transform.translation.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))])
 elif top=='/odom':
  q=m.pose.pose.orientation;odoms.append([t,m.pose.pose.position.x,m.pose.pose.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))])
 elif top=='/plan': plans.append((t,m))
 elif top=='/bloqueio_virtual':
  if m.width:clouds.append({'t':t,'width':m.width})
 elif top in ('/map','/global_costmap/costmap','/local_costmap/costmap'):
  for target in targets:
   k=(target,top)
   if abs(t-target)<1 and (k not in snapshots or abs(t-target)<abs(snapshots[k][0]-target)):snapshots[k]=(t,m)
for key,d in scans.items():
 if '/scan_front' not in d or '/scan_nav' not in d:continue
 t,m=d['/scan_nav'];f=np.asarray(d['/scan_front'][1].ranges);r=np.asarray(m.ranges)
 if len(r)!=len(f):continue
 injected=np.isfinite(r)&(~np.isfinite(f)|(r<f-.03));idx=np.flatnonzero(injected)
 paired.append({'t':t,'n':len(idx),'near':float(r[idx].min()) if len(idx) else None})
(out/'paired_scans.json').write_text(json.dumps(paired));(out/'tf_map_odom.json').write_text(json.dumps(tf));(out/'clouds.json').write_text(json.dumps(clouds))
def nearest(seq,t):return min(seq,key=lambda v:abs(v[0]-t))
summary=[]
for target in targets:
 d=min((v for v in scans.values() if '/scan_front' in v),key=lambda v:abs(v['/scan_front'][0]-target));ts,s=d['/scan_front'];arr=np.asarray(s.ranges)
 np.savez_compressed(out/('scan_'+str(target)+'.npz'),ranges=arr,angle_min=s.angle_min,angle_increment=s.angle_increment,range_min=s.range_min,range_max=s.range_max,t=ts)
 row={'t':target,'scan_t':ts}
 if tf: row['tf_map_odom']=nearest(tf,target)
 row['odom']=nearest(odoms,target)
 pp=nearest(plans,target) if plans else None
 if pp: row['plan']={'t':pp[0],'poses':[[v.pose.position.x,v.pose.position.y] for v in pp[1].poses]}
 for top in ('/map','/global_costmap/costmap','/local_costmap/costmap'):
  if (target,top) not in snapshots:continue
  gt,g=snapshots[(target,top)];a=np.asarray(g.data).reshape(g.info.height,g.info.width);name=top.strip('/').replace('/','_');np.savez_compressed(out/(name+'_'+str(target)+'.npz'),grid=a,res=g.info.resolution,origin=[g.info.origin.position.x,g.info.origin.position.y],t=gt)
  row[name]={'t':gt,'lethal':int((a==100).sum()),'inflated':int(((a>0)&(a<100)).sum())}
 summary.append(row)
(out/'episodes.json').write_text(json.dumps(summary)); print('pairs',len(paired),'injected',sum(x['n']>0 for x in paired),'max',max(x['n'] for x in paired));print('tf',len(tf),'cloud nonempty',len(clouds),'snapshots',len(snapshots))
