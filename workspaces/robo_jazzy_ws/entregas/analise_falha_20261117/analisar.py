from pathlib import Path
import json,math,collections,datetime
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.ndimage import label
ROOT=Path(__file__).parent
results={}
for name in ['curva_diag_20261117_085622','curva_diag_20261117_103139_888337']:
 path=Path('/home/marcos/bags')/name
 reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=str(path),storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
 types={t.name:get_message(t.type) for t in reader.get_all_topics_and_types()}
 scans=collections.defaultdict(list);diags=[];last={};poses=[];drops=collections.Counter();first=None;end=None
 while reader.has_next():
  topic,data,stamp=reader.read_next();first=stamp if first is None else first;end=stamp
  if topic not in ['/scan_raw','/scan_front','/scan_nav','/imu/data','/diagnostics','/map','/global_costmap/costmap_raw','/tf','/rosout']:continue
  m=deserialize_message(data,types[topic]);last[topic]=m
  if topic.startswith('/scan'):
   r=np.asarray(m.ranges);valid=np.isfinite(r)&(r>=m.range_min)&(r<=m.range_max)
   scans[topic].append([stamp/1e9,m.header.stamp.sec+m.header.stamp.nanosec/1e9,len(r),int(valid.sum()),int((np.isinf(r)).sum())])
  if topic=='/imu/data':scans[topic].append([stamp/1e9,m.header.stamp.sec+m.header.stamp.nanosec/1e9,0,0,0])
  if topic=='/diagnostics':
   for st in m.status:
    if 'robo_hardware' in st.name:diags.append((stamp,{v.key:v.value for v in st.values}))
  if topic=='/tf':
   for tr in m.transforms:
    if tr.header.frame_id=='map' and tr.child_frame_id=='odom':
     q=tr.transform.rotation;poses.append([stamp/1e9,tr.transform.translation.x,tr.transform.translation.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))])
  if topic=='/rosout' and any(v in m.msg for v in ['earlier than all','IMU parado','LiDAR parado','scan parado','Sensor parado']):drops[m.msg]+=1
 out={'first_local':datetime.datetime.fromtimestamp(first/1e9).isoformat(),'last_local':datetime.datetime.fromtimestamp(end/1e9).isoformat(),'sensors':{},'logged_sensor_errors':dict(drops)}
 for topic,rows in scans.items():
  a=np.array(rows);interval=np.diff(a[:,1]);out['sensors'][topic]={'count':len(rows),'median_hz':float(1/np.median(interval)) if len(rows)>1 else None,'max_header_gap_s':float(interval.max()) if len(rows)>1 else None,'gaps_over_0_5_s':int((interval>.5).sum()),'age_p50_p99_s':np.quantile(a[:,0]-a[:,1],[.5,.99]).tolist()}
  if topic.startswith('/scan'):out['sensors'][topic]['median_finite_fraction']=float(np.median(a[:,3]/a[:,2]))
 if diags:
  a,b=diags[0][1],diags[-1][1];keys=['good_lidar_packets','bad_lidar_checksums','bad_lidar_frames','bad_usb_rx_frames','published_scans','published_imu','host_bad_crc_frames','host_invalid_frames']
  out['hardware']={'first':a,'last':b,'delta':{k:int(b[k])-int(a[k]) for k in keys if k in a and k in b}}
 if len(poses)>1:
  a=np.array(poses);delta=np.linalg.norm(np.diff(a[:,1:3],axis=0),axis=1);yaw=np.abs(np.angle(np.exp(1j*np.diff(a[:,3]))))
  out['map_odom_increments']={'max_xy_m':float(delta.max()),'max_yaw_deg':float(np.degrees(yaw.max())),'xy_over_10cm':int((delta>.10).sum()),'yaw_over_5deg':int((yaw>math.radians(5)).sum())}
 for topic in ['/map','/global_costmap/costmap_raw']:
  if topic not in last:continue
  m=last[topic];meta=m.info if topic=='/map' else m.metadata;w=meta.width if topic=='/map' else meta.size_x;h=meta.height if topic=='/map' else meta.size_y
  grid=np.array(m.data).reshape(h,w);origin=[meta.origin.position.x,meta.origin.position.y];res=meta.resolution
  np.savez_compressed(ROOT/(name+topic.replace('/','_')+'.npz'),grid=grid,origin=origin,res=res)
  entries={}
  for allow_unknown in [False,True]:
   free=((grid>=0)&(grid<65)) if topic=='/map' else grid<253
   if allow_unknown:free|=grid==-1 if topic=='/map' else grid==255
   lab,_=label(free,structure=np.ones((3,3)))
   def at(x,y):
    ix,iy=int((x-origin[0])/res),int((y-origin[1])/res)
    if not(0<=ix<w and 0<=iy<h):return {'outside':True},set()
    around=set()
    for yy in range(max(0,iy-3),min(h,iy+4)):
     for xx in range(max(0,ix-3),min(w,ix+4)):
      if math.hypot((xx+.5)*res+origin[0]-x,(yy+.5)*res+origin[1]-y)<=.1 and lab[yy,xx]:around.add(int(lab[yy,xx]))
    return {'cell':[ix,iy],'value':int(grid[iy,ix]),'component':int(lab[iy,ix])},around
   start,_=at(1.90,1.09);far,far_labels=at(1.95,3.43);near,near_labels=at(2.02,2.37);sl=start.get('component',0)
   entries[str(allow_unknown)]={'start':start,'far':far,'near':near,'far_connected_in_10cm':bool(sl and sl in far_labels),'near_connected_in_10cm':bool(sl and sl in near_labels)}
  out[topic]={'header_local':datetime.datetime.fromtimestamp(m.header.stamp.sec+m.header.stamp.nanosec/1e9).isoformat(),'connectivity_at_failed_goal_coordinates':entries}
 results[name]=out
(ROOT/'resultados.json').write_text(json.dumps(results,indent=2))
for name,o in results.items():
 print(name,json.dumps({k:v for k,v in o.items() if k!='hardware'},indent=2));print('Hardware deltas:',o.get('hardware',{}).get('delta'))
