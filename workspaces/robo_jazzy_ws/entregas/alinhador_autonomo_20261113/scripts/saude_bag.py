import sys, datetime as dt
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
b=sys.argv[1]
r=rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=b,storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
tops={'/imu/data','/scan_raw','/diagnostics'}
r.set_filter(rosbag2_py.StorageFilter(topics=list(tops)))
types={t.name:t.type for t in r.get_all_topics_and_types()}
h=lambda t: dt.datetime.fromtimestamp(t/1e9).strftime('%H:%M:%S.%f')[:-3]
last={}; gaps={'/imu/data':[], '/scan_raw':[]}
prev=None; up_prev=None
while r.has_next():
    t,data,tm=r.read_next()
    if t in gaps:
        if t in last and tm-last[t]>(0.5e9 if t=='/imu/data' else 1.0e9): gaps[t].append((last[t],tm))
        last[t]=tm; continue
    m=deserialize_message(data,get_message(types[t]))
    for s in m.status:
        if 'robo_hardware' not in s.name: continue
        kv={v.key:v.value for v in s.values}
        st=(kv.get('imu_present'), kv.get('lidar_rpm','0')!='0', s.message)
        up=int(kv.get('mega_uptime_ms','0') or 0)
        if up_prev is not None and up<up_prev: print(h(tm),'RESET DO MEGA (uptime',up_prev,'->',up,')')
        up_prev=up
        if st!=prev: print(h(tm),'imu_present=%s lidar_girando=%s msg=%s rpm=%s'%(st[0],st[1],st[2],kv.get('lidar_rpm'))); prev=st
for t,g in gaps.items():
    print(f'== lacunas {t}: {len(g)}, soma {sum((b-a)/1e9 for a,b in g):.1f} s')
    for a,b2 in g: print('   ',h(a),'->',h(b2),f'{(b2-a)/1e9:.1f} s')
