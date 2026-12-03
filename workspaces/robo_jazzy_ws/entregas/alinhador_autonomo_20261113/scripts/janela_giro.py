import sys, datetime as dt, math
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
b, ini, fim = sys.argv[1], sys.argv[2], sys.argv[3]
day = '2026-11-13 '
t0 = dt.datetime.strptime(day+ini, '%Y-%m-%d %H:%M:%S').timestamp()*1e9
t1 = dt.datetime.strptime(day+fim, '%Y-%m-%d %H:%M:%S').timestamp()*1e9
r=rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=b,storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
tops=['/imu/yaw_deg','/cmd_vel_nav','/cmd_vel_hardware','/collision_monitor_state']
r.set_filter(rosbag2_py.StorageFilter(topics=tops))
types={t.name:t.type for t in r.get_all_topics_and_types()}
h=lambda t: dt.datetime.fromtimestamp(t/1e9).strftime('%H:%M:%S.%f')[:-4]
last_yaw=None; lastprint={}
while r.has_next():
    t,data,tm=r.read_next()
    if tm<t0: continue
    if tm>t1: break
    m=deserialize_message(data,get_message(types[t]))
    if t=='/imu/yaw_deg':
        if lastprint.get(t,0)+0.25e9<tm: print(h(tm),'yaw %.1f'%m.data); lastprint[t]=tm
    elif t=='/cmd_vel_nav':
        tw=m.twist if hasattr(m,'twist') else m
        if abs(tw.angular.z)>1e-4 or lastprint.get(t,0)+0.5e9<tm:
            print(h(tm),'cmd_nav vx %.3f vy %.3f wz %.3f'%(tw.linear.x,tw.linear.y,tw.angular.z)); lastprint[t]=tm
    elif t=='/cmd_vel_hardware':
        tw=m.twist if hasattr(m,'twist') else m
        if abs(tw.angular.z)>1e-4: print(h(tm),'   HW wz %.3f vx %.3f vy %.3f'%(tw.angular.z,tw.linear.x,tw.linear.y))
    else:
        print(h(tm),'CM',m)
