from pathlib import Path
import rclpy,time,json,numpy as np,math
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.msg import Costmap
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from tf2_ros import Buffer,TransformListener
rclpy.init();n=rclpy.create_node('captura_pontos_e_curva');p=Path(__file__).parent;data={};counts={};subs=[];buffer=Buffer();listener=TransformListener(buffer,n)
c=n.create_client(Trigger,'/navegacao/cancelar')
if c.wait_for_service(timeout_sec=3):
 f=c.call_async(Trigger.Request());rclpy.spin_until_future_complete(n,f,timeout_sec=5)
 print('Cancelamento de pedidos anteriores:',f.result() if f.done() else 'sem resposta',flush=True)
q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
for top,typ in [('/map',OccupancyGrid),('/global_costmap/costmap_raw',Costmap),('/local_costmap/costmap_raw',Costmap),('/virtual_wall/keepout_mask',OccupancyGrid),('/scan_raw',LaserScan),('/scan_front',LaserScan),('/scan_nav',LaserScan)]:
 def cb(m,top=top):data[top]=m;counts[top]=counts.get(top,0)+1
 subs.append(n.create_subscription(typ,top,cb,qos_profile_sensor_data if top.startswith('/scan') else q))
t=time.monotonic()
while time.monotonic()-t<10:rclpy.spin_once(n,timeout_sec=.1)
summary={'counts':counts}
for top,m in data.items():
 name=top.strip('/').replace('/','_');summary[top]={'frame':m.header.frame_id,'age_s':n.get_clock().now().nanoseconds/1e9-m.header.stamp.sec-m.header.stamp.nanosec/1e9}
 if top.startswith('/scan'):
  np.savez_compressed(p/(name+'.npz'),ranges=m.ranges,angle_min=m.angle_min,angle_increment=m.angle_increment,range_min=m.range_min,range_max=m.range_max)
 else:
  meta=m.metadata if hasattr(m,'metadata') else m.info;w=meta.size_x if hasattr(meta,'size_x') else meta.width;h=meta.size_y if hasattr(meta,'size_y') else meta.height;g=np.asarray(m.data).reshape(h,w)
  summary[top].update(size=[w,h],nonzero=int((g>0).sum()),lethal=int((g==254 if hasattr(m,'metadata') else g==100).sum()))
  np.savez_compressed(p/(name+'.npz'),grid=g,res=meta.resolution,origin=[meta.origin.position.x,meta.origin.position.y])
for src,dest in [('map','base_link'),('map','odom'),('base_link','laser_raw')]:
 try:
  tr=buffer.lookup_transform(src,dest,rclpy.time.Time());q=tr.transform.rotation;summary[src+'_'+dest]={'x':tr.transform.translation.x,'y':tr.transform.translation.y,'yaw':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))}
 except Exception as e:summary[src+'_'+dest]={'error':str(e)}
(p/'captura.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2));n.destroy_node();rclpy.shutdown()
