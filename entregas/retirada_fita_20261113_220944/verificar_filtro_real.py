"""Actual Nav2 filter insertion/removal in isolated domain 171; no controllers."""
import json, os, signal, subprocess, time
from pathlib import Path
import yaml
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from lifecycle_msgs.srv import ChangeState
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.msg import CostmapFilterInfo
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

root = Path(__file__).resolve().parent
params = {'/**': {'ros__parameters': dict(global_frame='map', robot_base_frame='base_link',
    rolling_window=True, width=4, height=4, resolution=.05, robot_radius=.2,
    update_frequency=10., publish_frequency=10., always_send_full_costmap=True,
    track_unknown_space=False, plugins=['static_layer'], filters=['keepout', 'tape_inflation'],
    static_layer=dict(plugin='nav2_costmap_2d::StaticLayer', map_topic='/isolated/map',
                      map_subscribe_transient_local=True, subscribe_to_updates=False),
    keepout=dict(plugin='nav2_costmap_2d::KeepoutFilter', enabled=True,
                 filter_info_topic='/isolated/filter_info', transform_tolerance=.3),
    tape_inflation=dict(plugin='nav2_costmap_2d::InflationLayer', enabled=True,
                        inflation_radius=.3, cost_scaling_factor=5.))}}
path = root/'isolated_costmap.yaml'
path.write_text(yaml.safe_dump(params))
env = dict(os.environ, ROS_DOMAIN_ID='171')
log = (root/'isolated_costmap.log').open('w')
process = subprocess.Popen(['/opt/ros/jazzy/lib/nav2_costmap_2d/nav2_costmap_2d',
    '--ros-args', '-r', '__ns:=/retirada_isolada', '--params-file', str(path)],
    env=env, stdout=log, stderr=subprocess.STDOUT)
rclpy.init(domain_id=171)
node = rclpy.create_node('check_real_keepout_removal')
seen = []
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                 reliability=ReliabilityPolicy.RELIABLE)
pub = node.create_publisher(OccupancyGrid, '/isolated/mask', qos)
info_pub = node.create_publisher(CostmapFilterInfo, '/isolated/filter_info', qos)
floor_pub = node.create_publisher(OccupancyGrid, '/isolated/map', qos)
floor = OccupancyGrid()
floor.header.frame_id = 'map'
floor.info.width = floor.info.height = 80
floor.info.resolution = .05
floor.info.origin.position.x = floor.info.origin.position.y = -2.
floor.info.origin.orientation.w = 1.
floor.data = [0]*6400
floor_pub.publish(floor)
tf = StaticTransformBroadcaster(node)
transform = TransformStamped()
transform.header.frame_id = 'map'
transform.child_frame_id = 'base_link'
transform.transform.rotation.w = 1.
transform.header.stamp = node.get_clock().now().to_msg()
tf.sendTransform(transform)

def wait(predicate, timeout=10.):
    end = time.monotonic()+timeout
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.1)
        if predicate(): return
        if process.poll() is not None: raise RuntimeError('Costmap process exited; see log')
    raise RuntimeError('Timeout waiting for isolated costmap')

try:
    def services():
        return [name for name, types in node.get_service_names_and_types()
                if name.startswith('/retirada_isolada/') and 'lifecycle_msgs/srv/ChangeState' in types]
    wait(lambda: bool(services()))
    names = services()
    assert len(names) == 1, names
    client = node.create_client(ChangeState, names[0])
    for transition in (1, 3):
        wait(client.service_is_ready)
        request = ChangeState.Request()
        request.transition.id = transition
        future = client.call_async(request)
        wait(future.done)
        assert future.result().success, transition
    topics = lambda: [name for name, types in node.get_topic_names_and_types()
                       if name == '/retirada_isolada/costmap' and 'nav_msgs/msg/OccupancyGrid' in types]
    wait(lambda: bool(topics()))
    assert len(topics()) == 1, topics()
    subscription = node.create_subscription(OccupancyGrid, topics()[0], seen.append, qos)
    mask = OccupancyGrid()
    mask.header.frame_id = 'map'
    mask.info.width = mask.info.height = 80
    mask.info.resolution = .05
    mask.info.origin.position.x = mask.info.origin.position.y = -2.
    mask.info.origin.orientation.w = 1.
    mask.data = [0]*6400
    for row in range(36, 44):
        for col in range(55, 58): mask.data[row*80+col] = 100
    info = CostmapFilterInfo()
    info.header.frame_id = 'map'
    info.type, info.base, info.multiplier = 0, 0., 1.
    info.filter_mask_topic = '/isolated/mask'
    info_pub.publish(info)
    mask.header.stamp = node.get_clock().now().to_msg()
    pub.publish(mask)
    wait(lambda: bool(seen) and 100 in seen[-1].data)
    before = dict(lethal=sum(x == 100 for x in seen[-1].data),
                  inflated=sum(0 < x < 100 for x in seen[-1].data))
    assert before['inflated'] > 0, before
    mask.data = [0]*6400
    mask.header.stamp = node.get_clock().now().to_msg()
    pub.publish(mask)
    initial = len(seen)
    wait(lambda: len(seen) > initial and not any(x > 0 for x in seen[-1].data))
    result = dict(ok=True, domain_id=171, scope='Actual costmap plugin only; no hardware/controllers',
                  before=before, after=dict(lethal=0, inflated=0), costmap_topic=topics()[0])
    (root/'isolated_filter_removal.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))
finally:
    node.destroy_node()
    rclpy.shutdown()
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try: process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.terminate()
            process.wait(timeout=5)
    log.close()
