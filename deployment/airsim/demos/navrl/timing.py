"""Read-only real platform timing probe. Never arms or commands motion."""
import json
from pathlib import Path
import threading
import time
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from as2_msgs.msg import PlatformInfo
from sensor_msgs.msg import Image
from map_manager.srv import RayCastStamped
from onboard_detector.srv import GetDynamicObstaclesStamped
rclpy.init();node=rclpy.create_node('navrl_timing_probe',namespace='drone0')
node.set_parameters([Parameter('use_sim_time',value=True)])
executor=MultiThreadedExecutor(num_threads=2);executor.add_node(node)
state={'pose':None,'platform':None,'image':None,'image_received':0.,'image_count':0}
node.create_subscription(PoseStamped,'self_localization/pose',lambda m:state.update(pose=m),qos_profile_sensor_data)
node.create_subscription(PlatformInfo,'platform/info',lambda m:state.update(platform=m),qos_profile_sensor_data)
def image(msg):state.update(image=msg,image_received=time.monotonic(),image_count=state['image_count']+1)
node.create_subscription(Image,'sensor_measurements/FrontCamera/depth_planar/image',image,qos_profile_sensor_data)
clients=[node.create_client(RayCastStamped,'occupancy_map/raycast_stamped'),node.create_client(GetDynamicObstaclesStamped,'onboard_detector/get_dynamic_obstacles_stamped')]
thread=threading.Thread(target=executor.spin);thread.start()
def ns(stamp):return stamp.sec*1000000000+stamp.nanosec
try:
    deadline=time.monotonic()+40
    while not state['pose'] or not state['platform'] or not all(c.service_is_ready() for c in clients):
        if time.monotonic()>deadline:raise TimeoutError('probe readiness')
        time.sleep(.02)
    assert not state['platform'].armed,'timing probe requires disarmed platform'
    time.sleep(3)
    rows=[]
    with Path('/evidence/perception-timing.jsonl').open('w',buffering=1) as stream:
        for _ in range(100):
            a=RayCastStamped.Request();a.position=state['pose'].pose.position;a.range=4.;a.hres=10.;a.vfov_min=-10.;a.vfov_max=20.;a.vbeams=4
            b=GetDynamicObstaclesStamped.Request();b.current_position=state['pose'].pose.position;b.range=4.
            started=time.monotonic();futures=[client.call_async(req) for client,req in zip(clients,[a,b])]
            while not all(f.done() for f in futures):
                if time.monotonic()-started>2:raise TimeoutError('probe service')
                time.sleep(.001)
            now=node.get_clock().now().nanoseconds
            q=state['pose'].pose.orientation
            row={'pose_orientation_wxyz':[q.w,q.x,q.y,q.z],'wall':time.monotonic(),'ros_ns':now,'query_seconds':time.monotonic()-started,'pose_age_ms':(now-ns(state['pose'].header.stamp))/1e6}
            if state['image']:
                row['image']={'sensor_ns':ns(state['image'].header.stamp),'source_age_ms':(now-ns(state['image'].header.stamp))/1e6,'arrival_age_ms':(time.monotonic()-state['image_received'])*1000,'received_count':state['image_count']}
            for name,future in zip(['map','detector'],futures):
                response=future.result();row[name]={'success':response.success,'revision':response.revision,
                    'sensor_ns':ns(response.sensor_header.stamp),'state_ns':ns(response.state_header.stamp),
                    'sensor_age_ms':(now-ns(response.sensor_header.stamp))/1e6,'state_age_ms':(now-ns(response.state_header.stamp))/1e6}
            rows.append(row);stream.write(json.dumps(row)+'\n');time.sleep(.03)
    summary={'scope':'read-only real sensor/consumption/clock timing; no motion requested','success':True,'disarmed':not state['platform'].armed,'samples':len(rows)}
    Path('/evidence/result.json').write_text(json.dumps(summary,indent=2)+'\n')
finally:executor.shutdown();thread.join(timeout=3);node.destroy_node();rclpy.try_shutdown()
