#!/usr/bin/env python3
"""Synthetic depth/pose -> actual native algorithms -> stamped-query readiness."""
import argparse
import array
import copy
import json
import math
import os
import sys
import threading
import struct
import time
import rclpy
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image, PointCloud2
from map_manager.srv import RayCastStamped, RayCast
from onboard_detector.srv import GetDynamicObstaclesStamped
from onboard_detector.msg import CompletedEpoch

parser=argparse.ArgumentParser()
parser.add_argument("--sim-clock",action="store_true")
args=parser.parse_args()
rclpy.init(args=[])
node = rclpy.create_node('navrl_consumption_probe')
with_inference = os.environ.get('NAVRL_TEST_INFERENCE') == '1'
infer_executor = None
inference_result = None
if with_inference:
    from rclpy.executors import MultiThreadedExecutor
    from uav_inference.navrl_node import NavrlNode
    from uav_inference_interfaces.srv import InferNavrl
    from ament_index_python.packages import get_package_share_directory
    sys.path.insert(0, str(__import__('pathlib').Path(get_package_share_directory('navigation_runner'))/'python'))
    from navrl_observation import encode
    import numpy as np
    infer_node=NavrlNode()
    if args.sim_clock: infer_node.set_parameters([Parameter('use_sim_time',value=True)])
    infer_executor=MultiThreadedExecutor(num_threads=2)
    infer_executor.add_node(infer_node)
    infer_thread=threading.Thread(target=infer_executor.spin)
    infer_thread.start()
    infer_client=node.create_client(InferNavrl,'inference/navrl/infer')
if args.sim_clock: node.set_parameters([Parameter('use_sim_time',value=True)])
clock_pub=node.create_publisher(Clock,'/clock',10)
image_pub = node.create_publisher(Image, '/navrl_test/depth', 10)
pose_pub = node.create_publisher(PoseStamped, '/navrl_test/pose', 10)
map_client = node.create_client(RayCastStamped, '/occupancy_map/raycast_stamped')
legacy_map_client=node.create_client(RayCast,'/occupancy_map/raycast')
cloud_samples=[]
def cloud_callback(msg):
    global cloud_samples
    if not msg.width or not msg.height: return
    offsets={field.name:field.offset for field in msg.fields}
    indices=range(0,msg.width*msg.height,max(1,msg.width*msg.height//64))
    cloud_samples=[[struct.unpack_from(('<' if not msg.is_bigendian else '>')+'f',msg.data,i*msg.point_step+offsets[k])[0] for k in ['x','y','z']] for i in indices]
cloud_sub=node.create_subscription(PointCloud2,'/occupancy_map/depth_cloud',cloud_callback,10)
completed_detections=[]
node.create_subscription(CompletedEpoch,'/onboard_detector/completed_epoch',completed_detections.append,8)
det_client = node.create_client(GetDynamicObstaclesStamped, '/onboard_detector/get_dynamic_obstacles_stamped')

def query(client):
    if client is map_client or client is legacy_map_client:
        req = (RayCastStamped if client is map_client else RayCast).Request()
        req.position.z=1.;req.start_angle=0.;req.range=4.;req.hres=10.
        req.vfov_min=-10.;req.vfov_max=20.;req.vbeams=4
    else:
        req = GetDynamicObstaclesStamped.Request();req.current_position.z=1.;req.range=4.
    future=client.call_async(req)
    rclpy.spin_until_future_complete(node,future,timeout_sec=3)
    assert future.done() and future.result() is not None,'query failed'
    return future.result()

try:
    assert map_client.wait_for_service(timeout_sec=15) and det_client.wait_for_service(timeout_sec=15)
    before = [query(c) for c in [map_client,det_client]]
    assert all(not x.success and x.revision==0 for x in before),'ready without consumed input'
    # Axial 2m plane, matching configured 640x480 optical geometry.
    image=Image();image.header.frame_id='depth_optical';image.width=640;image.height=480
    image.encoding='16UC1';image.step=1280;image.data=array.array('B',array.array('H',[2000]*(640*480)).tobytes())
    pose=PoseStamped();pose.header.frame_id='map';pose.pose.position.z=1.;pose.pose.orientation.w=1.
    discovery=time.monotonic()+5.
    while image_pub.get_subscription_count()<2 or pose_pub.get_subscription_count()<2:
        assert time.monotonic()<discovery,'synthetic fixture discovery incomplete'
        rclpy.spin_once(node,timeout_sec=.02)
    sent=[]
    for _ in range(12):
        if args.sim_clock:
            clock=Clock();clock.clock.sec=100;clock.clock.nanosec=len(sent)*80000000
            clock_pub.publish(clock)
            for _ in range(3):rclpy.spin_once(node,timeout_sec=.01)
        stamp=node.get_clock().now().to_msg();sent.append((stamp.sec,stamp.nanosec))
        image.header.stamp=copy.deepcopy(stamp);pose.header.stamp=copy.deepcopy(stamp)
        pose_pub.publish(pose);image_pub.publish(image)
        until=time.monotonic()+.08
        while time.monotonic()<until:
            rclpy.spin_once(node,timeout_sec=.01)
            # Synthetic retransmission releases ApproximateTime's final
            # candidate. The measurement and source headers remain identical.
            pose_pub.publish(pose);image_pub.publish(image)
    # Publication is asynchronous; wait for the bounded processing backlog without
    # advancing the frozen test clock or changing the consumers' freshness gates.
    deadline=time.monotonic()+5.
    while True:
        current=[query(c) for c in [map_client,det_client]]
        if all(x.success for x in current) or time.monotonic()>=deadline:break
        rclpy.spin_once(node,timeout_sec=.02)
    assert all(x.success for x in current),[(x.error_code,x.revision) for x in current]
    assert any(e.sensor_header==current[1].sensor_header and e.state_header==current[1].state_header and e.revision==current[1].revision for e in completed_detections),'completion does not identify retained detection'
    for x in current:
        assert (x.sensor_header.stamp.sec,x.sensor_header.stamp.nanosec) in sent,'invented source stamp'
        assert x.state_header.frame_id=='map'
        assert x.sensor_header.stamp==x.state_header.stamp
    assert len(current[0].points)==144*3 and len(current[0].observed)==144
    # Coverage is diagnostic, never an admission requirement for the official NavRL encoding.
    legacy=query(legacy_map_client)
    assert list(legacy.points)==list(current[0].points), 'stamped path changed official ray results'
    assert not current[0].origin_known and sum(current[0].observed)==0, 'fixture should expose origin blind cell'
    assert all(distance==0 for distance in current[0].first_unknown_distance), '0/144 is not explained by origin'
    assert any(count>0 for count in current[0].known_samples), 'map has no known cells beyond origin'
    assert cloud_samples and all(abs(point[0]-2.4)<1e-4 for point in cloud_samples), '2m optical plane projection inconsistent with 0.4m extrinsic'
    front=list(current[0].points[3:6])  # h=0, vertical=0 degrees.
    back=list(current[0].points[18*4*3+3:18*4*3+6])
    assert 1.8<front[0]<2.6, ('front wall ray missed',front)
    assert abs(math.sqrt(back[0]**2+back[1]**2+(back[2]-1)**2)-4)<1e-6, 'official unknown/no-hit semantics changed'

    if with_inference:
        assert infer_client.wait_for_service(timeout_sec=5)
        obstacles=[]
        for p,v,size in zip(current[1].position,current[1].velocity,current[1].size):
            obstacles.append([p.x,p.y,p.z,v.x,v.y,v.z,size.x,size.y,size.z])
        encoded=encode([0,0,1],[0,0,0],[3,0,1],[1,0,0],
                       np.asarray(current[0].points).reshape(144,3),obstacles,
                       detector_ready=current[1].success)
        assert abs(encoded['lidar'][0][1]-1.8)<1e-4, 'real map wall was not encoded'
        infer_request=InferNavrl.Request();infer_request.request_id='consumed-map-to-gpu'
        infer_request.state_header=copy.deepcopy(current[0].state_header)
        infer_request.lidar_header=copy.deepcopy(current[0].sensor_header)
        infer_request.obstacles_header=copy.deepcopy(current[1].sensor_header)
        # Numeric points/boxes have already been transformed to the state's world frame
        # by the real map/detector algorithms; preserve acquisition stamps, not optical frame labels.
        infer_request.lidar_header.frame_id=current[0].state_header.frame_id
        infer_request.obstacles_header.frame_id=current[1].state_header.frame_id
        infer_request.state=encoded['state']
        infer_request.lidar=np.array(encoded['lidar'],dtype='float32').reshape(-1)
        infer_request.dynamic_obstacle=np.array(encoded['dynamic_obstacle'],dtype='float32').reshape(-1)
        infer_request.direction=encoded['direction']
        future=infer_client.call_async(infer_request)
        rclpy.spin_until_future_complete(node,future,timeout_sec=5)
        assert future.done() and future.result() is not None,'map-to-GPU inference timeout'
        prediction=future.result()
        assert prediction.success and prediction.device=='cuda',(prediction.error_code,prediction.message)
        assert prediction.lidar_header.stamp==current[0].sensor_header.stamp
        assert prediction.obstacles_header.stamp==current[1].sensor_header.stamp
        from navrl_cycle import Execution, Snapshot, NavigationCycle
        from navrl_services import CalculationServices
        def ns(value):return value.sec*1000000000+value.nanosec
        snapshot=Snapshot('map',ns(current[0].state_header.stamp),ns(current[0].sensor_header.stamp),
            ns(current[1].sensor_header.stamp),(0.,0.,1.),(0.,0.,0.),
            tuple(map(tuple,np.asarray(current[0].points).reshape(144,3))),tuple(map(tuple,obstacles)),True)
        cycle=NavigationCycle(lambda:node.get_clock().now().nanoseconds,frame='map')
        cycle.activate(Execution('calculation-probe','not-an-execution-lease',1,(3.,0.,1.),(1.,0.,0.),.5))
        services=CalculationServices(node)
        executor=rclpy.executors.SingleThreadedExecutor()
        executor.add_node(node)
        try:
            assert services.safety.wait_for_service(timeout_sec=5)
            calculation=executor.create_task(services.compute,cycle,snapshot)
            executor.spin_until_future_complete(calculation,timeout_sec=3)
            assert calculation.done(),'native calculation pipeline timed out'
            command=calculation.result()
            assert command.route=='policy','front plane must trigger actual policy'
            assert command.observation_ns==min(snapshot.state_ns,snapshot.lidar_ns,snapshot.obstacles_ns)
            assert np.linalg.norm(command.velocity)<=.5+1e-6
        finally:
            executor.remove_node(node);executor.shutdown()
        inference_result=dict(success=True,device=prediction.device,
            model_version=prediction.model_version,velocity_world=list(map(float,prediction.velocity_world)),
            checked_cycle=dict(route=command.route,velocity=list(command.velocity),sequence=command.sequence,
                               observation_ns=command.observation_ns,no_motion_publisher=True),
            encoded_nonzero_lidar=int(np.count_nonzero(encoded['lidar'])),
            map_revision=current[0].revision,detector_revision=current[1].revision)

    rotated_request=RayCastStamped.Request();rotated_request.position.z=1.;rotated_request.start_angle=math.pi/2
    rotated_request.range=4.;rotated_request.hres=10.;rotated_request.vfov_min=-10.;rotated_request.vfov_max=20.;rotated_request.vbeams=4
    future=map_client.call_async(rotated_request);rclpy.spin_until_future_complete(node,future,timeout_sec=3)
    rotated=future.result();assert rotated.success
    assert abs(rotated.points[3])<1e-6 and abs(rotated.points[4]-4.)<1e-6,'start_angle must be radians; hres/FOV are degrees'
    if inference_result is not None:inference_result['nonzero_radian_ray_query']=True

    # Query an actual previous detector completion after a newer image is consumed.
    historical=copy.deepcopy(current[1])
    if args.sim_clock:
        clock=Clock();clock.clock.sec=100;clock.clock.nanosec=960000000;clock_pub.publish(clock)
        for _ in range(3):rclpy.spin_once(node,timeout_sec=.01)
    stamp=node.get_clock().now().to_msg();sent.append((stamp.sec,stamp.nanosec))
    image.header.stamp=copy.deepcopy(stamp);pose.header.stamp=copy.deepcopy(stamp)
    pose_pub.publish(pose);image_pub.publish(image)
    until=time.monotonic()+.10
    while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.01)
    current=[query(c) for c in [map_client,det_client]]
    # ApproximateTime may hold the final candidate without a successor. Await
    # both consumers at this exact source before testing duplicate rejection.
    # Retransmission preserves the synthetic measurement and its original stamp.
    until=time.monotonic()+.35
    while not all(x.success and x.sensor_header.stamp==stamp for x in current):
        assert time.monotonic()<until,'new synthetic source not completed by both consumers'
        pose_pub.publish(pose);image_pub.publish(image)
        rclpy.spin_once(node,timeout_sec=.015)
        current=[query(c) for c in [map_client,det_client]]
    assert current[1].revision>historical.revision,'new detector image not consumed'
    old_request=GetDynamicObstaclesStamped.Request();old_request.current_position.z=1.;old_request.range=4.
    old_request.observation_stamp=copy.deepcopy(historical.sensor_header.stamp)
    future=det_client.call_async(old_request);rclpy.spin_until_future_complete(node,future,timeout_sec=3)
    old=future.result();assert old.success and old.sensor_header==historical.sensor_header and old.revision==historical.revision
    old_request.observation_stamp.nanosec+=1
    future=det_client.call_async(old_request);rclpy.spin_until_future_complete(node,future,timeout_sec=3)
    assert not future.result().success and future.result().error_code=='SOURCE_NOT_AVAILABLE','missing epoch fabricated as empty'
    if inference_result is not None:inference_result['exact_detector_epoch_and_missing_rejection']=True

    # Repeat the same measurement with a new pose: must never refresh sensor consumption.
    revisions=[x.revision for x in current]
    for _ in range(4):
        pose.header.stamp=node.get_clock().now().to_msg()
        pose_pub.publish(pose);image_pub.publish(image)
        rclpy.spin_once(node,timeout_sec=.04)
    time.sleep(.7)
    after=[query(c) for c in [map_client,det_client]]
    assert all(not x.success for x in after),'old image was refreshed by wall timers/repeats'
    assert [x.revision for x in after]==revisions,'duplicate image advanced revision'
    if with_inference:
        future=infer_client.call_async(infer_request)
        rclpy.spin_until_future_complete(node,future,timeout_sec=5)
        assert future.done() and future.result() is not None
        assert not future.result().success and future.result().error_code=='INVALID_INPUT', 'frozen clock inference reused old data'
        inference_result['freeze_rejection']=future.result().error_code
    print(json.dumps(dict(inference=inference_result, scope='real native C++ algorithms with synthetic depth/pose; no real sensors',
        completed_detection_events=len(completed_detections),frozen_ros_clock=args.sim_clock, known_rays=sum(current[0].observed),
        coverage_diagnosis=dict(origin_known=current[0].origin_known,
            first_unknown_distances=sorted(set(current[0].first_unknown_distance)),
            rays_with_known_cells=sum(count>0 for count in current[0].known_samples),
            front_ray=front,back_ray=back,projected_plane_x_range=[min(p[0] for p in cloud_samples),max(p[0] for p in cloud_samples)],
            stamped_equals_legacy=True),
        before=[dict(success=x.success,revision=x.revision) for x in before],
        consumed=[dict(success=x.success,revision=x.revision,sensor_stamp=[x.sensor_header.stamp.sec,x.sensor_header.stamp.nanosec]) for x in current],
        after_freeze=[dict(success=x.success,revision=x.revision,error_code=x.error_code) for x in after]),indent=2))
finally:
    if infer_executor is not None:
        infer_executor.shutdown();infer_thread.join(timeout=5);infer_node.destroy_node()
    node.destroy_node();rclpy.shutdown()
