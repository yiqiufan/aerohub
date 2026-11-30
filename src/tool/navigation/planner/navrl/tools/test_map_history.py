#!/usr/bin/env python3
"""Real native map + synthetic depth, pose, clock: completed immutable versions."""
import array
import copy
import json
import math
import time
import rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image
from rosgraph_msgs.msg import Clock
from map_manager.srv import RayCastHistory, RayCastStamped
from onboard_detector.msg import CompletedEpoch
rclpy.init();node=rclpy.create_node('map_history_fixture')
completed=[]
node.create_subscription(CompletedEpoch,'occupancy_map/completed_epoch',completed.append,8)
clock=node.create_publisher(Clock,'/clock',10)
poses=node.create_publisher(PoseStamped,'/navrl_test/pose',10)
images=node.create_publisher(Image,'/navrl_test/depth',10)
history=node.create_client(RayCastHistory,'occupancy_map/raycast_history')
latest=node.create_client(RayCastStamped,'occupancy_map/raycast_stamped')
def spin(seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.005)
def query(client, stamp=None, x=0.):
    req=(RayCastHistory if client is history else RayCastStamped).Request()
    req.position.x=x;req.position.z=1.;req.range=4.;req.hres=10.;req.vbeams=4;req.vfov_min=-10.;req.vfov_max=20.
    if stamp is not None:req.observation_stamp=copy.deepcopy(stamp)
    f=client.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=3)
    assert f.done() and f.result() is not None
    return f.result()
def publish(n,depth):
    c=Clock();c.clock.sec,c.clock.nanosec=divmod(100_000_000_000+n*40_000_000,1_000_000_000);clock.publish(c);spin(.005)
    pose=PoseStamped();pose.header.frame_id='map';pose.header.stamp=copy.deepcopy(c.clock);pose.pose.position.z=1.;pose.pose.orientation.w=1.
    image=Image();image.header.frame_id='depth_optical';image.header.stamp=copy.deepcopy(c.clock)
    image.width=640;image.height=480;image.encoding='16UC1';image.step=1280
    image.data=array.array('B',array.array('H',[depth]*(640*480)).tobytes())
    poses.publish(pose);images.publish(image);spin(.035)
    return copy.deepcopy(c.clock)
def await_completed(n,depth):
    stamp=publish(n,depth)
    deadline=time.monotonic()+.4
    response=None
    while time.monotonic()<deadline:
        response=query(history,stamp)
        if response.success:return response
        assert response.error_code in ('SOURCE_NOT_AVAILABLE','NOT_READY_OR_STALE'),response.error_code
        # Retransmit the same synthetic sample; retain its original source time.
        # ApproximateTime may otherwise retain its final candidate without a successor.
        publish(n,depth)
    raise AssertionError(('source frame not completed',stamp,response.error_code))
try:
    assert history.wait_for_service(timeout_sec=15) and latest.wait_for_service(timeout_sec=5)
    assert not query(history).success
    spin(.3)
    for i in range(8):publish(i,2000)
    before=query(history);ordinary=query(latest)
    assert before.success and ordinary.success,(before.error_code,ordinary.error_code)
    assert before.sensor_header.stamp==ordinary.sensor_header.stamp
    assert max(abs(a-b) for a,b in zip(before.points,ordinary.points))<1e-7,'history/latest ray parity'
    assert list(before.observed)==list(ordinary.observed)
    assert list(before.known_samples)==list(ordinary.known_samples)
    spin(.02)
    assert any(e.sensor_header==before.sensor_header and e.state_header==before.state_header and e.revision==before.revision for e in completed),'completion does not identify retained map'
    stamp=copy.deepcopy(before.sensor_header.stamp)
    shifted=query(history,stamp,.2)
    assert shifted.success and shifted.sensor_header==before.sensor_header
    assert abs(shifted.points[3]-before.points[3])<.11
    assert shifted.points[3]-.2 < before.points[3]-.1,'cached different-position geometry'
    for i in range(8,12):await_completed(i,1000)
    old=query(history,stamp);new=query(history)
    assert old.success and new.success,(old.error_code,new.error_code)
    assert list(old.points)==list(before.points),'historical geometry mutated'
    assert list(old.observed)==list(before.observed) and old.revision==before.revision
    assert new.revision>old.revision
    assert any(abs(a-b)>.05 for a,b in zip(old.points,new.points)),'fixture failed to change geometry'
    outside=query(history,stamp,1.);assert not outside.success and outside.error_code=='QUERY_OUTSIDE_SNAPSHOT'
    missing=copy.deepcopy(stamp);missing.nanosec+=1
    absent=query(history,missing);assert not absent.success and absent.error_code=='SOURCE_NOT_AVAILABLE'
    # Freeze ROS clock; wall completion freshness must still expire.
    spin(.6)
    stale=query(history,stamp);assert not stale.success and stale.error_code=='NOT_READY_OR_STALE'
    for i in range(12,36):publish(i,1000)
    evicted=query(history,stamp);assert not evicted.success and evicted.error_code=='SOURCE_NOT_AVAILABLE'
    bounded=query(history);assert bounded.success and len(bounded.complete_sensor_headers)<=8
    print(json.dumps(dict(evicted=evicted.error_code,scope=__doc__,success=True,old_revision=old.revision,new_revision=new.revision,
        completed_event_count=len(completed),version_count=len(new.complete_sensor_headers),old_hit=list(old.points[3:6]),new_hit=list(new.points[3:6]),
        shifted_hit=list(shifted.points[3:6]),stale=stale.error_code,missing=absent.error_code,outside=outside.error_code),indent=2))
finally:node.destroy_node();rclpy.try_shutdown()
