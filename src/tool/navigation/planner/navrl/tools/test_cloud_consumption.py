#!/usr/bin/env python3
"""Real native map, synthetic cloud/pose/clock. No simulation or flight claim."""
import copy,json,math,struct,time
import rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2,PointField
from rosgraph_msgs.msg import Clock
from map_manager.srv import RayCastStamped
rclpy.init();node=rclpy.create_node('cloud_consumption_fixture')
clock_pub=node.create_publisher(Clock,'/clock',10)
pose_pub=node.create_publisher(PoseStamped,'/cloud_test/pose',10)
cloud_pub=node.create_publisher(PointCloud2,'/cloud_test/points',10)
client=node.create_client(RayCastStamped,'/occupancy_map/raycast_stamped')
pose=PoseStamped();pose.header.frame_id='map';pose.pose.position.x=1.;pose.pose.position.y=2.;pose.pose.position.z=2.
pose.pose.orientation.z=math.sqrt(.5);pose.pose.orientation.w=math.sqrt(.5)
cloud=PointCloud2();cloud.header.frame_id='test/Lidar';cloud.height=1;cloud.point_step=12
cloud.fields=[PointField(name=n,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,n in enumerate('xyz')]
# Local y=-2 rotated by +90deg -> world x=3; lidar is .4m above body.
points=[(float('nan'),0.,0.),(.1,0.,0.),(20.,0.,0.)]+[(x/10.,-2.,z/10.) for x in range(-20,21) for z in range(-10,11)]
cloud.data=b''.join(struct.pack('<fff',*p) for p in points);cloud.width=len(points);cloud.row_step=cloud.width*12
request=RayCastStamped.Request();request.position=copy.deepcopy(pose.pose.position);request.range=4.;request.hres=10.;request.vfov_min=-10.;request.vfov_max=20.;request.vbeams=4
rows=[]
def spin(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.005)
def epoch(n):
 c=Clock();c.clock.sec=100;c.clock.nanosec=n*100_000_000;clock_pub.publish(c);spin(.02)
 pose.header.stamp=copy.deepcopy(c.clock);cloud.header.stamp=copy.deepcopy(c.clock)
 pose_pub.publish(pose);cloud_pub.publish(cloud);spin(.10)
def query():
 f=client.call_async(request);rclpy.spin_until_future_complete(node,f,timeout_sec=3);r=f.result();assert r is not None;return r
try:
 assert client.wait_for_service(timeout_sec=10);spin(.5)
 assert not query().success
 for n in range(8):epoch(n)
 result=query();assert result.success,(result.error_code,result.revision)
 assert result.sensor_header.frame_id=='test/Lidar' and result.state_header.frame_id=='map'
 assert result.sensor_header.stamp==result.state_header.stamp
 hit=list(result.points[3:6]);assert 2.8<hit[0]<3.2 and abs(hit[1]-2.)<.05 and abs(hit[2]-2.)<.05,hit
 baseline=result.sensor_header.stamp;revision=result.revision
 rows.append(dict(case='rotated_cloud_with_lever_arm_and_invalid_prefix',success=True,hit=hit,revision=revision))
 # Future and wrong-frame input must not replace the completed valid epoch.
 original=copy.deepcopy(cloud)
 cloud.header.frame_id='wrong';epoch(8);r=query();assert r.sensor_header.stamp==baseline
 rows.append(dict(case='wrong_sensor_frame_rejected',success=True))
 cloud=copy.deepcopy(original);cloud.header.stamp.sec=102;pose.header.stamp=copy.deepcopy(cloud.header.stamp);pose_pub.publish(pose);cloud_pub.publish(cloud);spin(.05)
 r=query();assert r.sensor_header.stamp==baseline
 rows.append(dict(case='future_input_rejected',success=True))
 # Repeated old input cannot refresh consumption or bypass the wall-clock gate.
 cloud=copy.deepcopy(original);pose.header.stamp=copy.deepcopy(cloud.header.stamp)
 pose_pub.publish(pose);cloud_pub.publish(cloud);spin(.05);assert query().revision==revision
 rows.append(dict(case='duplicate_does_not_advance',success=True))
 spin(.6);r=query();assert not r.success and r.revision==revision
 rows.append(dict(case='frozen_input_expires',success=True,error=r.error_code))
 print(json.dumps(dict(scope=__doc__,passed=True,cases=rows),indent=2))
finally:node.destroy_node();rclpy.shutdown()
