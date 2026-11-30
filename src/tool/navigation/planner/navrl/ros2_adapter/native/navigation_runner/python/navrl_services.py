"""ROS2 service bindings for NavigationCycle; no Action or motion publisher."""
import math
import os
import json
import threading
import time

import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Vector3, Point
from std_msgs.msg import Header
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.task import Future
from navigation_runner.srv import GetSafeActionChecked
from uav_inference_interfaces.srv import InferNavrl
from navrl_cycle import Rejected


def header(ns,frame):
    sec,nanosec=divmod(ns,1_000_000_000)
    return Header(stamp=Time(sec=sec,nanosec=nanosec),frame_id=frame)


def vector(value,kind=Vector3):
    return kind(x=float(value[0]),y=float(value[1]),z=float(value[2]))


class CalculationServices:
    def __init__(self,node,*,timeout=.15,robot_radius=.3,action_limit=1.0):
        if not math.isfinite(timeout) or timeout<=0 or not math.isfinite(robot_radius) or robot_radius<=0:
            raise ValueError('positive service timeout and body radius required')
        if not math.isfinite(action_limit) or not 0<action_limit<=2.:raise ValueError('invalid action limit')
        identity='sha256:51fa3dbdc6ba89626b5dad3a4638deb53d40aa6f0caa9b289657da4a8e0b60c3:navrl-ppo-mean-v1:3725bcc2e7c1be4ecf1455d922299ae85042603a'
        self.model_versions={identity+':action-limit-'+str(float(action_limit))}
        if action_limit==1.:self.model_versions.add(identity)
        self.node=node;self.timeout=timeout;self.radius=robot_radius
        self.group=ReentrantCallbackGroup();self.clock=Clock(clock_type=ClockType.STEADY_TIME)
        self.inference=node.create_client(InferNavrl,'inference/navrl/infer',callback_group=self.group)
        self.safety=node.create_client(GetSafeActionChecked,'safe_action/get_checked_action',callback_group=self.group)
        self.serial=0;self.measurements=None
        self.safety_audit_count=0
        self.safety_audit_enabled=os.environ.get("NAVRL_SAFETY_AUDIT")=="1"

    async def call(self,client,request):
        if not client.service_is_ready():raise Rejected('required calculation service unavailable')
        began=time.monotonic_ns();ros_began=self.node.get_clock().now().nanoseconds
        response=await self.settle(client,client.call_async(request),self.timeout)
        if self.measurements is not None:
            row=dict(service=client.srv_name,wall_ms=(time.monotonic_ns()-began)/1e6,
                     began_wall_ns=began,began_ros_ns=ros_began,ended_ros_ns=self.node.get_clock().now().nanoseconds)
            for field in ['sensor_header','state_header']:
                if hasattr(response,field):
                    stamp=getattr(response,field).stamp;row[field+'_ns']=stamp.sec*1000000000+stamp.nanosec
            row['success']=response.success
            if hasattr(response,'error_code'):row['error_code']=response.error_code
            self.measurements.append(row)
        return response

    async def pair(self,first,first_request,second,second_request,*,timeout=None):
        if not first.service_is_ready() or not second.service_is_ready():
            raise Rejected('required perception service unavailable')
        budget=self.timeout if timeout is None else min(timeout,self.timeout)
        if budget<=0:raise Rejected('perception alignment deadline exceeded')
        deadline=time.monotonic()+budget
        began=time.monotonic_ns();ros_began=self.node.get_clock().now().nanoseconds
        a=first.call_async(first_request);b=second.call_async(second_request)
        def record(client,pending):
            if self.measurements is None:return
            try:response=pending.result()
            except Exception:return
            row=dict(service=client.srv_name,wall_ms=(time.monotonic_ns()-began)/1e6,
                began_wall_ns=began,began_ros_ns=ros_began,ended_ros_ns=self.node.get_clock().now().nanoseconds)
            for field in ('sensor_header','state_header'):
                stamp=getattr(response,field).stamp
                row[field+'_ns']=stamp.sec*1000000000+stamp.nanosec
            row['success']=response.success;row['error_code']=response.error_code
            self.measurements.append(row)
        a.add_done_callback(lambda f:record(first,f));b.add_done_callback(lambda f:record(second,f))
        try:
            left=await self.settle(first,a,budget)
            remaining=deadline-time.monotonic()
            if remaining<=0:raise Rejected('perception alignment deadline exceeded')
            right=await self.settle(second,b,remaining)
            return left,right
        finally:
            if not a.done():first.remove_pending_request(a)
            if not b.done():second.remove_pending_request(b)

    async def settle(self,client,pending,timeout):
        result=Future(executor=self.node.executor)
        lock=threading.Lock()
        def complete(future):
            with lock:
                if result.done():return
                try:result.set_result(future.result())
                except Exception as error:result.set_exception(error)
        def expire():
            with lock:
                if not result.done():result.set_exception(Rejected('calculation service deadline exceeded'))
        timer=self.node.create_timer(timeout,expire,callback_group=self.group,clock=self.clock)
        pending.add_done_callback(complete)
        try:return await result
        finally:
            self.node.destroy_timer(timer)
            # Remote work may finish later. Its result can no longer complete this call.
            if not pending.done():client.remove_pending_request(pending)

    async def infer(self,snapshot,encoded):
        self.serial+=1;request=InferNavrl.Request();request.request_id='navrl-cycle-'+str(self.serial)
        request.state_header=header(snapshot.state_ns,snapshot.frame)
        request.lidar_header=header(snapshot.lidar_ns,snapshot.frame)
        request.obstacles_header=header(snapshot.obstacles_ns,snapshot.frame)
        request.state=encoded['state'];request.lidar=np.asarray(encoded['lidar'],dtype=np.float32).ravel().tolist()
        request.dynamic_obstacle=np.asarray(encoded['dynamic_obstacle'],dtype=np.float32).ravel().tolist()
        request.direction=encoded['direction']
        response=await self.call(self.inference,request)
        if (not response.success or response.request_id!=request.request_id or response.device!='cuda' or
            response.model_version not in self.model_versions):
            raise Rejected('inference rejected or model/identity mismatch: '+response.error_code)
        for field in ['state_header','lidar_header','obstacles_header']:
            if getattr(response,field)!=getattr(request,field):
                raise Rejected('inference did not preserve source headers')
        return tuple(response.velocity_world)

    async def safe(self,snapshot,preferred,max_speed):
        request=GetSafeActionChecked.Request()
        request.agent_position=vector(snapshot.position,Point);request.agent_velocity=vector(snapshot.velocity)
        request.agent_size=self.radius;request.max_velocity=float(max_speed);request.rl_velocity=vector(preferred)
        request.laser_points=np.asarray(snapshot.raypoints,dtype=float).ravel().tolist()
        request.laser_range=4.;request.laser_res=10.
        if len(snapshot.static_bounds)!=6 or any(len(row)!=6 for row in snapshot.static_boxes):
            raise Rejected('immutable occupied-volume geometry unavailable')
        request.static_lower=vector(snapshot.static_bounds[:3]);request.static_upper=vector(snapshot.static_bounds[3:])
        request.occupied_lower=[vector(row[:3]) for row in snapshot.static_boxes]
        request.occupied_upper=[vector(row[3:]) for row in snapshot.static_boxes]
        request.obs_position=[vector(row[:3]) for row in snapshot.obstacles]
        request.obs_velocity=[vector(row[3:6]) for row in snapshot.obstacles]
        request.obs_size=[vector(row[6:9]) for row in snapshot.obstacles]
        response=await self.call(self.safety,request)
        if (self.safety_audit_enabled and self.safety_audit_count<512 and
                -4<=snapshot.position[0]<=4 and 6<=snapshot.position[1]<=13):
            self.safety_audit_count+=1
            self.node.get_logger().info('NAVRL_SAFETY_AUDIT '+json.dumps(dict(
                frame=snapshot.frame,state_ns=snapshot.state_ns,lidar_ns=snapshot.lidar_ns,
                obstacles_ns=snapshot.obstacles_ns,position=snapshot.position,velocity=snapshot.velocity,
                raypoints=snapshot.raypoints,obstacles=snapshot.obstacles,static_bounds=snapshot.static_bounds,
                static_boxes=snapshot.static_boxes,preferred=list(map(float,preferred)),
                radius=self.radius,max_speed=max_speed,success=response.success,error=response.message,
                output=[response.safe_action.x,response.safe_action.y,response.safe_action.z],
                wall_ns=time.monotonic_ns())))
        if not response.success:
            # Failure-only trace for replay. Preserve source samples; no alternate output.
            self.node.get_logger().error('NAVRL_SAFETY_REJECT '+json.dumps(dict(
                frame=snapshot.frame,state_ns=snapshot.state_ns,lidar_ns=snapshot.lidar_ns,
                obstacles_ns=snapshot.obstacles_ns,position=snapshot.position,velocity=snapshot.velocity,
                raypoints=snapshot.raypoints,obstacles=snapshot.obstacles,static_bounds=snapshot.static_bounds,
                static_boxes=snapshot.static_boxes,preferred=list(map(float,preferred)),
                radius=self.radius,max_speed=max_speed,error=response.message)))
            raise Rejected('safety rejected: '+response.error_code+': '+response.message)
        return response.safe_action.x,response.safe_action.y,response.safe_action.z

    async def compute(self,cycle,snapshot):
        async def infer(encoded):return await self.infer(snapshot,encoded)
        return await cycle.compute(snapshot,infer,self.safe)
