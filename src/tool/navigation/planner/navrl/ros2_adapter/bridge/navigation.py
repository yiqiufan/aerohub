#!/usr/bin/env python3
"""NavRL public navigation Action; all movement executes through Behavior."""
import copy
from collections import deque
import math
import json
from pathlib import Path
import time
import sys

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionServer, ActionClient, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener,TransformException
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.task import Future
from as2_msgs.action import FollowReference
from as2_msgs.msg import YawMode,ControllerInfo,ControlMode
from geometry_msgs.msg import PoseStamped,TwistStamped
from std_msgs.msg import String
from sensor_msgs.msg import Image
from map_manager.srv import RayCastStamped
from onboard_detector.srv import GetDynamicObstaclesStamped
from onboard_detector.msg import CompletedEpoch
from uav_follow_reference_velocity.msg import VelocitySession,VelocityFrame
from uav_planner_interfaces.action import NavigateToPose
from uav_planner_interfaces.srv import UpdateNavigationTarget
sys.path.insert(0,str(Path(get_package_share_directory('navigation_runner'))/'python'))
from navrl_cycle import Execution,Snapshot,NavigationCycle,Rejected,ObservationExpired
from navrl_observation import encode
from navrl_services import CalculationServices,header,vector


def ns(stamp):return stamp.sec*1_000_000_000+stamp.nanosec

def xyz(value):return value.x,value.y,value.z


class TransformPending(Rejected):
    """A source-stamped transform has not arrived; no substitute sample."""


class Navigation(Node):
    def __init__(self,**kwargs):
        super().__init__('navrl_navigation',**kwargs)
        self.timing=self.declare_parameter('timing_diagnostics',False).value
        self.arrival_region=self.declare_parameter('arrival_region_enabled',False).value
        self.independent_sources=self.declare_parameter('independent_perception_sources',False).value
        self.enabled=self.declare_parameter('output_enabled',False).value
        self.frame=self.declare_parameter('planning_frame','earth').value
        self.speed=self.positive('max_speed',.5);self.tolerance=self.positive('position_tolerance',1.)
        self.task_timeout=self.positive('task_timeout',60.);self.stop_timeout=self.positive('stop_timeout',8.)
        self.pose=None;self.twist=None;self.session=None;self.mode=None
        self.pose_history=deque(maxlen=300);self.twist_history=deque(maxlen=300)
        self.detector_epochs=deque(maxlen=32);self.camera_headers=deque(maxlen=32)
        self.tf=Buffer();self.tf_listener=TransformListener(self.tf,self)
        self.pose_wall=self.twist_wall=self.session_wall=0.
        self.busy=False;self.blocked=False;self.active=None;self.behavior=None
        self.target=None;self.target_revision=1;self.last_target=0.;self.session_id=''
        self.group=ReentrantCallbackGroup();self.wall_clock=Clock(clock_type=ClockType.STEADY_TIME)
        radius=self.positive('robot_radius',.3)
        margin=self.positive('safety_distance',.3)
        clearance=self.declare_parameter('policy_static_clearance',0.).value
        geometry=self.declare_parameter('policy_static_geometry','radial').value
        self.cycle=NavigationCycle(lambda:self.get_clock().now().nanoseconds,frame=self.frame,robot_radius=radius,safety_distance=margin,policy_static_clearance=clearance,policy_static_geometry=geometry,exact_inference_cache=self.declare_parameter("exact_inference_cache_enabled",False).value)
        self.calculation_services=CalculationServices(self,robot_radius=radius,action_limit=self.positive('action_limit_mps',1.0))
        self.completed_maps=deque(maxlen=8);self.completed_detections=deque(maxlen=8)
        self.map_history=self.declare_parameter('map_history_enabled',False).value
        if self.map_history:
            from map_manager.srv import RayCastHistory
            self.map_request_type=RayCastHistory.Request
            self.map=self.create_client(RayCastHistory,'occupancy_map/raycast_history',callback_group=self.group)
        else:
            self.map_request_type=RayCastStamped.Request
            self.map=self.create_client(RayCastStamped,'occupancy_map/raycast_stamped',callback_group=self.group)
        if self.map_history:
            self.create_subscription(CompletedEpoch,'occupancy_map/completed_epoch',
                lambda m:self.on_completed(self.completed_maps,m),8)
            self.create_subscription(CompletedEpoch,'onboard_detector/completed_epoch',
                lambda m:self.on_completed(self.completed_detections,m),8)
        self.detector=self.create_client(GetDynamicObstaclesStamped,'onboard_detector/get_dynamic_obstacles_stamped',callback_group=self.group)
        self.follow=ActionClient(self,FollowReference,'FollowReferenceBehavior',callback_group=self.group)
        self.publisher=self.create_publisher(VelocityFrame,'external_velocity/control',qos_profile_sensor_data)
        self.calculation_events=self.create_publisher(String,'navrl/calculation',10)
        self.create_subscription(ControllerInfo,'controller/info',lambda m:setattr(self,'mode',m),10)
        # Completed history carries the actual consumed camera headers. The raw
        # image is needed only by the legacy stamped query path.
        if not self.map_history:
            self.create_subscription(Image,'sensor_measurements/FrontCamera/depth_planar/image',
                lambda msg:self.camera_headers.append(copy.deepcopy(msg.header)),qos_profile_sensor_data)
        self.create_subscription(PoseStamped,'self_localization/pose',self.on_pose,qos_profile_sensor_data)
        self.create_subscription(TwistStamped,'self_localization/twist',self.on_twist,qos_profile_sensor_data)
        self.create_subscription(VelocitySession,'external_velocity/session',self.on_session,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.server=ActionServer(self,NavigateToPose,'navigate_to_pose',execute_callback=self.execute,
            goal_callback=self.goal,cancel_callback=self.cancel,callback_group=self.group)
        self.create_service(UpdateNavigationTarget,'navigate_to_pose/update_target',self.update,callback_group=self.group)

    def positive(self,name,default):
        value=self.declare_parameter(name,default).value
        if not math.isfinite(value) or value<=0:raise ValueError(name+' must be positive')
        return value

    def on_pose(self,msg):
        self.pose=msg;self.pose_wall=time.monotonic();self.pose_history.append((msg,self.pose_wall))
    def on_twist(self,msg):
        self.twist=msg;self.twist_wall=time.monotonic();self.twist_history.append((msg,self.twist_wall))
    def on_session(self,msg):self.session=msg;self.session_wall=time.monotonic()

    async def pause(self,seconds=.02):
        future=Future(executor=self.executor)
        def done():
            if not future.done():future.set_result(None)
        timer=self.create_timer(seconds,done,clock=self.wall_clock,callback_group=self.group)
        try:await future
        finally:self.destroy_timer(timer)

    async def wait(self,future,timeout):
        deadline=time.monotonic()+timeout
        while not future.done():
            if time.monotonic()>deadline:raise Rejected('execution service timeout')
            await self.pause(.01)
        return future.result()

    def goal(self,request):
        if self.busy or self.blocked:return GoalResponse.REJECT
        self.busy=True
        return GoalResponse.ACCEPT

    def cancel(self,handle):
        self.cycle.revoke()
        return CancelResponse.ACCEPT

    def validate_target(self,target,orientation):
        if target.header.frame_id!=self.frame or not all(math.isfinite(v) for v in xyz(target.pose.position)):
            return 'INVALID_GOAL','finite position in '+self.frame+' required'
        if orientation not in [NavigateToPose.Goal.UNCONSTRAINED,NavigateToPose.Goal.KEEP_YAW]:
            return 'UNSUPPORTED','only unconstrained or keep-yaw supported'
        return '', ''

    def update(self,request,response):
        response.target_revision=self.target_revision
        if (self.active is None or self.active.is_cancel_requested or self.target is None or
            list(request.goal_id.uuid)!=list(self.active.goal_id.uuid)):
            response.code='NOT_ACTIVE';return response
        if request.target_revision<=self.target_revision:
            response.code='OLD_REVISION';return response
        code,reason=self.validate_target(request.target,request.orientation_mode)
        if code or request.orientation_mode!=self.active.request.orientation_mode:
            response.code=code or 'UNSUPPORTED';response.reason=reason;return response
        if self.phase=='STOPPING':response.code='STOPPING';return response
        # Identical targets renew their source lifetime without interrupting execution.
        changed=xyz(request.target.pose.position)!=xyz(self.target.pose.position)
        self.target=copy.deepcopy(request.target);self.target_revision=request.target_revision
        self.last_target=self.get_clock().now().nanoseconds
        if changed:self.cycle.revoke();self.destination_changed=True
        response.accepted=True;response.code='ACCEPTED';response.target_revision=self.target_revision
        return response

    def state(self,source_stamps=None):
        now=self.get_clock().now().nanoseconds;wall=time.monotonic()
        self.cycle.observe_clock()
        if self.pose is None or self.twist is None:raise Rejected('state unavailable')
        pose,pose_wall=self.pose,self.pose_wall;twist,twist_wall=self.twist,self.twist_wall
        base_frame=self.get_namespace().strip("/")+"/base_link"
        base_frame=base_frame.lstrip("/")
        source_stamps=list(source_stamps) if source_stamps is not None else []
        window=50_000_000 if source_stamps else 80_000_000
        if self.pose_history and self.twist_history:
            # Pick actual samples inside the full joint synchronization window.
            # Nearest to source+40ms can select +51ms and repeatedly miss an
            # existing +27ms sample until the next camera epoch arrives.
            def candidates(history):
                return [(message,received) for message,received in history
                    if 0<ns(message.header.stamp)<=now and
                    now-ns(message.header.stamp)<=200_000_000 and wall-received<=.2 and
                    max([ns(message.header.stamp),*source_stamps])-
                    min([ns(message.header.stamp),*source_stamps])<=window]
            pairs=[];poses=candidates(self.pose_history);twists=candidates(self.twist_history)
            for p,pw in poses:
                for t,tw in twists:
                    stamps=[ns(p.header.stamp),ns(t.header.stamp),*source_stamps]
                    if (max(stamps)-min(stamps)<=window and
                            (t.header.frame_id!=base_frame or ns(p.header.stamp)==ns(t.header.stamp))):
                        pairs.append((p,pw,t,tw))
            if not pairs:raise Rejected('no fresh measured state pair inside perception window: '+str(dict(now_ns=now,source_ns=source_stamps,pose_ns=[ns(m.header.stamp) for m,_ in self.pose_history][-12:],twist_ns=[ns(m.header.stamp) for m,_ in self.twist_history][-12:])))
            pose,pose_wall,twist,twist_wall=max(pairs,key=lambda pair:
                (min(ns(pair[0].header.stamp),ns(pair[2].header.stamp)),
                 max(ns(pair[0].header.stamp),ns(pair[2].header.stamp))))
        for index,(message,received) in enumerate([(pose,pose_wall),(twist,twist_wall)]):
            age=(now-ns(message.header.stamp))/1e9
            if (index==0 and message.header.frame_id!=self.frame) or ns(message.header.stamp)<=0 or not 0<=age<=.2 or wall-received>.2:
                raise Rejected('state stale/frame mismatch: source_age='+str(age)+' wall_age='+str(wall-received)+' frame='+message.header.frame_id)
        if abs(ns(pose.header.stamp)-ns(twist.header.stamp))>80_000_000:
            raise Rejected('pose/twist skew')
        if not all(math.isfinite(v) for v in xyz(pose.pose.position)+xyz(twist.twist.linear)):
            raise Rejected('nonfinite state')
        pose,twist=copy.deepcopy(pose),copy.deepcopy(twist)
        if twist.header.frame_id!=self.frame:
            if twist.header.frame_id==base_frame and pose.header.stamp==twist.header.stamp:
                # Locked AS2 publishTwist publishes this earth pose from the
                # same transform chain and stamp, at the same body origin.
                q=pose.pose.orientation
            else:
                try:
                    transform=self.tf.lookup_transform(self.frame,twist.header.frame_id,Time.from_msg(twist.header.stamp))
                except TransformException as error:
                    raise TransformPending('source velocity TF unavailable: '+str(error)) from error
                q=transform.transform.rotation
            if abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.001:raise Rejected('invalid velocity TF')
            # A velocity at the same body origin changes basis by rotation only.
            v=np.asarray(xyz(twist.twist.linear));u=np.array([q.x,q.y,q.z])
            rotated=v+2*np.cross(u,np.cross(u,v)+q.w*v)
            twist.twist.linear=vector(rotated);twist.header.frame_id=self.frame
        return pose,twist

    async def ready_state(self):
        # Yield to the TF listener without blocking the single-thread executor.
        # Every attempt rechecks the original state freshness limits. Persistent
        # failure stops through the existing task/Behavior failure path.
        deadline=time.monotonic()+.05
        while True:
            try:return self.state()
            except TransformPending:
                if time.monotonic()>=deadline:raise
                await self.pause(.003)

    def on_completed(self,history,event):
        # Source headers name the immutable result; arrival is only notification.
        if (not event.revision or not event.sensor_header.frame_id or
                event.state_header.frame_id!=self.frame or
                min(ns(event.sensor_header.stamp),ns(event.state_header.stamp))<=0):
            return
        stamp=ns(event.sensor_header.stamp)
        if any(ns(old.sensor_header.stamp)==stamp for old in history):return
        history.append(copy.deepcopy(event))
        if self.timing:
            self.get_logger().info('NAVRL_COMPLETION_RECEIVED '+json.dumps(dict(
                source='map' if history is self.completed_maps else 'detector',
                sensor_ns=stamp,state_ns=ns(event.state_header.stamp),revision=event.revision,
                ros_now_ns=self.get_clock().now().nanoseconds,wall_ns=time.monotonic_ns())))

    def completed_pair(self,excluded):
        now=self.get_clock().now().nanoseconds
        def usable(event):
            stamps=[ns(event.sensor_header.stamp),ns(event.state_header.stamp)]
            return event.state_header.frame_id==self.frame and all(0<=now-v<=300_000_000 for v in stamps)
        pairs=[]
        for mapped in self.completed_maps:
            if not usable(mapped):continue
            for detected in self.completed_detections:
                if not usable(detected):continue
                key=(ns(mapped.sensor_header.stamp),ns(detected.sensor_header.stamp))
                stamps=[key[0],ns(mapped.state_header.stamp),key[1],ns(detected.state_header.stamp)]
                if (key in excluded or max(stamps)-min(stamps)>50_000_000 or
                        (not self.independent_sources and key[0]!=key[1])):continue
                pairs.append((min(stamps),max(stamps),mapped,detected,stamps,key))
        # Prefer the freshest complete tuple, independent of notification order.
        rejected=[]
        for _,__,mapped,detected,stamps,key in sorted(pairs,key=lambda p:p[:2],reverse=True):
            try:pose,twist=self.state(source_stamps=stamps)
            except Rejected as error:
                rejected.append(dict(stamps=stamps,reason=str(error)));continue
            # Admission reserves one 25ms query period plus two calculation
            # periods. The measured
            # 13ms inference counterexample started with only 5ms left. Wait for
            # a new completed tuple instead of launching work on near-expiry state.
            # This is a scheduling reserve, not a replacement freshness gate.
            if any(now-ns(h.stamp)>125_000_000 for h in (pose.header,twist.header)):
                rejected.append(dict(stamps=stamps,reason='less than 75ms state query and calculation reserve'))
                continue
            if self.timing and now-min(stamps)>150_000_000:
                self.get_logger().info('NAVRL_AGED_PAIR '+json.dumps(dict(now_ns=now,selected=stamps,
                    newer_rejected=rejected,maps=[[ns(e.sensor_header.stamp),ns(e.state_header.stamp)] for e in self.completed_maps],
                    detections=[[ns(e.sensor_header.stamp),ns(e.state_header.stamp)] for e in self.completed_detections])))
            return mapped,detected,pose,twist,key
        raise Rejected('no completed perception pair with fresh measured state inside 50ms: '+str(rejected[-3:]))

    async def snapshot(self,pose,twist,direction):
        if not self.map_history:return await self.stamped_snapshot(pose,twist,direction)
        deadline=time.monotonic()+.12;excluded=set();last_error='waiting for completion notifications'
        while time.monotonic()<deadline:
            try:
                mapped_epoch,detected_epoch,pose,twist,key=self.completed_pair(excluded)
            except Rejected as error:
                last_error=str(error);await self.pause(.003);continue
            ray=self.map_request_type();ray.position=copy.deepcopy(pose.pose.position)
            ray.start_angle=math.atan2(direction[1],direction[0]);ray.range=4.;ray.hres=10.
            ray.vfov_min=-10.;ray.vfov_max=20.;ray.vbeams=4
            ray.observation_stamp=copy.deepcopy(mapped_epoch.sensor_header.stamp)
            obs=GetDynamicObstaclesStamped.Request();obs.current_position=copy.deepcopy(pose.pose.position);obs.range=4.
            obs.observation_stamp=copy.deepcopy(detected_epoch.sensor_header.stamp)
            # Both requests bind to the same actual measured pose before dispatch.
            mapped,detected=await self.calculation_services.pair(self.map,ray,self.detector,obs,timeout=deadline-time.monotonic())
            for response,event,name in [(mapped,mapped_epoch,'map'),(detected,detected_epoch,'detector')]:
                if response.success and (response.sensor_header!=event.sensor_header or
                        response.state_header!=event.state_header or response.revision!=event.revision):
                    raise Rejected(name+' returned different completed epoch')
            if not mapped.success or not detected.success:
                # An event can race retention eviction. Never substitute latest.
                failed=[(name,r.error_code) for name,r in [('map',mapped),('detector',detected)] if not r.success]
                if any(code not in ('SOURCE_NOT_AVAILABLE','NOT_READY_OR_STALE','QUERY_OUTSIDE_SNAPSHOT') for _,code in failed):
                    raise Rejected('completed perception unavailable: '+str(failed))
                excluded.add(key);last_error=str(failed);await self.pause(.003);continue
            now=self.get_clock().now().nanoseconds
            state_stamps=[ns(pose.header.stamp),ns(twist.header.stamp)]
            stamps=state_stamps+[ns(h.stamp) for h in (mapped.sensor_header,mapped.state_header,
                                                       detected.sensor_header,detected.state_header)]
            if (time.monotonic()>deadline or max(stamps)-min(stamps)>50_000_000 or
                    any(not 0<=now-v<=150_000_000 for v in state_stamps) or
                    any(not 0<=now-v<=300_000_000 for v in stamps[2:])):
                # Select and query a new tuple; never relabel the frozen geometry.
                last_error='completed tuple expired during query';await self.pause(.003);continue
            if (len(mapped.points)!=432 or len(mapped.occupied_lower)!=len(mapped.occupied_upper) or
                    not len(detected.position)==len(detected.velocity)==len(detected.size)):
                raise Rejected('invalid perception array layout')
            self.snapshot_coverage=dict(sensor_ns=ns(mapped.sensor_header.stamp),origin_known=mapped.origin_known,
                observed=list(mapped.observed),first_unknown_distance=list(mapped.first_unknown_distance),
                known_samples=list(mapped.known_samples))
            rows=tuple(xyz(p)+xyz(v)+xyz(sz) for p,v,sz in zip(detected.position,detected.velocity,detected.size))
            return Snapshot(self.frame,min(state_stamps),ns(mapped.sensor_header.stamp),ns(detected.sensor_header.stamp),
                xyz(pose.pose.position),xyz(twist.twist.linear),tuple(map(tuple,np.asarray(mapped.points).reshape(144,3))),rows,True,
                xyz(mapped.safety_lower)+xyz(mapped.safety_upper),
                tuple(xyz(lo)+xyz(hi) for lo,hi in zip(mapped.occupied_lower,mapped.occupied_upper)))
        raise Rejected('perception alignment deadline: '+last_error)

    async def stamped_snapshot(self,pose,twist,direction):
        # Requests bind to exactly the frozen measured position, not a later pose.
        ray=self.map_request_type();ray.position=copy.deepcopy(pose.pose.position)
        ray.start_angle=math.atan2(direction[1],direction[0]);ray.range=4.;ray.hres=10.
        ray.vfov_min=-10.;ray.vfov_max=20.;ray.vbeams=4
        obs=GetDynamicObstaclesStamped.Request();obs.current_position=copy.deepcopy(pose.pose.position);obs.range=4.
        deadline=time.monotonic()+.12
        last_error='no paired perception epoch'
        while True:
            if time.monotonic()>deadline:raise Rejected('perception alignment deadline: '+last_error)
            mapped=await self.calculation_services.call(self.map,ray)
            if not mapped.success or not mapped.revision:
                if mapped.error_code=='NOT_READY_OR_STALE' or (self.map_history and mapped.error_code in ('SOURCE_NOT_AVAILABLE','QUERY_OUTSIDE_SNAPSHOT')):
                    # Occupancy integration and inflation complete in separate
                    # callbacks. Wait only inside the existing alignment budget;
                    # never publish an incomplete or expired map snapshot.
                    last_error='map '+mapped.error_code+' revision='+str(mapped.revision)
                    await self.pause(.003);continue
                raise Rejected('map unavailable: '+mapped.error_code)
            map_stamps=[ns(mapped.sensor_header.stamp),ns(mapped.state_header.stamp)]
            now=self.get_clock().now().nanoseconds
            if mapped.state_header.frame_id!=self.frame:raise Rejected('map frame mismatch')
            ages=[(now-v)/1e6 for v in map_stamps]
            if not all(0<=age<=300 for age in ages):
                last_error='map ages ms='+str(ages);await self.pause(.003);continue
            # A failed join must not pin an old detector epoch ahead of the
            # detector query: an independently advancing camera may already
            # have completed the matching frame while this map is unchanged.
            source_stamps=map_stamps
            state_stamps=[ns(pose.header.stamp),ns(twist.header.stamp)]
            if max(state_stamps+source_stamps)-min(state_stamps+source_stamps)>50_000_000:
                try:
                    pose,twist=self.state(source_stamps=source_stamps)
                    ray.position=copy.deepcopy(pose.pose.position);obs.current_position=copy.deepcopy(pose.pose.position)
                except Rejected as error:last_error=str(error)
                await self.pause(.003);continue
            # The map response is an immutable ray snapshot. Ask for the actual
            # detector completion with that exact image stamp, not a moving latest.
            obs.current_position=copy.deepcopy(pose.pose.position)
            # Independent LiDAR/camera sensors have different real epochs. Zero
            # asks for latest completed camera data; the same joint 50ms source
            # window below still applies to every sensor and measured state.
            obs.observation_stamp=header(0,self.frame).stamp if self.independent_sources else copy.deepcopy(mapped.sensor_header.stamp)
            while True:
                if time.monotonic()>deadline:raise Rejected('perception epoch join deadline: '+last_error)
                detected=await self.calculation_services.call(self.detector,obs)
                if detected.success:break
                last_error='detector '+detected.error_code
                if detected.error_code!='SOURCE_NOT_AVAILABLE':raise Rejected(last_error)
                if ns(detected.sensor_header.stamp)>ns(obs.observation_stamp):
                    # This image was not consumed; try the next real map epoch.
                    break
                await self.pause(.003)
            if not detected.success:await self.pause(.003);continue
            if self.independent_sources:
                # Cache only source headers, never geometry computed at a different
                # query position. A faster camera's latest result may be ahead of
                # the completed map while an older, still-fresh image matches it.
                epoch=(copy.deepcopy(detected.sensor_header),copy.deepcopy(detected.state_header))
                if not self.detector_epochs or self.detector_epochs[-1]!=epoch:
                    self.detector_epochs.append(epoch)
                now=self.get_clock().now().nanoseconds
                # Actual image headers include epochs that completed between two
                # service polls. They are only candidates: the native exact query
                # must prove completion and return the original measured state.
                known={ns(h.stamp):(h,None) for h in self.camera_headers}
                known.update({ns(pair[0].stamp):pair for pair in self.detector_epochs})
                candidates=[pair for pair in known.values()
                    if (pair[1] is None or pair[1].frame_id==self.frame) and
                    all(0<=now-ns(h.stamp)<=300_000_000 for h in pair if h is not None) and
                    max(map_stamps+[ns(h.stamp) for h in pair if h is not None])-
                    min(map_stamps+[ns(h.stamp) for h in pair if h is not None])<=50_000_000]
                # A received image header is not evidence of completed detection.
                # Try every admissible source candidate instead of repeatedly
                # selecting one missing/newer epoch and starving valid history.
                for selected in sorted(candidates,key=lambda pair:ns(pair[0].stamp),reverse=True):
                    if time.monotonic()>deadline:
                        raise Rejected('perception alignment deadline: '+last_error)
                    if selected[0].stamp==detected.sensor_header.stamp:
                        candidate=detected
                    else:
                        obs.observation_stamp=copy.deepcopy(selected[0].stamp)
                        candidate=await self.calculation_services.call(self.detector,obs)
                        if not candidate.success:
                            last_error='detector history '+candidate.error_code
                            if candidate.error_code in ('SOURCE_NOT_AVAILABLE','NOT_READY_OR_STALE'):
                                continue
                            raise Rejected(last_error)
                        if candidate.sensor_header.stamp!=obs.observation_stamp:
                            raise Rejected('detector returned wrong requested history epoch')
                    if candidate.state_header.frame_id!=self.frame:
                        raise Rejected('detector frame mismatch')
                    candidate_stamps=map_stamps+[ns(candidate.sensor_header.stamp),ns(candidate.state_header.stamp)]
                    if max(candidate_stamps)-min(candidate_stamps)>50_000_000:
                        continue
                    detected=candidate
                    self.detector_epochs.append((copy.deepcopy(detected.sensor_header),copy.deepcopy(detected.state_header)))
                    break
            if not self.independent_sources and detected.sensor_header.stamp!=obs.observation_stamp:
                raise Rejected('detector returned wrong requested epoch')
            if detected.state_header.frame_id!=self.frame:raise Rejected('detector frame mismatch')
            perception_stamps=map_stamps+[ns(detected.sensor_header.stamp),ns(detected.state_header.stamp)]
            stamps=state_stamps+perception_stamps
            if max(stamps)-min(stamps)>50_000_000:
                try:
                    pose,twist=self.state(source_stamps=perception_stamps)
                    ray.position=copy.deepcopy(pose.pose.position);obs.current_position=copy.deepcopy(pose.pose.position)
                except Rejected as error:last_error=str(error)
                await self.pause(.003);continue
            now=self.get_clock().now().nanoseconds
            ages=[(now-v)/1e6 for v in stamps]
            if any(not 0<=age<=200 for age in ages[:2]):
                # The detector RPC can age out a previously admissible state.
                # Re-pair against the full epoch, then re-query geometry at the
                # actual newly selected position. Perception's 300ms allowance
                # must never substitute for the state's separate 200ms budget.
                last_error='joined state ages ms='+str(ages[:2])
                try:
                    pose,twist=self.state(source_stamps=perception_stamps)
                    ray.position=copy.deepcopy(pose.pose.position);obs.current_position=copy.deepcopy(pose.pose.position)
                except Rejected as error:last_error=str(error)
                await self.pause(.003);continue
            if max(stamps)-min(stamps)>50_000_000 or not all(0<=age<=300 for age in ages):
                last_error='joined source ages ms='+str(ages);await self.pause(.003);continue
            break
        if len(mapped.points)!=432 or not len(detected.position)==len(detected.velocity)==len(detected.size):
            raise Rejected('invalid perception array layout')
        # Diagnostics retain the difference between observed free space and
        # rays traversing unknown cells. Neither mask changes policy inputs.
        self.snapshot_coverage=dict(sensor_ns=ns(mapped.sensor_header.stamp),
            origin_known=mapped.origin_known,observed=list(mapped.observed),
            first_unknown_distance=list(mapped.first_unknown_distance),known_samples=list(mapped.known_samples))
        rows=tuple(xyz(p)+xyz(v)+xyz(s) for p,v,s in zip(detected.position,detected.velocity,detected.size))
        return Snapshot(self.frame,min(ns(pose.header.stamp),ns(twist.header.stamp)),
            ns(mapped.sensor_header.stamp),ns(detected.sensor_header.stamp),xyz(pose.pose.position),
            xyz(twist.twist.linear),tuple(map(tuple,np.asarray(mapped.points).reshape(144,3))),rows,True)

    @staticmethod
    def calculation_pause(began_ns,now_ns):
        # 25ms is the calculation period, including RPC/inference work. Do not
        # add another full period after every completed command. Yield on an
        # overrun, without bursts of catch-up calculations.
        return max(.001,.025-(now_ns-began_ns)/1e9)

    @staticmethod
    def execution_speed(requested,session):
        # FollowReference Goal axes are float32; the acknowledged session
        # carries those actual executor bounds. Plan and certify within them.
        limits=(requested,*xyz(session.max_speed))
        if not all(math.isfinite(value) and value>0 for value in limits):
            raise Rejected('invalid Behavior speed bounds')
        return min(limits)

    async def prepare_policy(self,pose,twist,target,direction):
        # Exercise the complete real-input ROS/HTTP/CUDA path before acquiring
        # motion. Worker construction warmup alone did not prevent a 139ms
        # first policy RPC from exhausting the 150ms command-arrival watchdog.
        # Outputs are discarded; no cycle, memo or motion reference is created.
        began=time.monotonic_ns()
        for _ in range(2):
            snapshot=await self.snapshot(pose,twist,tuple(direction))
            encoded=encode(snapshot.position,snapshot.velocity,xyz(target.pose.position),direction,
                           snapshot.raypoints,snapshot.obstacles,detector_ready=snapshot.detector_ready,
                           robot_radius=self.cycle.radius,static_clearance=self.cycle.policy_static_clearance,
                           static_geometry=self.cycle.policy_static_geometry)
            await self.calculation_services.infer(snapshot,encoded)
            pose,twist=await self.ready_state()
        self.get_logger().info('NAVRL_POLICY_READY '+json.dumps(dict(
            elapsed_ms=(time.monotonic_ns()-began)/1e6,source_state_ns=snapshot.state_ns,
            source_lidar_ns=snapshot.lidar_ns,source_obstacles_ns=snapshot.obstacles_ns,
            inference_requests=self.calculation_services.serial)))

    async def start_behavior(self,target,speed,yaw):
        if not self.follow.server_is_ready():raise Rejected('Behavior unavailable')
        previous=self.session.session_id if self.session else ''
        request=FollowReference.Goal();request.target_pose.header.frame_id=self.frame
        request.target_pose.point=copy.deepcopy(target.pose.position)
        request.yaw.mode=YawMode.FIXED_YAW;request.yaw.angle=yaw
        request.max_speed_x=request.max_speed_y=request.max_speed_z=speed
        pending=self.follow.send_goal_async(request)
        try:self.behavior=await self.wait(pending,1.)
        except Exception:
            # Do not lose ownership of a late accepted Goal. Block new tasks, and
            # cancel it if its actual acknowledgement eventually arrives.
            self.blocked=True
            def late(f):
                try:
                    handle=f.result()
                    if handle.accepted:handle.cancel_goal_async()
                except Exception as error:self.get_logger().error('late Goal: '+str(error))
            pending.add_done_callback(late)
            raise
        if not self.behavior.accepted:self.behavior=None;raise Rejected('Behavior rejected Goal')
        deadline=time.monotonic()+1.
        while not (self.session and self.session.session_id!=previous and self.session.active and self.session.lease_token):
            if time.monotonic()>deadline:raise Rejected('Behavior session handshake timeout')
            await self.pause()
        self.session_id=self.session.session_id
        return copy.deepcopy(self.session)

    async def stop_behavior(self):
        self.cycle.revoke();self.phase='STOPPING'
        if self.behavior is None:
            # No requested motion does not itself certify a measured stop.
            began=time.monotonic();first=None
            while time.monotonic()-began<.6:
                try:
                    _,twist=self.state();now=self.get_clock().now().nanoseconds
                    hold=self.mode and self.mode.input_control_mode.control_mode in [ControlMode.HOVER,ControlMode.POSITION]
                    if (hold and 0<=now-ns(self.mode.header.stamp)<=200_000_000 and
                        math.hypot(*xyz(twist.twist.linear))<=.1):
                        if first is None:first=(time.monotonic(),ns(twist.header.stamp))
                        if time.monotonic()-first[0]>=.3 and ns(twist.header.stamp)-first[1]>=300_000_000:
                            return not self.blocked
                    else:first=None
                except Exception:first=None
                await self.pause()
            return False
        try:
            await self.wait(self.behavior.cancel_goal_async(),1.)
            deadline=time.monotonic()+self.stop_timeout
            while time.monotonic()<deadline:
                if (self.session and self.session.session_id==self.session_id and self.session.stopped and
                    not self.session.lease_token and time.monotonic()-self.session_wall<=.2):
                    self.behavior=None;return True
                await self.pause()
        except Exception as error:self.get_logger().error('stop: '+str(error))
        self.blocked=True;return False

    def feedback(self,handle,pose,distance):
        feedback=NavigateToPose.Feedback();feedback.phase=self.phase;feedback.current_pose=pose
        feedback.distance_remaining=distance;feedback.revision=self.target_revision
        feedback.target_revision=self.target_revision;feedback.arrived=False;handle.publish_feedback(feedback)

    async def execute(self,handle):
        result=NavigateToPose.Result();completion_stopped=False
        self.active=handle;self.target=copy.deepcopy(handle.request.target)
        self.target_revision=1;self.destination_changed=False;self.phase='STARTING'
        self.last_target=start=self.get_clock().now().nanoseconds;wall_start=time.monotonic()
        request=handle.request
        code,reason=self.validate_target(self.target,request.orientation_mode)
        speed=request.max_speed if request.use_max_speed else self.speed
        tolerance=request.position_tolerance if request.use_position_tolerance else self.tolerance
        timeout=request.timeout if request.use_timeout else self.task_timeout
        if request.arrival_behavior!=NavigateToPose.Goal.COMPLETE:code,reason='UNSUPPORTED','HOLD not implemented'
        if any(not math.isfinite(v) or v<=0 for v in [speed,tolerance,timeout]):
            code,reason='INVALID_GOAL','invalid speed, tolerance or timeout'
        if request.use_target_timeout and (not math.isfinite(request.target_timeout) or request.target_timeout<=0):
            code,reason='INVALID_GOAL','invalid target timeout'
        try:
            if code:raise Rejected(reason)
            if not self.enabled:code='NOT_READY';raise Rejected('output disabled')
            while True:
                if handle.is_cancel_requested:code,reason='CANCELED','client canceled';break
                now=self.get_clock().now().nanoseconds
                if (now-start)/1e9>timeout or time.monotonic()-wall_start>timeout:
                    code,reason='TIMEOUT','task deadline';break
                if request.use_target_timeout and (now-self.last_target)/1e9>request.target_timeout:
                    code,reason='TARGET_TIMEOUT','target stream expired';break
                pose,twist=await self.ready_state();target=copy.deepcopy(self.target)
                distance=math.dist(xyz(pose.pose.position),xyz(target.pose.position))
                self.feedback(handle,pose,distance)
                if self.destination_changed:
                    if not await self.stop_behavior():raise Rejected('target handoff stop unconfirmed')
                    self.destination_changed=False;self.phase='STARTING';continue
                if distance<=tolerance:
                    if not await self.stop_behavior():raise Rejected('arrival stop unconfirmed')
                    final,_=await self.ready_state()
                    if math.dist(xyz(final.pose.position),xyz(self.target.pose.position))<=tolerance:
                        completion_stopped=True
                        code,reason='SUCCEEDED','arrived and stopped';break
                    self.phase='STARTING';continue
                if self.behavior is None:
                    q=pose.pose.orientation
                    if not all(math.isfinite(v) for v in [q.x,q.y,q.z,q.w]) or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.001:
                        raise Rejected('invalid localization quaternion')
                    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                    direction=np.asarray(xyz(target.pose.position))-np.asarray(xyz(pose.pose.position));direction[2]=0
                    if np.linalg.norm(direction)<1e-6:direction=np.array([math.cos(yaw),math.sin(yaw),0.])
                    prepared_revision=self.target_revision
                    await self.prepare_policy(pose,twist,target,direction)
                    if handle.is_cancel_requested or self.destination_changed or prepared_revision!=self.target_revision:
                        continue
                    # The warmup snapshot/output is never used for movement.
                    pose,twist=await self.ready_state()
                    session=await self.start_behavior(target,speed,yaw)
                    self.cycle.activate(Execution(session.session_id,session.lease_token,session.revision,
                                                 xyz(target.pose.position),tuple(direction),self.execution_speed(speed,session),tolerance if self.arrival_region else 0.))
                    self.phase='NAVIGATING'
                    continue
                session=self.session
                if not session or session.session_id!=self.session_id or not session.active:
                    raise Rejected('Behavior revoked execution: '+(session.reason if session else 'missing session'))
                generation=self.cycle.generation
                began_wall=time.monotonic_ns();self.calculation_services.measurements=[] if self.timing else None
                try:snapshot=await self.snapshot(pose,twist,self.cycle.execution.direction)
                except Rejected as error:
                    if self.timing:self.get_logger().info('NAVRL_SNAPSHOT_REJECT '+json.dumps(dict(reason=str(error),ros_now_ns=self.get_clock().now().nanoseconds,calls=self.calculation_services.measurements)))
                    raise
                paired_wall=time.monotonic_ns()
                # Cancel/update may occur during map queries, before compute captures generation.
                if handle.is_cancel_requested or self.destination_changed or generation!=self.cycle.generation:continue
                # Sparse source-preserving evidence separates model preference
                # from safety correction and actual downstream movement.
                policy_sample=None;sample_goal=self.cycle.execution.goal
                sample_coverage=copy.deepcopy(self.snapshot_coverage)
                async def infer(encoded):
                    nonlocal policy_sample
                    preferred=await self.calculation_services.infer(snapshot,encoded)
                    if self.calculation_services.serial%20==0:
                        policy_sample=dict(position=snapshot.position,velocity=snapshot.velocity,
                            state_ns=snapshot.state_ns,goal=sample_goal,
                            lidar_ns=snapshot.lidar_ns,obstacles_ns=snapshot.obstacles_ns,
                            raypoints=snapshot.raypoints,obstacles=snapshot.obstacles,
                            robot_radius=self.cycle.radius,max_speed=self.cycle.execution.max_speed,
                            policy_static_clearance=self.cycle.policy_static_clearance,policy_static_geometry=self.cycle.policy_static_geometry,
                            encoded=encoded,preferred=tuple(map(float,preferred)),planning_goal=tuple(map(float,self.cycle.planning_goal)),coverage=sample_coverage)
                    return preferred
                try:command=await self.cycle.compute(snapshot,infer,self.calculation_services.safe)
                except ObservationExpired as error:
                    # No frame was committed. Retry only with a newly acquired
                    # source snapshot; never refresh or republish old observations.
                    # Session revocation and unchanged Behavior timeouts still
                    # bound sustained input loss and startup with no commands.
                    if self.timing:self.get_logger().info('NAVRL_CYCLE_DROP '+json.dumps(dict(reason=str(error),ros_now_ns=self.get_clock().now().nanoseconds,calls=self.calculation_services.measurements)))
                    await self.pause(.003);continue
                except Rejected:
                    if handle.is_cancel_requested or self.destination_changed:continue
                    raise
                if handle.is_cancel_requested or self.destination_changed or generation!=self.cycle.generation:continue
                frame=VelocityFrame();frame.header=header(command.computed_ns,command.frame)
                frame.observation_stamp=header(command.observation_ns,command.frame).stamp
                frame.session_id=command.execution.session;frame.lease_token=command.execution.token
                frame.revision=command.execution.revision;frame.sequence=command.sequence
                frame.velocity=vector(command.velocity);frame.safety_valid=True
                self.publisher.publish(frame)
                self.calculation_events.publish(String(data=json.dumps(dict(route=command.route,
                    session=command.execution.session,revision=command.execution.revision,sequence=command.sequence,
                    computed_ns=command.computed_ns,observation_ns=command.observation_ns,
                    velocity=command.velocity,inference_requests=self.calculation_services.serial,inference_cache_hit=self.cycle.inference_cache_hit,policy_sample=policy_sample,
                    terminal_sample=(dict(position=snapshot.position,velocity=snapshot.velocity,state_ns=snapshot.state_ns,
                        lidar_ns=snapshot.lidar_ns,obstacles_ns=snapshot.obstacles_ns,raypoints=snapshot.raypoints,obstacles=snapshot.obstacles,
                        guide=tuple(map(float,self.cycle.planning_goal)),goal=sample_goal,radius=self.cycle.radius,max_speed=self.cycle.execution.max_speed)
                        if command.route=='arrival' and command.sequence%25==0 and np.linalg.norm(command.velocity)<.05 else None),
                    timing=(dict(began_wall_ns=began_wall,paired_wall_ns=paired_wall,published_wall_ns=time.monotonic_ns(),
                        calls=self.calculation_services.measurements) if self.timing else None)))))
                await self.pause(self.calculation_pause(began_wall,time.monotonic_ns()))
        except Exception as error:
            if handle.is_cancel_requested:code,reason='CANCELED','client canceled'
            else:code=code or 'EXECUTION_FAILED';reason=str(error)
        finally:
            # Arrival already obtained the Behavior's measured-stop certificate,
            # then checked the final measured pose. No motion was requested
            # afterward; starting another stop transaction can lose that result.
            stopped=completion_stopped or await self.stop_behavior()
            result.stop_confirmed=stopped
            if not stopped:
                self.blocked=True
                if code not in ['INVALID_GOAL','UNSUPPORTED','NOT_READY']:code='STOP_UNCONFIRMED'
            result.success=code=='SUCCEEDED' and stopped;result.code=code;result.reason=reason
            if self.pose:result.final_pose=copy.deepcopy(self.pose)
            if handle.is_cancel_requested:handle.canceled()
            elif result.success:handle.succeed()
            else:handle.abort()
            self.active=None;self.target=None;self.busy=False
        return result


def main():
    rclpy.init();node=Navigation();executor=SingleThreadedExecutor();executor.add_node(node)
    try:executor.spin()
    except KeyboardInterrupt:pass
    finally:node.cycle.revoke();executor.shutdown();node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
