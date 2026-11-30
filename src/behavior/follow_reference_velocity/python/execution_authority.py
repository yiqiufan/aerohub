#!/usr/bin/env python3
"""Motion lease + token-bound mode proxy + atomic reference fencing.

Only the managed velocity topology is currently supported. No native takeoff/path
compatibility is implied. Controller inputs must be remapped to execution/accepted/*.
"""
import math
from collections import deque
import json
import fcntl
import secrets
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from as2_msgs.msg import ControlMode, ControllerInfo, PlatformInfo, PlatformStatus
from as2_msgs.srv import SetControlMode
from geometry_msgs.msg import PoseStamped, TwistStamped
from uav_follow_reference_velocity.msg import GuardedReference, LeaseState
from uav_follow_reference_velocity.srv import ExecutionLease
from uav_motion_resource.lease import MotionLease


def stamp(value):
    if value.sec < 0 or not 0 <= value.nanosec < 1000000000:
        return -1
    return value.sec*1000000000+value.nanosec


class ExecutionAuthority(Node):
    def __init__(self, **kwargs):
        super().__init__('execution_authority', **kwargs)
        self.enabled = self.declare_parameter('output_enabled', False).value
        self.owners = set(self.declare_parameter('allowed_owners', ['']).value)-{''}
        self.frame = self.declare_parameter('planning_frame', 'earth').value
        self.velocity_frame = self.declare_parameter('velocity_frame', self.frame).value
        self.native_enabled = self.declare_parameter('native_system_enabled', False).value
        self.native_identity='';self.native_epoch=0;self.native_mode=False
        journal = self.declare_parameter('motion_lock_dir', '').value
        self.motion = MotionLease(self.get_namespace(), journal or None)
        self.age = self.positive('state_age', .2)
        self.command_age = self.positive('command_age', .15)
        self.observation_age = self.positive('observation_age', .3)
        self.startup = self.positive('startup_timeout', 2.)
        self.ttl = self.positive('lease_timeout', .4)
        self.dwell = self.positive('stop_dwell', .3)
        self.stop_speed = self.positive('stop_speed', .1)
        self.max_speed = self.positive('max_speed', 1.)
        self.lock = threading.RLock()
        self.active = None
        self.retired = []
        self.source_history={name:deque(maxlen=64) for name in ['mode','platform','twist']}
        self.mode = None; self.platform = None; self.twist = None
        self.mode_received = self.platform_received = self.twist_received = 0.
        self.last_ros = self.get_clock().now().nanoseconds
        self.progress_wall = time.monotonic()
        self.hold_since = None; self.hold_sample = None; self.bootstrap_ready = False
        self.pending_mode = None
        self.async_group = ReentrantCallbackGroup()
        self.mode_client = self.create_client(SetControlMode, 'execution/controller/set_control_mode',
                                              callback_group=self.async_group)
        self.lease_pub = self.create_publisher(LeaseState, 'execution/lease_state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pose_pub = self.create_publisher(PoseStamped, 'execution/accepted/motion_reference/pose', qos_profile_sensor_data)
        self.twist_pub = self.create_publisher(TwistStamped, 'execution/accepted/motion_reference/twist', qos_profile_sensor_data)
        self.create_subscription(ControllerInfo, 'controller/info', self.on_mode, 10)
        self.create_subscription(PlatformInfo, 'platform/info', self.on_platform, 10)
        self.create_subscription(TwistStamped, 'self_localization/twist', self.on_twist, qos_profile_sensor_data)
        self.create_subscription(GuardedReference, 'execution/guarded_reference', self.on_reference, qos_profile_sensor_data)
        self.create_service(ExecutionLease, 'execution/lease', self.on_lease)
        if self.native_enabled:
            self.create_service(SetControlMode,'execution/system/controller/set_control_mode',self.system_mode,
                                callback_group=self.async_group)
            self.create_subscription(PoseStamped,'execution/system/motion_reference/pose',self.system_pose,qos_profile_sensor_data)
            self.create_subscription(TwistStamped,'execution/system/motion_reference/twist',self.system_twist,qos_profile_sensor_data)
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.02, self.tick, clock=self.clock)

    def system_owner(self):
        if not self.enabled or not self.native_enabled or self.active is not None:
            return ''
        text=self.motion.owner()
        try:
            record=json.loads(text)
            if record.get('namespace')!=self.motion.namespace or record.get('operation') not in ['system.takeoff','system.land']:
                return ''
            # A sticky record without a live flock owner must never grant ingress.
            with self.motion.path.open('r+') as stream:
                try:fcntl.flock(stream,fcntl.LOCK_EX|fcntl.LOCK_NB)
                except BlockingIOError:return text
                fcntl.flock(stream,fcntl.LOCK_UN)
        except (OSError,ValueError):pass
        return ''

    def system_identity(self):
        identity=self.system_owner()
        if identity!=self.native_identity:
            self.native_identity=identity;self.native_epoch=self.get_clock().now().nanoseconds
            self.native_mode=False
        return identity

    async def system_mode(self,request,response):
        with self.lock:
            identity=self.system_identity()
            if not identity or self.pending_mode is not None:return response
            mode=request.control_mode
            if mode.control_mode not in [ControlMode.POSITION,ControlMode.SPEED,ControlMode.HOVER]:return response
            future=self.begin_mode(mode)
            if future is None:return response
        try:
            result=await future
            with self.lock:
                response.success=bool(result.success and identity==self.system_identity())
                self.native_mode=response.success
        except Exception as error:self.get_logger().error('System mode: '+str(error))
        finally:
            with self.lock:
                if self.pending_mode is future:self.pending_mode=None
        return response

    def system_reference(self,msg,publisher,values):
        with self.lock:
            now=self.get_clock().now().nanoseconds
            if (not self.system_identity() or not self.native_mode or self.pending_mode is not None or
                stamp(msg.header.stamp)<self.native_epoch or not self.fresh(msg.header.stamp,now,self.command_age) or
                not msg.header.frame_id or not all(math.isfinite(v) for v in values)):return
            publisher.publish(msg)

    def system_pose(self,msg):
        p=msg.pose.position;q=msg.pose.orientation
        if abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.001:return
        self.system_reference(msg,self.pose_pub,[p.x,p.y,p.z,q.x,q.y,q.z,q.w])

    def system_twist(self,msg):
        v=msg.twist.linear;w=msg.twist.angular
        self.system_reference(msg,self.twist_pub,[v.x,v.y,v.z,w.x,w.y,w.z])

    def positive(self, name, default):
        value = self.declare_parameter(name, default).value
        if not math.isfinite(value) or value <= 0:
            raise ValueError(name+' must be finite and positive')
        return value

    def receive_source(self, name, msg):
        with self.lock:
            wall=time.monotonic()
            self.source_history[name].append((msg,wall))
            self.promote_sources(self.get_clock().now().nanoseconds,wall)

    def promote_sources(self, now, wall):
        # Independent DDS delivery can precede this node's /clock callback.
        # Retain original source/arrival times and use only an admissible sample.
        for name,history in self.source_history.items():
            candidates=[(msg,received) for msg,received in history
                if self.fresh(msg.header.stamp,now,self.age) and 0<=wall-received<=self.age]
            selected=max(candidates,key=lambda row:stamp(row[0].header.stamp)) if candidates else (None,0.)
            setattr(self,name,selected[0]);setattr(self,name+'_received',selected[1])

    def on_mode(self, msg):self.receive_source('mode',msg)
    def on_platform(self, msg):self.receive_source('platform',msg)
    def on_twist(self, msg):self.receive_source('twist',msg)

    def fresh(self, value, now, seconds):
        value = stamp(value)
        return value > 0 and value <= now and now-value <= seconds*1e9

    def observe_clock(self, now, wall):
        if now < self.last_ros:
            for history in self.source_history.values():history.clear()
            self.stop('ROS clock reversed')
            self.bootstrap_ready = False
        if now != self.last_ros:
            self.last_ros = now; self.progress_wall = wall

    def healthy(self, now, wall):
        self.promote_sources(now,wall)
        return (wall-self.progress_wall <= self.age and self.mode is not None and self.platform is not None and
                self.twist is not None and self.platform.connected and self.platform.armed and self.platform.offboard and
                self.platform.status.state == PlatformStatus.FLYING and
                self.fresh(self.mode.header.stamp, now, self.age) and
                self.fresh(self.platform.header.stamp, now, self.age) and
                self.fresh(self.twist.header.stamp, now, self.age) and
                self.twist.header.frame_id == self.velocity_frame and
                all(math.isfinite(v) for v in [self.twist.twist.linear.x,self.twist.twist.linear.y,self.twist.twist.linear.z]) and
                all(wall-v <= self.age for v in [self.mode_received,self.platform_received,self.twist_received]))

    def stop_confirmed(self, now, wall):
        healthy = self.healthy(now, wall)
        speed = math.inf if self.twist is None else math.hypot(self.twist.twist.linear.x,
                                                             self.twist.twist.linear.y,self.twist.twist.linear.z)
        hold = (self.mode is not None and self.mode.input_control_mode.control_mode in
                [ControlMode.HOVER,ControlMode.POSITION])
        if not healthy or not hold or not math.isfinite(speed) or speed > self.stop_speed:
            self.hold_since = self.hold_sample = None
            return False
        if self.hold_since is None:
            self.hold_since = wall; self.hold_sample = stamp(self.twist.header.stamp)
        return wall-self.hold_since >= self.dwell and stamp(self.twist.header.stamp)-self.hold_sample >= self.dwell*1e9

    def stop(self, reason):
        if self.active and not self.active['stopping']:
            self.active['stopping'] = True; self.active['reason'] = reason
            self.hold_since = self.hold_sample = None

    def publish_lease(self):
        msg = LeaseState(); msg.header.stamp = self.get_clock().now().to_msg()
        if self.active:
            msg.owner = self.active['owner']; msg.session_id = self.active['session']
            msg.token = self.active['token']; msg.speed_allowed = not self.active['stopping']
            msg.hold_allowed = True
        self.lease_pub.publish(msg)

    def on_lease(self, request, response):
        with self.lock:
            now = self.get_clock().now().nanoseconds; wall = time.monotonic()
            self.observe_clock(now, wall)
            if request.operation == ExecutionLease.Request.RELEASE:
                # Releasing an already inactive token is idempotent and never touches a new owner.
                if self.active is None or request.token != self.active['token']:
                    response.success = bool(request.token); response.message = 'token already inactive'; return response
                if request.owner != self.active['owner'] or request.session_id != self.active['session']:
                    response.message = 'identity mismatch'; return response
                self.stop('release requested')
                if self.pending_mode is not None or not self.stop_confirmed(now,wall):
                    response.message = 'STOPPING: waiting for measured stop'; return response
                self.retire()
                self.bootstrap_ready = True
                self.publish_lease(); response.success = True; return response
            if request.operation != ExecutionLease.Request.ACQUIRE:
                response.message = 'unsupported operation'; return response
            if not self.enabled or request.owner not in self.owners or not request.session_id or len(request.session_id)>128 or request.token:
                response.message = 'disabled or unauthorized identity'; return response
            if self.active is not None or self.pending_mode is not None or not self.bootstrap_ready or not self.mode_client.service_is_ready() or not self.stop_confirmed(now,wall):
                response.message = 'BUSY_OR_NOT_STOPPED'; return response
            if not self.motion.acquire('navigation.navrl.velocity'):
                response.message='MOTION_JOURNAL_BUSY_OR_BLOCKED';return response
            token = 'lease_'+secrets.token_hex(16)
            self.active = dict(owner=request.owner, session=request.session_id, token=token,
                expires=wall+self.startup, grant=now, sequence=0, stopping=False, reason='', mode_epoch=now, last_computed=0, last_observed=0)
            # Bind a native SetControlMode endpoint to this immutable token. Old endpoints cannot
            # affect a new lease, even if a late request shares the same owner node name.
            async def proxy(req, res):
                return await self.mode_request(token, req, res)
            service = self.create_service(SetControlMode, 'execution/'+token+'/controller/set_control_mode',
                                          proxy, callback_group=self.async_group)
            publisher = self.create_publisher(ControllerInfo, 'execution/'+token+'/controller/info',10)
            self.active['service'] = service
            self.active['info_pub'] = publisher
            response.success = True; response.token = token
            self.publish_lease(); return response

    def retire(self):
        if self.active:
            self.retired.append((time.monotonic()+2.,self.active['service'],self.active['info_pub']))
        self.active=None
        self.motion.release(True)

    def begin_mode(self, mode):
        if self.pending_mode is not None or not self.mode_client.service_is_ready():
            return None
        request = SetControlMode.Request(); request.control_mode = mode
        future = self.mode_client.call_async(request)
        self.pending_mode = future
        return future

    async def mode_request(self, token, request, response):
        with self.lock:
            if not self.enabled or not self.active or self.active['token'] != token:
                return response
            mode = request.control_mode
            speed = mode.control_mode == ControlMode.SPEED and mode.yaw_mode == ControlMode.YAW_ANGLE
            hold = mode.control_mode == ControlMode.HOVER and mode.yaw_mode == ControlMode.NONE
            now = self.get_clock().now().nanoseconds; wall = time.monotonic()
            self.observe_clock(now,wall)
            if wall>self.active['expires']:
                self.stop('lease expired before mode request')
            if hold:
                self.stop('owner requested hold')
            elif not speed or self.active['stopping'] or not self.healthy(now,wall):
                return response
            future = self.begin_mode(mode)
            if future is None:
                return response
        # Keep outstanding work fenced until its real reply; a client timeout does not free it.
        try:
            result = await future
            with self.lock:
                response.success = bool(result.success and self.active and self.active['token']==token)
                if response.success and speed:
                    if self.active['stopping']:
                        response.success = False
                    else:
                        self.active['mode_epoch'] = self.get_clock().now().nanoseconds
        except Exception as error:
            self.get_logger().error('controller mode call failed: '+str(error))
        finally:
            with self.lock:
                if self.pending_mode is future:
                    self.pending_mode = None
        return response

    def on_reference(self, msg):
        with self.lock:
            now = self.get_clock().now().nanoseconds; wall = time.monotonic()
            self.observe_clock(now,wall)
            a = self.active
            if a is not None and wall>a['expires']:
                self.stop('lease expired before reference');return
            if (not self.enabled or a is None or a['stopping'] or self.pending_mode is not None or
                not self.healthy(now,wall) or msg.owner!=a['owner'] or msg.session_id!=a['session'] or
                msg.token!=a['token'] or not msg.safety_valid or msg.sequence<=a['sequence'] or
                msg.pose.header!=msg.twist.header or msg.twist.header.frame_id!=self.frame or
                not self.fresh(msg.twist.header.stamp,now,self.command_age) or
                not self.fresh(msg.observation_stamp,now,self.observation_age) or
                stamp(msg.observation_stamp)>stamp(msg.twist.header.stamp) or
                stamp(msg.twist.header.stamp)<max(a['grant'],a['mode_epoch'],a['last_computed']) or
                stamp(msg.observation_stamp)<a['last_observed'] or
                self.mode.input_control_mode.control_mode!=ControlMode.SPEED or
                self.mode.input_control_mode.yaw_mode!=ControlMode.YAW_ANGLE):
                return
            v=msg.twist.twist.linear; q=msg.pose.pose.orientation; angular=msg.twist.twist.angular
            values=[v.x,v.y,v.z,q.x,q.y,q.z,q.w,angular.x,angular.y,angular.z,
                    msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z]
            if (not all(math.isfinite(x) for x in values) or math.hypot(v.x,v.y,v.z)>self.max_speed+1e-6 or
                abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>1e-3 or
                abs(q.x)>1e-6 or abs(q.y)>1e-6 or any(abs(x)>1e-6 for x in [angular.x,angular.y,angular.z])):
                return
            self.pose_pub.publish(msg.pose); self.twist_pub.publish(msg.twist)
            a['sequence']=msg.sequence; a['expires']=wall+self.ttl
            a['last_computed']=stamp(msg.twist.header.stamp);a['last_observed']=stamp(msg.observation_stamp)

    def tick(self):
        with self.lock:
            now=self.get_clock().now().nanoseconds; wall=time.monotonic()
            self.observe_clock(now,wall)
            for entry in list(self.retired):
                if wall>=entry[0]:
                    self.destroy_service(entry[1]);self.destroy_publisher(entry[2]);self.retired.remove(entry)
            stopped=self.stop_confirmed(now,wall)
            if self.active:
                if wall>self.active['expires'] or not self.healthy(now,wall):
                    self.stop('lease expired or state unavailable')
                    stopped=self.stop_confirmed(now,wall)
                if self.mode is not None:
                    self.active['info_pub'].publish(self.mode)
                if self.active['stopping']:
                    # Do not wait for a dead producer to send hold or release.
                    if not stopped and self.pending_mode is None and self.mode_client.service_is_ready() and (not self.healthy(now,wall) or self.mode.input_control_mode.control_mode not in [ControlMode.HOVER,ControlMode.POSITION]):
                        mode=ControlMode();mode.control_mode=ControlMode.HOVER;mode.yaw_mode=ControlMode.NONE
                        future=self.begin_mode(mode)
                        if future is not None:
                            future.add_done_callback(self.hold_reply)
                    # A grace interval permits the live Behavior to report its own stopped state.
                    if stopped and self.pending_mode is None and wall-self.hold_since>=self.dwell+.5:
                        self.retire(); self.bootstrap_ready=True
            else:
                self.bootstrap_ready=stopped and self.pending_mode is None
                # No motion authority while the shared journal is unowned by this process.
                # Bootstrap/recovery must be performed by its existing owner or an operator.

            self.publish_lease()

    def hold_reply(self, future):
        with self.lock:
            # A reply is not measured stop; it only settles outstanding mode work.
            try:future.result()
            except Exception as error:self.get_logger().error('hold mode call failed: '+str(error))
            if self.pending_mode is future:self.pending_mode=None


    def destroy_node(self):
        # Process exit is never stop proof. Preserve the existing sticky journal semantics.
        self.motion.release(False)
        return super().destroy_node()


def main():
    rclpy.init();node=ExecutionAuthority();executor=MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:executor.spin()
    except KeyboardInterrupt:pass
    finally:executor.shutdown();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
