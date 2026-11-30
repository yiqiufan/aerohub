"""Public navigation task; execution remains in the FollowReference Behavior."""
import copy
import math
import threading
import time

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from as2_msgs.action import FollowReference
from as2_msgs.msg import ControllerInfo, ControlMode, YawMode
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import Bool
from uav_follow_reference_acro.msg import ControlFrame
from uav_motion_resource.lease import MotionLease
from uav_planner_interfaces.action import NavigateToPose
from uav_planner_interfaces.srv import UpdateNavigationTarget


def stamp(header):
    return header.stamp.sec+header.stamp.nanosec*1e-9


def position(pose):
    p=pose.pose.position
    return (p.x,p.y,p.z)


class Navigation(Node):
    def __init__(self):
        super().__init__('avoid_mpc_navigation')
        self.task_mode=self.declare_parameter('task_mode','global_goal').value
        if self.task_mode not in ('global_goal','forward'):raise ValueError('Unknown original task mode')
        self.task_yaw=float(self.declare_parameter('task_frame_yaw',0.).value)
        if not math.isfinite(self.task_yaw):raise ValueError('Invalid task frame yaw')
        self.speed=float(self.declare_parameter('max_speed',1.).value)
        self.tolerance=float(self.declare_parameter('position_tolerance',.5).value)
        self.lock=threading.RLock()
        self.motion=MotionLease(self.get_namespace())
        self.reserved=False
        self.task_handle=self.pending=self.behavior=self.result_future=self.cancel_future=None
        self.pose=self.twist=self.controller=None
        self.ready=False;self.ready_wall=-math.inf;self.last_control=-math.inf
        self.finished=None;self.phase='idle';self.stopped=False
        self.outcome=None;self.stable_since=None;self.arrival_since=None;self.target_revision=0
        self.stop_wall=None;self.retarget=False
        group=ReentrantCallbackGroup()
        self.client=ActionClient(self,FollowReference,'FollowReferenceBehavior',callback_group=group)
        self.server=ActionServer(self,NavigateToPose,'navigate_to_pose',
            goal_callback=self.on_goal,cancel_callback=lambda _:CancelResponse.ACCEPT,
            execute_callback=self.execute,callback_group=group)
        self.update_service=self.create_service(UpdateNavigationTarget,'navigate_to_pose/update_target',self.update)
        self.create_subscription(PoseStamped,'self_localization/pose',lambda m:setattr(self,'pose',m),qos_profile_sensor_data)
        self.create_subscription(TwistStamped,'self_localization/twist',lambda m:setattr(self,'twist',m),qos_profile_sensor_data)
        self.create_subscription(ControllerInfo,'controller/info',lambda m:setattr(self,'controller',m),qos_profile_sensor_data)
        self.create_subscription(Bool,'avoid_mpc/ready',self.on_ready,1)
        self.create_subscription(ControlFrame,'external_acro/control',lambda _:setattr(self,'last_control',time.monotonic()),qos_profile_sensor_data)
        # Wall timer keeps stop deadlines progressing if ROS time freezes.
        self.timer=self.create_timer(.05,self.tick,clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))

    def on_ready(self,msg):
        self.ready=msg.data;self.ready_wall=time.monotonic()

    def now_s(self):
        return self.get_clock().now().nanoseconds/1e9

    def fresh(self):
        now=self.now_s()
        return (self.pose is not None and self.twist is not None and self.pose.header.frame_id=='earth'
                and 0<=now-stamp(self.pose.header)<=.25 and 0<=now-stamp(self.twist.header)<=.25)

    def on_goal(self,_):
        with self.lock:
            if self.reserved or not self.motion.acquire('navigation.avoid_mpc'):
                return GoalResponse.REJECT
            self.reserved=True;self.stopped=False
            return GoalResponse.ACCEPT

    @staticmethod
    def validate_target(target,mode,task_yaw=0.,task_mode="global_goal"):
        if target.header.frame_id!='earth' or not all(map(math.isfinite,position(target))):
            return 'INVALID_GOAL','Target must be finite earth ENU'
        if mode not in (NavigateToPose.Goal.UNCONSTRAINED,NavigateToPose.Goal.TARGET_YAW):
            return 'UNSUPPORTED','Baseline supports unconstrained orientation or task-frame zero target yaw; keep-yaw is unsupported'
        if mode==NavigateToPose.Goal.TARGET_YAW:
            q=target.pose.orientation
            if not all(map(math.isfinite,(q.x,q.y,q.z,q.w))) or abs(sum(v*v for v in (q.x,q.y,q.z,q.w))-1)>1e-3:
                return 'INVALID_GOAL','Target yaw requires unit quaternion'
            if abs(q.x)>1e-6 or abs(q.y)>1e-6:
                return 'UNSUPPORTED','Target yaw must be a yaw-only quaternion'
            if abs(math.remainder(math.atan2(2*q.w*q.z,1-2*q.z*q.z)-task_yaw,2*math.pi))>1e-6:
                return 'UNSUPPORTED','Upstream baseline uses task-frame zero yaw'
        if task_mode=='forward':
            x,y,_=position(target);c,s=math.cos(task_yaw),math.sin(task_yaw)
            if abs(-s*x+c*y)>.05 or not 0<c*x+s*y<=500:
                return 'UNSUPPORTED','Forward task requires destination on task x-axis (0.05m tolerance), x in (0,500]'
        return None

    async def execute(self,handle):
        with self.lock:
            self.task_handle=handle;self.finished=Future();self.outcome=None;self.stopped=False
            self.pending=self.behavior=self.result_future=self.cancel_future=None
            self.stop_wall=None;self.retarget=False;self.stable_since=None;self.arrival_since=None
            self.phase='preparing';self.request=copy.deepcopy(handle.request)
            self.target=copy.deepcopy(self.request.target);self.mode=self.request.orientation_mode
            self.started=self.last_target=self.now_s();self.started_wall=time.monotonic();self.target_revision=1
            error=self.validate_target(self.target,self.mode,self.task_yaw,self.task_mode)
            for name in ('max_speed','position_tolerance','timeout','target_timeout'):
                value=getattr(self.request,name)
                if getattr(self.request,'use_'+name) and (not math.isfinite(value) or value<=0):
                    error=('INVALID_GOAL',name+' must be positive and finite')
            if self.request.arrival_behavior not in (self.request.COMPLETE,self.request.HOLD):
                error=('INVALID_GOAL','Unknown arrival behavior')
            if self.request.arrival_behavior==self.request.HOLD and not self.request.use_target_timeout:
                error=('INVALID_GOAL','HOLD requires target timeout')
            self.task_speed=self.request.max_speed if self.request.use_max_speed else self.speed
            if self.task_speed>10:
                error=('UNSUPPORTED','Maximum supported requested speed is 10 m/s')
            self.task_tolerance=self.request.position_tolerance if self.request.use_position_tolerance else self.tolerance
            self.timeout=self.request.timeout if self.request.use_timeout else 120.
            if error:
                self.complete(False,*error,stopped=True)
            elif not self.fresh() or not self.ready or time.monotonic()-self.ready_wall>.5 or not self.client.server_is_ready():
                self.complete(False,'NOT_READY','Fresh sensors, calibration and Behavior are required',stopped=True)
            else:
                q=self.pose.pose.orientation
                self.initial_yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                self.start_execution()
            finished=self.finished
        try:
            return await finished
        finally:
            with self.lock:
                self.motion.release(self.stopped)
                self.task_handle=None;self.reserved=False;self.phase='idle'

    def start_execution(self):
        goal=FollowReference.Goal()
        goal.target_pose.header.frame_id='earth';goal.target_pose.header.stamp=self.get_clock().now().to_msg()
        goal.target_pose.point=copy.deepcopy(self.target.pose.position)
        goal.yaw.mode=YawMode.YAW_FROM_TOPIC if self.mode==self.request.UNCONSTRAINED else YawMode.FIXED_YAW
        q=self.target.pose.orientation
        goal.yaw.angle=math.atan2(2*q.w*q.z,1-2*q.z*q.z) if self.mode==self.request.TARGET_YAW else 0.
        goal.max_speed_x=goal.max_speed_y=goal.max_speed_z=float(self.task_speed)
        self.pending=self.client.send_goal_async(goal);self.phase='starting';self.stable_since=None
        self.execution_started_wall=time.monotonic()

    def update(self,request,response):
        with self.lock:
            response.target_revision=self.target_revision
            if not self.task_handle or self.outcome or self.stop_wall is not None:
                response.code='NOT_ACTIVE';return response
            if bytes(request.goal_id.uuid)!=bytes(self.task_handle.goal_id.uuid):
                response.code='NOT_OWNER';return response
            if request.target_revision<=self.target_revision:
                response.code='STALE_REVISION';return response
            error=self.validate_target(request.target,request.orientation_mode,self.task_yaw,self.task_mode)
            if error:
                response.code,response.reason=error;return response
            self.target=copy.deepcopy(request.target);self.mode=request.orientation_mode
            self.target_revision=request.target_revision;self.last_target=self.now_s()
            self.retarget=True;self.begin_stop()
            response.accepted=True;response.code='ACCEPTED'
            response.reason='Destination accepted; stop gate precedes fresh execution'
            response.target_revision=self.target_revision
            return response

    def begin_stop(self):
        if self.stop_wall is None:
            self.stop_wall=time.monotonic();self.stable_since=None;self.arrival_since=None;self.phase='stopping'
        if self.behavior is not None and self.cancel_future is None and not self.result_future.done():
            self.cancel_future=self.behavior.cancel_goal_async()

    def complete(self,success,code,reason,stopped):
        result=NavigateToPose.Result(success=success,code=code,reason=reason,stop_confirmed=stopped)
        if self.pose:result.final_pose=copy.deepcopy(self.pose)
        self.stopped=stopped
        if self.task_handle.is_cancel_requested:self.task_handle.canceled()
        elif success:self.task_handle.succeed()
        else:self.task_handle.abort()
        self.finished.set_result(result)

    def tick(self):
        with self.lock:
            if self.task_handle is None or self.finished.done():return
            now=self.now_s();wall=time.monotonic()
            if self.pending is not None and self.pending.done():
                self.behavior=self.pending.result();self.pending=None
                if not self.behavior.accepted:
                    self.behavior=None;self.outcome=(False,'EXECUTION_REJECTED','FollowReference rejected goal')
                    self.begin_stop()
                else:
                    self.result_future=self.behavior.get_result_async()
                    if self.stop_wall is None:self.phase='navigating'
                    else:self.begin_stop()
            if self.outcome is None:
                if self.task_handle.is_cancel_requested:self.outcome=(False,'CANCELED','Navigation canceled')
                elif now<self.started or now-self.started>self.timeout or wall-self.started_wall>max(30.,self.timeout*5):
                    self.outcome=(False,'TIMEOUT','Navigation time budget expired or clock reversed')
                elif self.request.use_target_timeout and now-self.last_target>self.request.target_timeout:
                    self.outcome=(False,'TARGET_TIMEOUT','Destination stream expired')
                elif not self.fresh():self.outcome=(False,'STATE_TIMEOUT','Localization stale')
                elif self.result_future is not None and self.result_future.done() and self.stop_wall is None:
                    self.outcome=(False,'EXECUTION_FAILED','FollowReference ended before task completion')
                elif self.phase=='starting' and wall-self.execution_started_wall>5:
                    self.outcome=(False,'EXECUTION_TIMEOUT','FollowReference start acknowledgement timed out')
            distance=math.dist(position(self.pose),position(self.target)) if self.pose else math.inf
            speed=math.sqrt(sum(v*v for v in (self.twist.twist.linear.x,self.twist.twist.linear.y,self.twist.twist.linear.z))) if self.twist else math.inf
            arrived=self.fresh() and distance<=self.task_tolerance and speed<.3
            if self.stop_wall is None and self.outcome is None:
                # Upstream forward flies continuously: finite-goal completion
                # belongs to this task bridge, never to modified MPC references.
                # Entering the position gate requests a stop, not success. The
                # physical stop and final position gates below still decide it.
                # Reserve half the final tolerance for the execution handoff.
                if (self.task_mode=='forward' and self.request.arrival_behavior==self.request.COMPLETE
                        and self.fresh() and distance<=.5*self.task_tolerance):
                    self.outcome=(True,'SUCCEEDED','Destination reached and physical stop confirmed')
                elif arrived:
                    if self.stable_since is None:self.stable_since=now
                    if now-self.stable_since>=2.:
                        if self.request.arrival_behavior==self.request.COMPLETE:self.outcome=(True,'SUCCEEDED','Destination reached')
                        else:self.phase='holding'
                else:self.stable_since=None
            if self.outcome is not None:self.retarget=False;self.begin_stop()
            if self.stop_wall is not None:
                terminal=self.pending is None and (self.behavior is None or self.result_future.done())
                mode_ok=(self.controller is not None and 0<=now-stamp(self.controller.header)<=.3
                         and self.controller.input_control_mode.control_mode==ControlMode.POSITION)
                quiet=wall-self.last_control>.25
                physical_ready=terminal and mode_ok and quiet and self.fresh() and speed<.3
                if physical_ready:
                    if self.stable_since is None:self.stable_since=now
                    needs_arrival=self.outcome is not None and self.outcome[0]
                    if needs_arrival and distance<=self.task_tolerance:
                        if self.arrival_since is None:self.arrival_since=now
                    else:self.arrival_since=None
                    arrival_ready=not needs_arrival or (self.arrival_since is not None and now-self.arrival_since>=2.)
                    if now-self.stable_since>=2. and arrival_ready:
                        if self.retarget:
                            self.pending=self.behavior=self.result_future=self.cancel_future=None
                            self.stop_wall=None;self.retarget=False;self.start_execution()
                        else:
                            success,code,reason=self.outcome
                            self.complete(success,code,reason,stopped=True);return
                else:self.stable_since=self.arrival_since=None
                if self.stop_wall is not None and wall-self.stop_wall>12:
                    if physical_ready and self.stable_since is not None and now-self.stable_since>=2.:
                        self.complete(False,'ARRIVAL_LOST','Physical stop confirmed but destination stability not achieved',stopped=True)
                    else:
                        self.complete(False,'STOP_UNCONFIRMED','Behavior termination, quiet output, position mode and physical stop not all confirmed',stopped=False)
                    return
            feedback=NavigateToPose.Feedback(phase=self.phase,distance_remaining=distance,
                revision=self.target_revision,target_revision=self.target_revision,arrived=arrived)
            if self.pose:feedback.current_pose=copy.deepcopy(self.pose)
            self.task_handle.publish_feedback(feedback)


def main():
    rclpy.init();node=Navigation();executor=MultiThreadedExecutor(num_threads=3);executor.add_node(node)
    try:executor.spin()
    finally:executor.shutdown();node.destroy_node();rclpy.try_shutdown()
