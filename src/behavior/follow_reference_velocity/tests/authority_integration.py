"""Real authority + AS2 plugin + DDS; controller/localization are explicit fixtures."""
import copy
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import tempfile
import time
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from as2_msgs.action import FollowReference
from as2_msgs.msg import ControllerInfo,ControlMode,PlatformInfo,PlatformStatus,YawMode
from as2_msgs.srv import SetControlMode
from geometry_msgs.msg import PoseStamped,TwistStamped,TransformStamped
from tf2_ros import TransformBroadcaster
from uav_follow_reference_velocity.msg import VelocityFrame,VelocitySession,GuardedReference
from uav_follow_reference_velocity.srv import ExecutionLease
sys.path.insert(0,str(Path(get_package_prefix('uav_follow_reference_velocity'))/'lib/uav_follow_reference_velocity'))
from execution_authority import ExecutionAuthority
from uav_motion_resource.lease import MotionLease

probe_limit=float(os.environ.get('AUTHORITY_PROBE_MAX_SPEED','1.0'))
probe_speed=float(os.environ.get('AUTHORITY_PROBE_SPEED','.2'))
rclpy.init()
node=rclpy.create_node('authority_probe')
owner='/drone0/FollowReferenceBehavior';other='/drone0/other_velocity'
journal=tempfile.TemporaryDirectory()
shared_motion=MotionLease('/drone0',journal.name)
authority=ExecutionAuthority(namespace='drone0',parameter_overrides=[
    Parameter('max_speed',value=probe_limit),
    Parameter('motion_lock_dir',value=journal.name),
    Parameter('output_enabled',value=True),Parameter('native_system_enabled',value=True),Parameter('allowed_owners',value=[owner,other])])
executor=MultiThreadedExecutor(num_threads=5)
executor.add_node(node);executor.add_node(authority)
state=dict(mode=ControlMode(),speed=0.,publish=False,session=None,sequence=0,delay_mode=0.,mode_calls=0)
state['mode'].control_mode=ControlMode.HOVER;state['mode'].yaw_mode=ControlMode.NONE
accepted=[];raw=[];sessions=[];sent_stamps=set()
canonical_pose_pub=node.create_publisher(PoseStamped,'/drone0/self_localization/pose',qos_profile_sensor_data)
platform_pub=node.create_publisher(PlatformInfo,'/drone0/platform/info',10)
mode_pub=node.create_publisher(ControllerInfo,'/drone0/controller/info',10)
twist_pub=node.create_publisher(TwistStamped,'/drone0/self_localization/twist',qos_profile_sensor_data)
frame_pub=node.create_publisher(VelocityFrame,'/drone0/external_velocity/control',qos_profile_sensor_data)
guarded_pub=node.create_publisher(GuardedReference,'/drone0/execution/guarded_reference',qos_profile_sensor_data)
unmanaged_pub=node.create_publisher(TwistStamped,'/drone0/motion_reference/twist',qos_profile_sensor_data)
node.create_subscription(TwistStamped,'/drone0/execution/accepted/motion_reference/twist',accepted.append,qos_profile_sensor_data)
node.create_subscription(GuardedReference,'/drone0/execution/guarded_reference',raw.append,qos_profile_sensor_data)
from rclpy.qos import QoSProfile,DurabilityPolicy
node.create_subscription(VelocitySession,'/drone0/external_velocity/session',
    lambda m:(sessions.append(m),state.update(session=m)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
broadcaster=TransformBroadcaster(node)
def set_mode(req,res):
    state['mode_calls']+=1
    if state['delay_mode']:time.sleep(state['delay_mode'])
    state['mode']=req.control_mode;res.success=True;return res
node.create_service(SetControlMode,'/drone0/execution/controller/set_control_mode',set_mode,
                    callback_group=ReentrantCallbackGroup())
def tick():
    stamp=node.get_clock().now().to_msg()
    if time.monotonic()<state.get('future_feedback_until',0.):
        value=node.get_clock().now().nanoseconds+18_000_000
        stamp=type(stamp)(sec=value//10**9,nanosec=value%10**9)
    platform=PlatformInfo();platform.header.stamp=stamp
    platform.connected=platform.armed=platform.offboard=True;platform.status.state=PlatformStatus.FLYING
    platform_pub.publish(platform)
    info=ControllerInfo();info.header.stamp=stamp;info.input_control_mode=state['mode'];mode_pub.publish(info)
    velocity=TwistStamped();velocity.header.stamp=stamp;velocity.header.frame_id='earth'
    velocity.twist.linear.x=state['speed'];twist_pub.publish(velocity)
    tf=TransformStamped();tf.header.stamp=stamp;tf.header.frame_id='earth';tf.child_frame_id='drone0/base_link'
    tf.transform.rotation.w=1.
    position=state.get('position',[0.,0.,0.])
    tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z=position
    broadcaster.sendTransform(tf)
    measured_pose=PoseStamped();measured_pose.header.stamp=stamp;measured_pose.header.frame_id='earth'
    measured_pose.pose.position.x,measured_pose.pose.position.y,measured_pose.pose.position.z=position
    measured_pose.pose.orientation.w=1.;canonical_pose_pub.publish(measured_pose)
    session=state['session']
    if state['publish'] and session and session.active:
        frame=VelocityFrame();frame.header.stamp=stamp;frame.header.frame_id='earth'
        frame.observation_stamp=stamp;frame.session_id=session.session_id;frame.lease_token=session.lease_token
        frame.revision=session.revision;state['sequence']+=1;frame.sequence=state['sequence']
        frame.velocity.x=probe_speed;frame.velocity.y=-.1;frame.velocity.z=.05;frame.safety_valid=True
        sent_stamps.add((stamp.sec,stamp.nanosec));frame_pub.publish(frame)
node.create_timer(.01,tick)
thread=threading.Thread(target=executor.spin);thread.start()
def until(predicate,timeout=6):
    end=time.monotonic()+timeout
    while time.monotonic()<end and not predicate():time.sleep(.005)
    if not predicate():
        current=state['session']
        print(json.dumps(dict(debug='timeout',session_reason=current.reason if current else None,
            session_phase=current.phase if current else None,raw=len(raw),accepted=len(accepted),
            active={k:v for k,v in (authority.active or {}).items() if isinstance(v,(str,int,float,bool))},
            shared_owner=authority.motion.owner(),mode=state['mode'].control_mode)),flush=True)
        raise AssertionError('condition timed out')
def result(future,timeout=6):until(future.done,timeout);return future.result()
def authority_idle():
    # Observe the committed transition, not active=None half-way through fsync/unlock.
    with authority.lock:return authority.active is None and authority.pending_mode is None
def lease(operation,who,session,token=''):
    req=ExecutionLease.Request();req.operation=operation;req.owner=who;req.session_id=session;req.token=token
    response=result(lease_client.call_async(req))
    if not response.success:print('LEASE_DIAGNOSTIC '+json.dumps(dict(lease_denied=response.message,operation=operation,owner=who,session=session)),flush=True)
    return response
def acquire_ready(who,session):
    # Stopped/journal-free is historical evidence, not a reservation of current health.
    # Retry ONLY the documented transient readiness refusal, without relaxing the gate.
    deadline=time.monotonic()+2.
    while True:
        answer=lease(ExecutionLease.Request.ACQUIRE,who,session)
        if answer.success:return answer
        assert answer.message=='BUSY_OR_NOT_STOPPED',answer.message
        assert time.monotonic()<deadline,'handoff did not become ready within 2 seconds'
        time.sleep(.02)

def goal():
    g=FollowReference.Goal();g.target_pose.header.frame_id='earth';g.target_pose.point.x=3.
    g.yaw.mode=YawMode.FIXED_YAW;g.yaw.angle=.4
    g.max_speed_x=g.max_speed_y=g.max_speed_z=probe_limit;return g
proc=None;handle=None
try:
    proc=subprocess.Popen(['ros2','run','uav_follow_reference_velocity','follow_reference_velocity_node',
        '--ros-args','-r','__ns:=/drone0','--params-file','/source/config/external_velocity.yaml',
        '-p','external_velocity.output_enabled:=true','-p','external_velocity.max_speed:='+str(probe_limit),
        *[x for axis in 'xyz' for x in ['-p','follow_reference_max_speed_'+axis+':='+str(probe_limit)]]],start_new_session=True)
    client=ActionClient(node,FollowReference,'/drone0/FollowReferenceBehavior')
    lease_client=node.create_client(ExecutionLease,'/drone0/execution/lease')
    until(lambda:client.server_is_ready() and lease_client.service_is_ready() and authority.bootstrap_ready)
    assert shared_motion.acquire('system.takeoff')
    denied=result(client.send_goal_async(goal()));assert not denied.accepted
    native_mode=node.create_client(SetControlMode,'/drone0/execution/system/controller/set_control_mode')
    until(native_mode.service_is_ready)
    mode_request=SetControlMode.Request();mode_request.control_mode.control_mode=ControlMode.SPEED
    mode_request.control_mode.yaw_mode=ControlMode.YAW_ANGLE
    assert result(native_mode.call_async(mode_request)).success,'held System journal did not permit native mode'
    native_pub=node.create_publisher(TwistStamped,'/drone0/execution/system/motion_reference/twist',qos_profile_sensor_data)
    time.sleep(.05)
    native=TwistStamped();native.header.frame_id='earth';native.header.stamp=node.get_clock().now().to_msg()
    native.twist.linear.x=.33;native_pub.publish(native)
    until(lambda:any(abs(m.twist.linear.x-.33)<1e-6 for m in accepted))
    shared_motion.release(True)
    assert not result(native_mode.call_async(mode_request)).success,'unowned System mode admitted'
    # Restore a measured hold before Navigation can request the common resource.
    state['mode'].control_mode=ControlMode.HOVER;state['mode'].yaw_mode=ControlMode.NONE
    until(lambda:authority.bootstrap_ready);accepted.clear()
    handle=result(client.send_goal_async(goal()));assert handle.accepted
    state['publish']=True;until(lambda:len(accepted)>=3)
    assert all((m.header.stamp.sec,m.header.stamp.nanosec) in sent_stamps for m in accepted)
    assert all(abs(m.twist.linear.x-probe_speed)<1e-6 for m in accepted)
    assert not shared_motion.acquire('system.land'), 'shared System motion journal was bypassed'
    native.header.stamp=node.get_clock().now().to_msg();native_pub.publish(native);time.sleep(.03)
    assert not any(abs(m.twist.linear.x-.33)<1e-6 for m in accepted),'System reference bypassed active Nav token'
    assert not lease(ExecutionLease.Request.ACQUIRE,other,'competing').success
    assert not lease(ExecutionLease.Request.ACQUIRE,'/unregistered','bad').success
    old_token=state['session'].lease_token
    forged=copy.deepcopy(raw[-1]);forged.token='wrong_token';forged.sequence+=10000
    forged.twist.twist.linear.x=.9
    forged.pose.header.stamp=forged.twist.header.stamp=node.get_clock().now().to_msg()
    guarded_pub.publish(forged)
    unmanaged=TwistStamped();unmanaged.header.stamp=node.get_clock().now().to_msg();unmanaged.twist.linear.x=.9
    unmanaged_pub.publish(unmanaged);time.sleep(.05)
    assert not any(abs(m.twist.linear.x-.9)<1e-6 for m in accepted)
    state['speed']=.3
    result(handle.cancel_goal_async())
    until(lambda:state['session'] and not state['session'].active)
    assert not lease(ExecutionLease.Request.ACQUIRE,other,'before-stop').success
    state['speed']=0.
    until(lambda:state['session'].stopped and not state['session'].lease_token)
    assert shared_motion.acquire('system.land'), 'confirmed stop did not free shared journal'
    shared_motion.release(True)
    old_raw=copy.deepcopy(raw[-1])
    second=acquire_ready(other,'second')
    before=state['mode_calls']
    old_proxy=node.create_client(SetControlMode,'/drone0/execution/'+old_token+'/controller/set_control_mode')
    assert old_proxy.wait_for_service(timeout_sec=1)
    req=SetControlMode.Request();req.control_mode.control_mode=ControlMode.SPEED;req.control_mode.yaw_mode=ControlMode.YAW_ANGLE
    assert not result(old_proxy.call_async(req)).success
    assert state['mode_calls']==before,'old token mode request reached controller'
    old_raw.sequence+=10000;old_raw.pose.header.stamp=old_raw.twist.header.stamp=node.get_clock().now().to_msg()
    old_raw.twist.twist.linear.x=.9;guarded_pub.publish(old_raw);time.sleep(.03)
    assert not any(abs(m.twist.linear.x-.9)<1e-6 for m in accepted)
    # Delayed real controller reply remains fenced after caller asks to release.
    proxy=node.create_client(SetControlMode,'/drone0/execution/'+second.token+'/controller/set_control_mode')
    assert proxy.wait_for_service(timeout_sec=1)
    state['delay_mode']=.3;state['speed']=.3
    pending=proxy.call_async(req)
    until(lambda:authority.pending_mode is not None)
    assert not lease(ExecutionLease.Request.RELEASE,other,'second',second.token).success
    assert not lease(ExecutionLease.Request.ACQUIRE,owner,'while-pending').success
    assert not result(pending).success,'stopping lease accepted late SPEED completion'
    state['delay_mode']=0.;state['speed']=0.
    until(lambda:state['mode'].control_mode==ControlMode.HOVER)
    until(authority_idle,timeout=5)
    assert lease(ExecutionLease.Request.RELEASE,other,'second',second.token).success
    # An unacknowledged producer grant expires and is reclaimed only after stop proof.
    abandoned=acquire_ready(other,'abandoned')
    until(authority_idle,timeout=5)
    assert shared_motion.acquire('navigation.navrl.previous-crash')
    shared_motion.release(False)
    assert not lease(ExecutionLease.Request.ACQUIRE,other,'blocked-record').success
    print(json.dumps(dict(shared_system_journal_exclusion=True,shared_journal_handoff=True,sticky_record_blocks_reacquisition=True,scope='real AS2 plugin + real authority/reference fence + DDS; controller/state fixtures, no flight',
        configured_limit=probe_limit,command_speed_x=probe_speed,accepted_speed_samples=len(accepted),source_stamp_preserved=True,competing_owner_denied=True,
        unregistered_owner_denied=True,wrong_token_reference_blocked=True,unmanaged_topic_not_connected=True,
        stopped_before_handoff=True,old_token_mode_blocked=True,old_token_reference_blocked=True,
        delayed_mode_completion_fenced=True,abandoned_grant_reclaimed=True),indent=2))
finally:
    if proc is not None:
        if handle is not None and handle.accepted:
            try:result(handle.cancel_goal_async(),timeout=1)
            except AssertionError:pass
        os.killpg(proc.pid,signal.SIGINT)
        try:proc.wait(timeout=5)
        except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
    executor.shutdown();thread.join(timeout=5)
    authority.destroy_node();node.destroy_node();rclpy.shutdown();journal.cleanup()
