"""Real AS2 host/plugin and DDS, simulated state/controller/lease authority. No vehicle."""
import json
import math
import os
import signal
import sys
import subprocess
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from as2_msgs.action import FollowReference
from as2_msgs.msg import ControllerInfo,ControlMode,PlatformInfo,PlatformStatus,YawMode
from as2_msgs.srv import SetControlMode
from geometry_msgs.msg import TransformStamped,TwistStamped,PoseStamped
from tf2_ros import TransformBroadcaster
from uav_follow_reference_velocity.msg import VelocityFrame,VelocitySession,LeaseState,GuardedReference
from uav_follow_reference_velocity.srv import ExecutionLease

rclpy.init();node=rclpy.create_node('velocity_interface_probe')
qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
state=dict(mode=ControlMode(),lease=None,session=None,sequence=0,publish=False,
           pose_stream=True,safe=False,wrong_token=False,actual_speed=0.,releases=0,frames=True,heartbeat=True)
sessions=[];twists=[];poses=[];sent_stamps=set()
lease_pub=node.create_publisher(LeaseState,'/drone0/execution/lease_state',qos)
canonical_pose_pub=node.create_publisher(PoseStamped,'/drone0/self_localization/pose',qos_profile_sensor_data)
platform_pub=node.create_publisher(PlatformInfo,'/drone0/platform/info',10)
mode_pub=node.create_publisher(ControllerInfo,'/drone0/controller/info',10)
state_pub=node.create_publisher(TwistStamped,'/drone0/self_localization/twist',qos_profile_sensor_data)
frame_pub=node.create_publisher(VelocityFrame,'/drone0/external_velocity/control',qos_profile_sensor_data)
node.create_subscription(VelocitySession,'/drone0/external_velocity/session',lambda m:(sessions.append(m),state.update(session=m)),qos)
node.create_subscription(GuardedReference,'/drone0/execution/guarded_reference',lambda m:(twists.append(m.twist),poses.append(m.pose)),qos_profile_sensor_data)
proxy_services=[];proxy_publishers=[]
broadcaster=TransformBroadcaster(node)
def set_mode(req,res):state['mode']=req.control_mode;res.success=True;return res
mode_service=node.create_service(SetControlMode,'/drone0/test_controller/set_control_mode',set_mode)
def lease_service(req,res):
    if req.operation==ExecutionLease.Request.ACQUIRE:
        if state['lease'] is not None:res.message='BUSY';return res
        state['lease']=dict(owner=req.owner,session_id=req.session_id,token='fixture_lease_'+str(len(sessions)))
        token=state['lease']['token']
        def proxy(request,response):
            if state['lease'] and state['lease']['token']==token:
                return set_mode(request,response)
            return response
        proxy_services.append(node.create_service(SetControlMode,'/drone0/execution/'+token+'/controller/set_control_mode',proxy))
        proxy_publishers.append(node.create_publisher(ControllerInfo,'/drone0/execution/'+token+'/controller/info',10))
        res.success=True;res.token=token;return res
    if state['lease'] and req.token==state['lease']['token']:
        assert state['mode'].control_mode in [ControlMode.HOVER,ControlMode.POSITION]
        assert state['actual_speed']==0
        state['lease']=None;state['releases']+=1;res.success=True
    return res

def tick():
    stamp=node.get_clock().now().to_msg()
    info=PlatformInfo();info.header.stamp=stamp;info.connected=info.armed=info.offboard=True
    info.status.state=PlatformStatus.FLYING;platform_pub.publish(info)
    ctrl=ControllerInfo();ctrl.header.stamp=stamp;ctrl.input_control_mode=state['mode'];mode_pub.publish(ctrl)
    if proxy_publishers:proxy_publishers[-1].publish(ctrl)
    tf=TransformStamped();tf.header.stamp=stamp;tf.header.frame_id='earth';tf.child_frame_id='drone0/base_link'
    tf.transform.rotation.w=1.;broadcaster.sendTransform(tf)
    measured_pose=PoseStamped();measured_pose.header.stamp=stamp;measured_pose.header.frame_id='earth';measured_pose.pose.orientation.w=1.
    if state['pose_stream']:canonical_pose_pub.publish(measured_pose)
    twist=TwistStamped();twist.header.stamp=stamp;twist.header.frame_id='earth'
    twist.twist.linear.x=state['actual_speed'];state_pub.publish(twist)
    if state['lease'] and state['heartbeat']:
        lease=LeaseState();lease.header.stamp=stamp
        for field,value in state['lease'].items():setattr(lease,field,value)
        lease.speed_allowed=lease.hold_allowed=True;lease_pub.publish(lease)
    session=state['session']
    if state['publish'] and state['frames'] and session and session.active:
        frame=VelocityFrame();frame.header.stamp=stamp;frame.header.frame_id='earth'
        frame.observation_stamp=stamp;frame.session_id=session.session_id
        frame.lease_token='wrong' if state['wrong_token'] else session.lease_token
        frame.revision=session.revision;state['sequence']+=1;frame.sequence=state['sequence']
        frame.velocity.x=.2;frame.velocity.y=-.1;frame.velocity.z=.05
        frame.safety_valid=state['safe'];sent_stamps.add((stamp.sec,stamp.nanosec));frame_pub.publish(frame)
node.create_timer(.01,tick)
def until(predicate,seconds=5):
    end=time.monotonic()+seconds
    while time.monotonic()<end and not predicate():rclpy.spin_once(node,timeout_sec=.01)
    assert predicate(),'condition timed out'
def spin(seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
def goal():
    value=FollowReference.Goal();value.target_pose.header.frame_id='earth';value.target_pose.point.x=3.
    value.yaw.mode=YawMode.FIXED_YAW;value.yaw.angle=.4
    value.max_speed_x=value.max_speed_y=value.max_speed_z=1.;return value
proc=None
try:
    proc=subprocess.Popen(['ros2','run','uav_follow_reference_velocity','follow_reference_velocity_node',
        '--ros-args','-r','__ns:=/drone0','--params-file','/source/config/external_velocity.yaml',
        '-p','external_velocity.output_enabled:='+('false' if '--disabled' in sys.argv else 'true'),
        '-r','motion_reference/twist:=test_reference/twist','-r','motion_reference/pose:=test_reference/pose',
        '-r','controller/set_control_mode:=test_controller/set_control_mode'],start_new_session=True)
    client=ActionClient(node,FollowReference,'/drone0/FollowReferenceBehavior')
    until(lambda:client.server_is_ready());spin(.3)
    future=client.send_goal_async(goal());until(future.done);assert not future.result().accepted
    authority=node.create_service(ExecutionLease,'/drone0/execution/lease',lease_service)
    spin(.2)
    future=client.send_goal_async(goal());until(future.done)
    if '--disabled' in sys.argv:
        assert not future.result().accepted and not twists
        print(json.dumps(dict(scope='real AS2 host, fixtures; no flight',default_disabled_rejects_goal=True)))
        raise SystemExit(0)
    handle=future.result();assert handle.accepted
    until(lambda:state['session'] is not None and state['session'].active)
    state['publish']=True;spin(.2);assert not twists,'unsafe candidate published motion'
    state['safe']=True;state['wrong_token']=True;spin(.1);assert not twists,'wrong token executed'
    state['wrong_token']=False
    until(lambda:len(twists)>2)
    assert all(abs(x.twist.linear.x-.2)<1e-6 and abs(x.twist.linear.y+.1)<1e-6 for x in twists)
    assert all(x.header.frame_id=='earth' for x in twists)
    assert all((x.header.stamp.sec,x.header.stamp.nanosec) in sent_stamps for x in twists), 'source nanosecond stamp changed'
    assert poses and abs(poses[-1].pose.orientation.z-math.sin(.2))<1e-6
    state['actual_speed']=.3
    cancel=handle.cancel_goal_async();until(cancel.done)
    until(lambda:state['session'] is not None and not state['session'].active)
    count=len(twists);spin(.15);assert not state['session'].stopped
    assert state['releases']==0,'lease released while measured velocity nonzero'
    state['actual_speed']=0.
    until(lambda:state['session'].stopped and state['releases']==1)
    spin(.1);assert len(twists)==count,'speed output continued after cancel'
    assert state['lease'] is None
    # New session: an input stream timeout must revoke output and complete stopping.
    sent=client.send_goal_async(goal());until(sent.done);handle2=sent.result();assert handle2.accepted
    baseline=len(twists);until(lambda:len(twists)>baseline+2)
    state['frames']=False
    until(lambda:state['session'] is not None and not state['session'].active)
    until(lambda:state['session'].stopped and state['releases']==2)
    spin(.1);timeout_count=len(twists);spin(.1);assert len(twists)==timeout_count
    # A live TF/velocity cache must not hide a frozen canonical pose stream.
    state['frames']=True
    sent=client.send_goal_async(goal());until(sent.done);pose_handle=sent.result();assert pose_handle.accepted
    baseline=len(twists);until(lambda:len(twists)>baseline+2)
    state['pose_stream']=False
    until(lambda:not state['session'].active)
    spin(.1);assert not state['session'].stopped and state['releases']==2
    state['pose_stream']=True
    until(lambda:state['session'].stopped and not state['session'].lease_token and state['releases']==3)
    old_result=pose_handle.get_result_async();until(old_result.done)
    # Authority loss must not allow further speed or silently free an unconfirmed lease.
    state['frames']=True
    sent=client.send_goal_async(goal());until(sent.done);handle3=sent.result();assert handle3.accepted
    baseline=len(twists);until(lambda:len(twists)>baseline+2)
    state['heartbeat']=False
    until(lambda:not state['session'].active)
    spin(.1);loss_count=len(twists);spin(.15);assert len(twists)==loss_count
    assert state['releases']==3 and state['lease'] is not None
    denied=client.send_goal_async(goal());until(denied.done);assert not denied.result().accepted
    print(json.dumps(dict(scope='real AS2 host/plugin, DDS; fixture controller/state/authority, no flight',
        authority_absent_goal_rejected=True,unsafe_candidate_rejected=True,wrong_token_rejected=True,
        speed_samples=count,cancel_revoked_stream=True,fresh_low_speed_stop_waited=True,source_nanoseconds_preserved=True,lease_released_after_stop=True,stream_timeout_stops=True,
        canonical_pose_freeze_stops_despite_live_tf=True,lease_heartbeat_loss_silences_output=True,new_goal_blocked_after_ownership_loss=True),indent=2))
finally:
    if proc is not None:
        # Best effort Goal teardown before destroying the native Action server.
        # Abrupt destruction with an active goal can obscure a primary test failure.
        if 'handle' in globals() and handle.accepted:
            cleanup=handle.cancel_goal_async()
            end=time.monotonic()+.3
            while not cleanup.done() and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
            spin(.4)
        os.killpg(proc.pid,signal.SIGINT)
        try:proc.wait(timeout=5)
        except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
    node.destroy_node();rclpy.shutdown()
