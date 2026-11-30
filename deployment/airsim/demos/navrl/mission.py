"""Workstation task: actual System + NavigateToPose; score actual measured state."""
import json
import math
import os
from pathlib import Path
import threading
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped,TwistStamped
from as2_msgs.msg import PlatformInfo,ControllerInfo,ControlMode
from std_msgs.msg import String
from uav_follow_reference_velocity.msg import GuardedReference
from uav_system_python_api.client import SystemClient
from uav_planner_interfaces.action import NavigateToPose
from map_manager.srv import RayCastStamped
from onboard_detector.srv import GetDynamicObstaclesStamped

out=Path('/evidence');rclpy.init();node=rclpy.create_node('navrl_mission',namespace='drone0')
node.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=True)])
executor=MultiThreadedExecutor(num_threads=2);executor.add_node(node)
stage='startup';counts={'accepted_references':0,'guarded_references':0,'policy':0,'direct':0,'arrival':0,'max_reference_speed':0.}
navigation_origin=None;bounds_violation=None;course=json.loads(os.environ.get('NAVRL_COURSE','null'))
state={'pose':None,'twist':None,'platform':None,'mode':None};samples=[]
stream=(out/'state.jsonl').open('w',buffering=1)
def pose(msg):
    global bounds_violation
    state['pose']=msg;p=msg.pose.position
    if stage=='navigation' and course and navigation_origin is not None:
        delta=[v-o for v,o in zip([p.x,p.y,p.z],navigation_origin)]
        if any(v<lo or v>hi for v,lo,hi in zip(delta,course['bounds_relative_min_m'],course['bounds_relative_max_m'])):
            bounds_violation=bounds_violation or dict(stamp=[msg.header.stamp.sec,msg.header.stamp.nanosec],relative_position=delta)
    record=dict(wall=time.monotonic(),stamp=[msg.header.stamp.sec,msg.header.stamp.nanosec],position=[p.x,p.y,p.z],orientation=[msg.pose.orientation.x,msg.pose.orientation.y,msg.pose.orientation.z,msg.pose.orientation.w])
    samples.append(record);stream.write(json.dumps(record)+'\n')
node.create_subscription(PoseStamped,'self_localization/pose',pose,qos_profile_sensor_data)
tracking_stream=(out/'velocity-tracking.jsonl').open('w',buffering=1)
def track(kind,msg):
    v=msg.twist.linear
    tracking_stream.write(json.dumps(dict(kind=kind,stage=stage,wall=time.monotonic(),
        stamp=[msg.header.stamp.sec,msg.header.stamp.nanosec],frame=msg.header.frame_id,
        velocity=[v.x,v.y,v.z]))+'\n')
def measured_twist(msg):
    state['twist']=msg
    track('measured',msg)
node.create_subscription(TwistStamped,'self_localization/twist',measured_twist,qos_profile_sensor_data)
node.create_subscription(PlatformInfo,'platform/info',lambda m:state.update(platform=m),qos_profile_sensor_data)
node.create_subscription(ControllerInfo,'controller/info',lambda m:state.update(mode=m),10)
def reference(msg):
    track('accepted',msg)
    if stage=='navigation':
        counts['accepted_references']+=1;v=msg.twist.linear
        counts['max_reference_speed']=max(counts['max_reference_speed'],math.hypot(v.x,v.y,v.z))
def guarded(msg):
    if stage=='navigation':counts['guarded_references']+=1
calculation_stream=(out/'calculation.jsonl').open('w',buffering=1)
def calculated(msg):
    record=json.loads(msg.data);counts[record['route']]+=1;calculation_stream.write(msg.data+'\n')
node.create_subscription(TwistStamped,'execution/accepted/motion_reference/twist',reference,qos_profile_sensor_data)
node.create_subscription(GuardedReference,'execution/guarded_reference',guarded,qos_profile_sensor_data)
node.create_subscription(String,'navrl/calculation',calculated,10)
client=SystemClient(node);nav=ActionClient(node,NavigateToPose,'navigate_to_pose')
thread=threading.Thread(target=executor.spin);thread.start()
def until(check,timeout):
    deadline=time.monotonic()+timeout
    while not check():
        if time.monotonic()>deadline:raise TimeoutError('mission wait expired')
        time.sleep(.02)
def result(future,timeout):until(future.done,timeout);return future.result()
def system(future,timeout):
    handle=result(future,5);assert handle.accepted,'System rejected Goal'
    value=result(handle.get_result_async(),timeout).result
    assert value.success,(value.code,value.reason)
    return dict(code=value.code,stopped=value.stop_confirmed,disarmed=value.disarmed)
case=os.environ.get('NAVRL_CASE','normal')
if case not in ['normal','cancel','input-loss','policy-forward','policy-approach','playground']:raise ValueError(case)
navigation_handle=None
summary={'scope':'development AirSim/PX4 case validation; actual sensors/CUDA/Behavior, host model worker','success':False,'case':case}
try:
    until(lambda:client.ready and nav.server_is_ready() and state['platform'] and state['pose'],90)
    time.sleep(10)
    rays=node.create_client(RayCastStamped,'occupancy_map/raycast_stamped')
    detector=node.create_client(GetDynamicObstaclesStamped,'onboard_detector/get_dynamic_obstacles_stamped')
    def perception_ready():
        if not rays.service_is_ready() or not detector.service_is_ready():return False
        p=state['pose'].pose.position
        rq=RayCastStamped.Request();rq.position=p;rq.range=4.;rq.hres=10.;rq.vfov_min=-10.;rq.vfov_max=20.;rq.vbeams=4
        dq=GetDynamicObstaclesStamped.Request();dq.current_position=p;dq.range=4.
        return result(rays.call_async(rq),2).success and result(detector.call_async(dq),2).success
    until(perception_ready,20)
    summary['real_perception_ready_before_arming']=True
    stage='takeoff'
    (out/'phase.json').write_text(json.dumps({'phase':'takeoff'}))
    summary['takeoff']=system(client.takeoff(height=2.,speed=.5,timeout=60.),75)
    # A fixed delay does not establish readiness for an authority handoff.
    # Observe a fresh measured hold for longer than authority's .3s dwell.
    hold_start=None;hold_stamp=None;handoff_evidence=[]
    def navigation_handoff_ready():
        global hold_start,hold_stamp
        twist=state['twist'];mode=state['mode'];wall=time.monotonic()
        now=node.get_clock().now().nanoseconds
        def stamp(msg):return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        valid=(twist is not None and mode is not None and
            all(0<=now-stamp(msg)<=200_000_000 for msg in (twist,mode)) and
            mode.input_control_mode.control_mode in (ControlMode.HOVER,ControlMode.POSITION) and
            math.hypot(twist.twist.linear.x,twist.twist.linear.y,twist.twist.linear.z)<=.1)
        if not valid:hold_start=hold_stamp=None;return False
        if hold_start is None:hold_start=wall;hold_stamp=stamp(twist)
        if wall-hold_start>=.6 and stamp(twist)-hold_stamp>=600_000_000:
            handoff_evidence.append(dict(wall_dwell_s=wall-hold_start,source_dwell_ns=stamp(twist)-hold_stamp,mode=mode.input_control_mode.control_mode))
            return True
        return False
    until(navigation_handoff_ready,15)
    summary['navigation_handoff']=handoff_evidence[-1]
    p=state['pose'].pose.position;start=[p.x,p.y,p.z]
    if case in ['policy-forward','policy-approach']:
        q=state['pose'].pose.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        length=8. if case=='policy-forward' else 5.5
        target=[p.x+length*math.cos(yaw),p.y+length*math.sin(yaw),p.z]
        diagnostic_offset=json.loads(os.environ.get('NAVRL_DIAGNOSTIC_GOAL_OFFSET','null'))
        if case=='policy-forward' and diagnostic_offset is not None:
            assert len(diagnostic_offset)==3 and all(math.isfinite(v) for v in diagnostic_offset) and abs(math.hypot(*diagnostic_offset)-8.)<1e-5 and diagnostic_offset[2]==0
            target=[a+b for a,b in zip(start,diagnostic_offset)]
    elif case=='playground' or (case in ['cancel','input-loss'] and course is not None):
        assert course is not None
        target=[v+o for v,o in zip(start,course['goal_offset_enu_m'])]
    else:target=[p.x+3.,p.y,p.z]
    navigation_origin=start
    budget=course['timeout_s'] if course is not None and case in ['playground','cancel','input-loss'] else 45.
    goal=NavigateToPose.Goal();goal.target.header.frame_id='earth'
    goal.target.pose.position.x,goal.target.pose.position.y,goal.target.pose.position.z=target
    if course is not None:goal.use_max_speed=True;goal.max_speed=float(course['speed_limit_m_s'])
    goal.orientation_mode=goal.UNCONSTRAINED;goal.arrival_behavior=goal.COMPLETE
    goal.use_timeout=True;goal.timeout=float(budget);goal.use_position_tolerance=True;goal.position_tolerance=.6
    stage='navigation'
    (out/'phase.json').write_text(json.dumps({'phase':'navigation'}))
    handle=result(nav.send_goal_async(goal),5);navigation_handle=handle;assert handle.accepted,'navigation rejected'
    navigation_result=handle.get_result_async()
    if case in ['cancel','input-loss']:
        fault_hold_wall=None;fault_hold_stamp=None;fault_evidence=[]
        def fault_motion_ready():
            global fault_hold_wall,fault_hold_stamp
            twist=state['twist'];now=node.get_clock().now().nanoseconds;wall=time.monotonic()
            stamp=0 if twist is None else twist.header.stamp.sec*10**9+twist.header.stamp.nanosec
            speed=0. if twist is None else math.hypot(twist.twist.linear.x,twist.twist.linear.y,twist.twist.linear.z)
            threshold=.9*float(course['speed_limit_m_s']) if course is not None else .45
            displacement=math.dist(start,[state['pose'].pose.position.x,state['pose'].pose.position.y,state['pose'].pose.position.z])
            valid=(twist is not None and 0<=now-stamp<=200_000_000 and counts['accepted_references']>=3 and
                   speed>=threshold and displacement>=(3. if course is not None else .25))
            if not valid:fault_hold_wall=fault_hold_stamp=None;return False
            if fault_hold_wall is None:fault_hold_wall=wall;fault_hold_stamp=stamp
            if wall-fault_hold_wall>=.5 and stamp-fault_hold_stamp>=500_000_000:
                fault_evidence.append(dict(speed_m_s=speed,threshold_m_s=threshold,source_ns=stamp,
                    wall_dwell_s=wall-fault_hold_wall,source_dwell_ns=stamp-fault_hold_stamp,displacement_m=displacement))
                return True
            return False
        until(lambda:navigation_result.done() or fault_motion_ready(),20)
        assert not navigation_result.done(),'task ended before fault/cancel injection'
        summary['fault_trigger']=fault_evidence[-1]
        (out/'fault-trigger.json').write_text(json.dumps(summary['fault_trigger'],indent=2)+'\n')
        if case=='cancel':result(handle.cancel_goal_async(),3)
        else:(out/'fault-request').write_text('pause owned vehicle sensor adapter after sustained measured-speed motion\n')
    if case=='playground':
        until(lambda:navigation_result.done() or bounds_violation is not None,budget+15)
        if bounds_violation is not None:result(handle.cancel_goal_async(),3)
    answer=result(navigation_result,budget+15).result
    summary['bounds_violation']=bounds_violation
    summary['navigation']=dict(success=answer.success,code=answer.code,reason=answer.reason,stopped=answer.stop_confirmed)
    summary['start']=start;summary['target']=target
    p=answer.final_pose.pose.position;summary['final']=[p.x,p.y,p.z]
    summary['position_error']=math.dist(summary['final'],target)
    assert bounds_violation is None,('course bounds violation',bounds_violation)
    assert answer.stop_confirmed,(answer.code,answer.reason)
    if case in ['normal','policy-forward','policy-approach','playground']:
        assert answer.success and summary['position_error']<=.6,(answer.code,answer.reason,summary['position_error'])
        assert math.dist(start,summary['final'])>=(7.4 if case=='policy-forward' else 4.9 if case=='policy-approach' else course['distance_m']-.6 if case=='playground' else 2.4),'no actual navigation displacement'
        if case in ['policy-forward','policy-approach','playground']:assert counts['policy']>0,'no actual policy output consumed'
    elif case=='cancel':assert not answer.success and answer.code=='CANCELED',(answer.code,answer.reason)
    else:assert not answer.success and answer.code=='EXECUTION_FAILED',(answer.code,answer.reason)
    assert counts['accepted_references']>0 and counts['guarded_references']>0,'no actual downstream reference consumption'
    assert counts['max_reference_speed']<=(course['speed_limit_m_s'] if course else .5)+1e-6,counts
    summary['success']=True
except Exception as error:
    summary['error']=str(error)
finally:
    try:
        if navigation_handle and navigation_handle.accepted:
            result(navigation_handle.cancel_goal_async(),3)
            stopped=result(navigation_handle.get_result_async(),12).result
            if not stopped.stop_confirmed:raise RuntimeError('navigation recovery stop unconfirmed')
        stage='land'
        (out/'phase.json').write_text(json.dumps({'phase':'land'}))
        if state['platform'] and state['platform'].armed:summary['land']=system(client.land(speed=.4,timeout=90.),105)
        summary['disarmed']=bool(state['platform'] and not state['platform'].armed)
        summary['success']=summary['success'] and summary['disarmed']
    except Exception as error:summary['recovery_error']=str(error);summary['success']=False
    summary['consumption']=counts
    (out/'result.json').write_text(json.dumps(summary,indent=2)+'\n')
    executor.shutdown();thread.join(timeout=3);stream.close();calculation_stream.close();node.destroy_node();rclpy.try_shutdown()
print(json.dumps(summary,indent=2))
raise SystemExit(0 if summary['success'] else 1)
