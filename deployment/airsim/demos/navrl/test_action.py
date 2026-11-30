"""Actual public Action/AS2/authority against explicit kinematic and service fixtures."""
from pathlib import Path
# Reuse the maintained isolation fixture setup, never its motion test body.
source=Path('/opt/navrl_app/authority_fixture.py').read_text()
exec(compile(source[:source.index('proc=None;handle=None')],str(Path('/opt/navrl_app/authority_fixture.py')),'exec'))
import importlib.machinery
import types
from geometry_msgs.msg import Point
from map_manager.srv import RayCastStamped
from onboard_detector.srv import GetDynamicObstaclesStamped
from navigation_runner.srv import GetSafeActionChecked
from uav_inference_interfaces.srv import InferNavrl
from std_msgs.msg import String
from uav_planner_interfaces.action import NavigateToPose
from uav_planner_interfaces.srv import UpdateNavigationTarget
loader=importlib.machinery.SourceFileLoader('navrl_navigation',str(Path(get_package_prefix('uav_navrl_tool'))/'lib/uav_navrl_tool/navrl_navigation'))
module=types.ModuleType(loader.name);loader.exec_module(module)
navigation=module.Navigation(namespace='drone0',parameter_overrides=[Parameter('output_enabled',value=True),Parameter('timing_diagnostics',value=True)])
# Match the production Navigation executor; fixture controller/authority retain
# their independent multi-threaded executor for explicit delayed-service cases.
from rclpy.executors import SingleThreadedExecutor
navigation_executor=SingleThreadedExecutor();navigation_executor.add_node(navigation)
navigation_thread=threading.Thread(target=navigation_executor.spin);navigation_thread.start()
position=[0.,0.,1.];state['position']=position
def measured():
    # Kinematic response only; not an AS2/PX4 controller or flight acceptance.
    if accepted and state['mode'].control_mode==ControlMode.SPEED:
        velocity=accepted[-1].twist.linear
        for i,value in enumerate([velocity.x,velocity.y,velocity.z]):position[i]+=value*.01
    message=PoseStamped();message.header.frame_id='earth';message.header.stamp=node.get_clock().now().to_msg()
    message.pose.position.x,message.pose.position.y,message.pose.position.z=position;message.pose.orientation.w=1.
    # The shared fixture publishes the canonical pose and TF from this position.
node.create_timer(.01,measured)
def mapped(req,res):
    remaining=state.get('map_not_ready',0)
    if remaining:
        state['map_not_ready']=remaining-1 if remaining>0 else remaining
        state['map_transients_seen']=state.get('map_transients_seen',0)+1
        res.error_code='NOT_READY_OR_STALE';return res
    res.success=True;res.revision=1
    res.sensor_header.frame_id=res.state_header.frame_id='earth'
    res.sensor_header.stamp=res.state_header.stamp=node.get_clock().now().to_msg()
    for h in range(36):
        a=req.start_angle+math.radians(h*10)
        for v in range(4):
            elevation=math.radians(-10+v*10)
            res.points.extend([req.position.x+4*math.cos(elevation)*math.cos(a),req.position.y+4*math.cos(elevation)*math.sin(a),req.position.z+4*math.sin(elevation)])
    if state.get('force_policy'):
        for i,v in enumerate([req.position.x+3.,req.position.y,req.position.z],3):res.points[i]=v
    return res
def detected(req,res):
    res.success=True;res.revision=1;res.sensor_header.frame_id=res.state_header.frame_id='earth'
    res.sensor_header.stamp=res.state_header.stamp=(req.observation_stamp if req.observation_stamp.sec or req.observation_stamp.nanosec else node.get_clock().now().to_msg());return res
def checked(req,res):
    if state.pop('delay_safety_once',False) or state.get('delay_safety_always'):time.sleep(.025)
    res.success=True;v=req.rl_velocity;n=math.hypot(v.x,v.y,v.z);scale=min(1.,req.max_velocity/max(n,1e-9))
    res.safe_action.x=v.x*scale;res.safe_action.y=v.y*scale;res.safe_action.z=v.z*scale;return res
def inference(req,res):
    # Explicit synthetic model response, not GPU/model validation. ROS generated
    # float32 arrays exercise the real diagnostic serialization boundary.
    res.success=True;res.request_id=req.request_id;res.device='cuda'
    res.model_version='sha256:51fa3dbdc6ba89626b5dad3a4638deb53d40aa6f0caa9b289657da4a8e0b60c3:navrl-ppo-mean-v1:3725bcc2e7c1be4ecf1455d922299ae85042603a'
    res.state_header=req.state_header;res.lidar_header=req.lidar_header;res.obstacles_header=req.obstacles_header
    res.velocity_world=[.5,0.,0.];res.normalized_action=[.75,.5,.5];return res
node.create_service(InferNavrl,'/drone0/inference/navrl/infer',inference,callback_group=ReentrantCallbackGroup())
evidence=[]
node.create_subscription(String,'/drone0/navrl/calculation',lambda m:evidence.append(json.loads(m.data)),10)
node.create_service(RayCastStamped,'/drone0/occupancy_map/raycast_stamped',mapped,callback_group=ReentrantCallbackGroup())
node.create_service(GetDynamicObstaclesStamped,'/drone0/onboard_detector/get_dynamic_obstacles_stamped',detected,callback_group=ReentrantCallbackGroup())
node.create_service(GetSafeActionChecked,'/drone0/safe_action/get_checked_action',checked,callback_group=ReentrantCallbackGroup())
proc=None;handle=None
results=[]
def goal_at(x):
    goal=NavigateToPose.Goal();goal.target.header.frame_id='earth';goal.target.pose.position.x=x;goal.target.pose.position.z=1.
    goal.use_max_speed=True;goal.max_speed=.5;goal.use_position_tolerance=True;goal.position_tolerance=.15
    goal.use_timeout=True;goal.timeout=10.;return goal
try:
    proc=subprocess.Popen(['ros2','run','uav_follow_reference_velocity','follow_reference_velocity_node','--ros-args','-r','__ns:=/drone0',
        '--params-file',str(Path(get_package_prefix('uav_follow_reference_velocity'))/'share/uav_follow_reference_velocity/config/external_velocity.yaml'),
        '-p','external_velocity.output_enabled:=true'],start_new_session=True)
    client=ActionClient(node,NavigateToPose,'/drone0/navigate_to_pose')
    until(lambda:client.server_is_ready() and navigation.follow.server_is_ready() and authority.bootstrap_ready)
    bad=goal_at(1.);bad.orientation_mode=bad.TARGET_ORIENTATION
    handle=result(client.send_goal_async(bad));value=result(handle.get_result_async()).result
    assert value.code=='UNSUPPORTED',value;results.append({'case':'unsupported','code':value.code})
    state['map_not_ready']=1;state['force_policy']=True
    handle=result(client.send_goal_async(goal_at(.8)));assert handle.accepted
    value=result(handle.get_result_async(),12).result
    assert value.success and value.stop_confirmed,(value.code,value.reason)
    assert state.get('map_transients_seen')==1
    assert any(r.get('policy_sample') for r in evidence),'no serialized float32 policy evidence'
    state['force_policy']=False
    results.append({'case':'arrival_after_transient_map_not_ready','code':value.code,'position':list(position)})
    handle=result(client.send_goal_async(goal_at(position[0]+2.)));assert handle.accepted
    until(lambda:state['session'] and state['session'].active and len(accepted)>3)
    # A competing public Goal cannot modify the owned task.
    competing=result(client.send_goal_async(goal_at(2.)));assert not competing.accepted
    result(handle.cancel_goal_async());value=result(handle.get_result_async(),10).result
    assert value.code=='CANCELED' and value.stop_confirmed,(value.code,value.reason)
    results.append({'case':'cancel','code':value.code})
    handle=result(client.send_goal_async(goal_at(position[0]+2.)));assert handle.accepted
    until(lambda:navigation.behavior is not None and navigation.session_id==state['session'].session_id and state['session'].active)
    updater=node.create_client(UpdateNavigationTarget,'/drone0/navigate_to_pose/update_target');until(updater.service_is_ready)
    update=UpdateNavigationTarget.Request();update.goal_id=handle.goal_id;update.target_revision=2
    update.target=goal_at(position[0]+.6).target;update.orientation_mode=NavigateToPose.Goal.UNCONSTRAINED
    reply=result(updater.call_async(update));assert reply.accepted,(reply.code,reply.reason)
    value=result(handle.get_result_async(),12).result
    assert value.success and value.stop_confirmed,(value.code,value.reason)
    results.append({'case':'target_update_stop_restart','code':value.code})
    state['map_not_ready']=-1
    handle=result(client.send_goal_async(goal_at(position[0]+1.)));assert handle.accepted
    value=result(handle.get_result_async(),10).result
    assert not value.success and value.code=='EXECUTION_FAILED' and value.stop_confirmed,(value.code,value.reason)
    assert 'perception alignment deadline' in value.reason,value.reason
    state['map_not_ready']=0
    results.append({'case':'persistent_map_not_ready_stops','code':value.code})
    handle=result(client.send_goal_async(goal_at(position[0]+.5)));assert handle.accepted
    value=result(handle.get_result_async(),12).result
    assert value.success and value.stop_confirmed,(value.code,value.reason)
    results.append({'case':'map_ready_recovery','code':value.code})
    handle=result(client.send_goal_async(goal_at(position[0]+1.)));assert handle.accepted
    start_position=position[0]
    until(lambda:position[0]-start_position>=.15,5)
    state['future_feedback_until']=time.monotonic()+.12
    value=result(handle.get_result_async(),12).result
    assert value.success and value.stop_confirmed,(value.code,value.reason)
    results.append({'case':'feedback_precedes_consumer_clock_18ms','code':value.code})
    # One source-valid calculation ages out during a bounded safety RPC. The
    # old calculation must be discarded, with no stale publication; a new actual
    # snapshot may recover while the unchanged Behavior watchdog stays active.
    from dataclasses import replace
    original_snapshot=navigation.snapshot;aged_once=[False]
    async def aging_snapshot(*args):
        snapshot=await original_snapshot(*args)
        if not aged_once[0]:
            aged_once[0]=True;state['delay_safety_once']=True
            stamp=navigation.get_clock().now().nanoseconds-190_000_000
            return replace(snapshot,state_ns=stamp,lidar_ns=stamp,obstacles_ns=stamp)
        return snapshot
    navigation.snapshot=aging_snapshot
    handle=result(client.send_goal_async(goal_at(position[0]+.5)));assert handle.accepted
    value=result(handle.get_result_async(),12).result
    navigation.snapshot=original_snapshot
    assert value.success and value.stop_confirmed,(value.code,value.reason)
    assert aged_once[0]
    results.append({'case':'one_calculation_source_expiry_recovers','code':value.code})
    async def always_aging_snapshot(*args):
        snapshot=await original_snapshot(*args)
        stamp=navigation.get_clock().now().nanoseconds-190_000_000
        return replace(snapshot,state_ns=stamp,lidar_ns=stamp,obstacles_ns=stamp)
    navigation.snapshot=always_aging_snapshot;state['delay_safety_always']=True
    handle=result(client.send_goal_async(goal_at(position[0]+1.)));assert handle.accepted
    value=result(handle.get_result_async(),10).result
    navigation.snapshot=original_snapshot;state['delay_safety_always']=False
    assert not value.success and value.code=='EXECUTION_FAILED' and value.stop_confirmed,(value.code,value.reason)
    assert navigation.cycle.sequence==0,'expired calculation was published'
    assert 'Behavior' in value.reason,(value.code,value.reason)
    results.append({'case':'persistent_calculation_expiry_behavior_stops','code':value.code,'reason':value.reason})

    print(json.dumps({'scope':'actual Action/AS2/authority; kinematic state and service fixtures, no GPU/flight','cases':results},indent=2))
finally:
    if handle and handle.accepted:
        try:result(handle.cancel_goal_async(),1)
        except Exception:pass
    if proc:
        os.killpg(proc.pid,signal.SIGTERM)
        try:proc.wait(timeout=5)
        except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
    navigation_executor.shutdown();navigation_thread.join(timeout=3);navigation.destroy_node()
    executor.shutdown();thread.join(timeout=3);authority.destroy_node();node.destroy_node();rclpy.shutdown();journal.cleanup()
