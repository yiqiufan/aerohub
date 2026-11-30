"""Check installed native startup and orientation contract with real Humble types."""
import os
import subprocess
import tempfile
from pathlib import Path
from geometry_msgs.msg import PoseStamped
from uav_planner_interfaces.action import NavigateToPose
from uav_avoid_mpc_bridge.navigation import Navigation
from ament_index_python.packages import get_package_prefix

point=PoseStamped();point.header.frame_id='earth';point.pose.orientation.w=1.
assert Navigation.validate_target(point,NavigateToPose.Goal.UNCONSTRAINED) is None
assert Navigation.validate_target(point,NavigateToPose.Goal.TARGET_YAW) is None
assert Navigation.validate_target(point,NavigateToPose.Goal.KEEP_YAW)[0]=='UNSUPPORTED'
point.pose.orientation.z=1.;point.pose.orientation.w=0.
assert Navigation.validate_target(point,NavigateToPose.Goal.TARGET_YAW)[0]=='UNSUPPORTED'
import math
point.pose.orientation.z=math.sin(math.pi/4);point.pose.orientation.w=math.cos(math.pi/4)
assert Navigation.validate_target(point,NavigateToPose.Goal.TARGET_YAW,math.pi/2) is None
assert Navigation.validate_target(point,NavigateToPose.Goal.TARGET_YAW,0.)[0]=='UNSUPPORTED'
point.pose.position.y=60.5
assert Navigation.validate_target(point,NavigateToPose.Goal.UNCONSTRAINED,math.pi/2,'forward') is None
point.pose.position.x=1.
assert Navigation.validate_target(point,NavigateToPose.Goal.UNCONSTRAINED,math.pi/2,'forward')[0]=='UNSUPPORTED'
# Drive the real Bridge tick with real message types. Continuous forward must
# request stop on position entry while still moving, then wait for the unchanged
# physical gates; an overshoot must fail rather than produce success.
import threading,time
from types import SimpleNamespace
from rclpy.task import Future
from geometry_msgs.msg import TwistStamped
from as2_msgs.msg import ControllerInfo,ControlMode

def finite_forward_fixture():
    pose=PoseStamped();pose.header.frame_id='earth';pose.pose.orientation.w=1.
    target=PoseStamped();target.pose.position.y=4.
    pose.pose.position.y=3.5
    twist=TwistStamped();twist.twist.linear.y=.97
    result=Future();finished=Future();cancel_requests=[];completed=[]
    goal=NavigateToPose.Goal();goal.arrival_behavior=goal.COMPLETE
    controller=ControllerInfo();controller.input_control_mode.control_mode=ControlMode.POSITION
    clock=[10.]
    state=SimpleNamespace(lock=threading.RLock(),task_handle=SimpleNamespace(is_cancel_requested=False,publish_feedback=lambda _:None),
        finished=finished,pending=None,behavior=SimpleNamespace(cancel_goal_async=lambda:cancel_requests.append(True) or Future()),
        result_future=result,cancel_future=None,outcome=None,stop_wall=None,retarget=False,stable_since=None,arrival_since=None,
        now_s=lambda:clock[0],started=0.,timeout=180.,started_wall=time.monotonic(),request=goal,last_target=0.,
        fresh=lambda:True,phase='navigating',pose=pose,target=target,twist=twist,task_tolerance=.6,task_mode='forward',
        controller=controller,last_control=time.monotonic(),target_revision=1)
    state.begin_stop=lambda:Navigation.begin_stop(state)
    state.complete=lambda *args,**kwargs:completed.append((*args,kwargs['stopped']))
    Navigation.tick(state)
    assert not cancel_requests and not completed,'outer tolerance must leave handoff margin'
    pose.pose.position.y=3.8
    Navigation.tick(state)
    assert cancel_requests==[True] and not completed,'inner position entry must cancel without reporting completion'
    state.result_future.set_result(None);state.last_control=time.monotonic()-1.
    twist.twist.linear.y=0.;clock[0]=11.;controller.header.stamp.sec=11
    Navigation.tick(state)
    assert not completed,'physical stability must last two seconds'
    return state,clock,completed
state,clock,completed=finite_forward_fixture()
clock[0]=13.1;state.controller.header.stamp.sec=13;Navigation.tick(state)
assert completed and completed[-1][0] and completed[-1][-1],'in-tolerance stable physical stop should complete'
state,clock,completed=finite_forward_fixture()
state.pose.pose.position.y=5.;clock[0]=12.;state.controller.header.stamp.sec=12;Navigation.tick(state)
assert not completed,'transient departure must reset arrival stability, not latch failure'
state.pose.pose.position.y=3.8;clock[0]=13.;state.controller.header.stamp.sec=13;Navigation.tick(state)
clock[0]=15.1;state.controller.header.stamp.sec=15;Navigation.tick(state)
assert completed and completed[-1][0],'recovered in-tolerance stable stop should succeed'
state,clock,completed=finite_forward_fixture()
state.pose.pose.position.y=5.;clock[0]=14.;state.controller.header.stamp.sec=14
state.stop_wall=time.monotonic()-13.;Navigation.tick(state)
assert completed and not completed[-1][0] and completed[-1][1]=='ARRIVAL_LOST' and completed[-1][-1], 'persistent overshoot fails after confirmed physical stop'
state,clock,completed=finite_forward_fixture()
state.outcome=None;state.retarget=True;restarted=[];state.start_execution=lambda:restarted.append(True)
clock[0]=13.1;state.controller.header.stamp.sec=13;Navigation.tick(state)
assert restarted==[True] and not completed,'retarget stop has no completion outcome and must restart safely'

prefix=Path(get_package_prefix('uav_avoid_mpc_native'))
assert str(prefix).startswith('/work/install/'),prefix
model=prefix/'share/uav_avoid_mpc_native/model'
assert (model/'avoid_mpc_model.so').exists()
assert not (model/'avoid_mpc_tilt_model.so').exists(),'stale tilt model in baseline installation'
with tempfile.TemporaryDirectory(prefix='avoid-baseline-') as scratch:
    env=dict(os.environ,ROS_LOG_DIR=scratch,ROS_LOCALHOST_ONLY='1')
    node=subprocess.Popen([str(prefix/'lib/uav_avoid_mpc_native/avoid_mpc_node')],env=env,
                          stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
    try:
        output=node.communicate(timeout=3)[0]
        raise RuntimeError(f'node exited before startup check: {node.returncode}\n{output}')
    except subprocess.TimeoutExpired:
        node.terminate()
        try:output=node.communicate(timeout=5)[0]
        except subprocess.TimeoutExpired:
            node.kill();output=node.communicate()[0];raise RuntimeError('native node failed to stop')
    print(output)
print('PASS installed baseline prefix/model, real ROS message orientation contract, sensorless node startup and shutdown; not flight')
