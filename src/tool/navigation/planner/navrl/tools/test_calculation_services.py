#!/usr/bin/env python3
"""Real DDS bindings against explicit fault fixtures; no GPU or motion."""
import copy
import json
from pathlib import Path
import sys
import threading
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from navigation_runner.srv import GetSafeActionChecked
from uav_inference_interfaces.srv import InferNavrl
sys.path.insert(0,str(Path(get_package_share_directory('navigation_runner'))/'python'))
from navrl_cycle import Snapshot,Rejected
from navrl_services import CalculationServices
from navrl_observation import encode

rclpy.init()
node=rclpy.create_node('calculation_binding_fault_probe',namespace='calculation_test')
executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
scale=float(__import__('os').environ.get('NAVRL_ACTION_LIMIT_MPS','1.0'))
services=CalculationServices(node,timeout=.05,action_limit=scale)
mode='valid'
group=ReentrantCallbackGroup()
def infer(request,response):
    captured=mode
    if captured=='late':time.sleep(.15)
    response.success=True;response.request_id=request.request_id;response.device='cuda'
    response.model_version='sha256:51fa3dbdc6ba89626b5dad3a4638deb53d40aa6f0caa9b289657da4a8e0b60c3:navrl-ppo-mean-v1:3725bcc2e7c1be4ecf1455d922299ae85042603a'
    if scale!=1.:response.model_version+=':action-limit-'+str(scale)
    if captured=='wrong_scale':response.model_version=response.model_version.split(':action-limit-')[0]+':action-limit-'+str(1. if scale!=1. else 2.)
    for name in ['state_header','lidar_header','obstacles_header']:setattr(response,name,copy.deepcopy(getattr(request,name)))
    response.velocity_world=[.2,0.,0.]
    if captured=='wrong_id':response.request_id='another request'
    if captured=='wrong_model':response.model_version+=':other'
    if captured=='wrong_header':response.lidar_header.stamp.nanosec+=1
    if captured=='cpu':response.device='cpu'
    return response
def safe(request,response):
    assert (request.static_lower.x,request.static_lower.y,request.static_lower.z)==(-6.,-6.,-5.)
    assert (request.static_upper.x,request.static_upper.y,request.static_upper.z)==(6.,6.,7.)
    assert not request.occupied_lower and not request.occupied_upper
    response.success=False;response.error_code='INVALID_OR_INFEASIBLE';return response
node.create_service(InferNavrl,'inference/navrl/infer',infer,callback_group=group)
node.create_service(GetSafeActionChecked,'safe_action/get_checked_action',safe,callback_group=group)
thread=threading.Thread(target=executor.spin);thread.start()
results=[]
def run(coroutine):
    async def contained():
        # A top-level rclpy Task exception is rethrown by the executor. The Tool
        # must consume calculation failures and request Behavior stop itself.
        try:return True,await coroutine
        except Exception as error:return False,error
    task=executor.create_task(contained());event=threading.Event();task.add_done_callback(lambda _:event.set())
    assert event.wait(2),'task never completed'
    success,value=task.result()
    if not success:raise value
    return value
try:
    assert services.inference.wait_for_service(timeout_sec=3) and services.safety.wait_for_service(timeout_sec=3)
    ns=node.get_clock().now().nanoseconds
    rays=tuple((4.,0.,1.) for _ in range(144))
    snapshot=Snapshot('earth',ns,ns,ns,(0.,0.,1.),(0.,0.,0.),rays,(),True,static_bounds=(-6.,-6.,-5.,6.,6.,7.),static_boxes=())
    encoded=encode(snapshot.position,snapshot.velocity,(3,0,1),(1,0,0),rays,(),detector_ready=True)
    assert run(services.infer(snapshot,encoded))==(.20000000298023224,0.,0.)
    for mode in ['wrong_id','wrong_model','wrong_scale','wrong_header','cpu','late']:
        try:run(services.infer(snapshot,encoded))
        except Rejected as error:results.append({'case':mode,'rejected':str(error)})
        else:raise AssertionError(mode+' was accepted')
    # Wait out the late server completion, then prove it cannot replace a new result.
    time.sleep(.18);mode='valid'
    assert run(services.infer(snapshot,encoded))[0]>.19
    try:run(services.safe(snapshot,np.array([.2,0,0]),.5))
    except Rejected as error:results.append({'case':'unsafe','rejected':str(error)})
    else:raise AssertionError('unsafe response accepted')
    print(json.dumps({'scope':'actual DDS to injected service fault fixtures; no GPU/motion','valid_before_and_after_late':True,'cases':results},indent=2))
finally:
    executor.shutdown();thread.join(timeout=3);node.destroy_node();rclpy.shutdown()
