#!/usr/bin/env python3
"""Real DDS: concurrent exact queries, bounded wait and late-result cleanup."""
import json
from pathlib import Path
import sys
import threading
import time
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from map_manager.srv import RayCastHistory
from onboard_detector.srv import GetDynamicObstaclesStamped
sys.path.insert(0,str(Path(get_package_share_directory('navigation_runner'))/'python'))
from navrl_services import CalculationServices,header
from navrl_cycle import Rejected
rclpy.init();node=rclpy.create_node('completed_pair_dds_fixture',namespace='pair_test')
group=ReentrantCallbackGroup();executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
services=CalculationServices(node,timeout=.15);events=[threading.Event(),threading.Event()];mode=['valid'];rows=[]
def callback(index,request,response):
    events[index].set();assert events[1-index].wait(.3),'requests did not dispatch concurrently'
    if mode[0]=='late' and index==1:time.sleep(.12)
    response.success=True;response.revision=1;response.sensor_header=header(1_000_000_000,'sensor');response.state_header=header(1_000_000_000,'earth')
    return response
node.create_service(RayCastHistory,'map',lambda q,r:callback(0,q,r),callback_group=group)
node.create_service(GetDynamicObstaclesStamped,'detector',lambda q,r:callback(1,q,r),callback_group=group)
a=node.create_client(RayCastHistory,'map',callback_group=group);b=node.create_client(GetDynamicObstaclesStamped,'detector',callback_group=group)
thread=threading.Thread(target=executor.spin);thread.start()
def run(coroutine):
    async def contained():
        try:return True,await coroutine
        except Exception as error:return False,error
    task=executor.create_task(contained());done=threading.Event();task.add_done_callback(lambda _:done.set())
    assert done.wait(2)
    good,value=task.result()
    if not good:raise value
    return value
try:
    assert a.wait_for_service(timeout_sec=3) and b.wait_for_service(timeout_sec=3)
    for kind in ('valid','late','recovery'):
        mode[0]=kind;events[0].clear();events[1].clear();services.measurements=[]
        start=time.monotonic()
        try:
            result=run(services.pair(a,RayCastHistory.Request(),b,GetDynamicObstaclesStamped.Request(),timeout=.05))
            assert kind!='late' and all(r.success for r in result)
            assert len(services.measurements)==2
            assert services.measurements[0]['began_wall_ns']==services.measurements[1]['began_wall_ns']
            rows.append(dict(case=kind,concurrent=True,elapsed_ms=(time.monotonic()-start)*1000))
        except Rejected as error:
            assert kind=='late';elapsed=time.monotonic()-start;assert elapsed<.10
            rows.append(dict(case=kind,rejected=str(error),elapsed_ms=elapsed*1000))
            time.sleep(.15)
            assert len(a._pending_requests)==len(b._pending_requests)==0
    print(json.dumps(dict(scope=__doc__,cases=rows),indent=2))
finally:executor.shutdown();thread.join(timeout=3);node.destroy_node();rclpy.try_shutdown()
