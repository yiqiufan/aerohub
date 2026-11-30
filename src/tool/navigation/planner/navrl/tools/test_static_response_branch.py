#!/usr/bin/env python3
"""Real checked service regression, static_response_time=.8, margin=.3, horizon=2.

The saved flight request contradicted the original static ORCA tangent branches.
Run against an isolated service; this test never publishes motion commands.
"""
import json
import math
from pathlib import Path
import rclpy
from geometry_msgs.msg import Point, Vector3
from navigation_runner.srv import GetSafeActionChecked

def vector(values, kind=Vector3):
    return kind(x=float(values[0]), y=float(values[1]), z=float(values[2]))

def main():
    data=json.loads((Path(__file__).parent/'fixtures/static_response_branch.json').read_text())
    rclpy.init();node=rclpy.create_node('static_response_branch_regression')
    try:
        client=node.create_client(GetSafeActionChecked,'safe_action/get_checked_action')
        assert client.wait_for_service(timeout_sec=10)
        req=GetSafeActionChecked.Request()
        req.agent_position=vector(data['position'],Point)
        req.agent_velocity=vector(data['velocity'])
        req.rl_velocity=vector(data['preferred'])
        req.agent_size=float(data['radius']);req.max_velocity=float(data['max_speed'])
        req.laser_range=4.;req.laser_res=10.
        req.laser_points=[float(x) for p in data['raypoints'] for x in p]
        assert not data['obstacles']
        def call():
            future=client.call_async(req)
            rclpy.spin_until_future_complete(node,future,timeout_sec=3)
            assert future.done()
            return future.result()
        result=call();assert result.success,result.message
        u=[result.safe_action.x,result.safe_action.y,result.safe_action.z]
        assert sum(x*x for x in u)<=req.max_velocity**2
        minima=[]
        for point in data['raypoints']:
            delta=[a-b for a,b in zip(data['position'],point)]
            distance=math.sqrt(sum(x*x for x in delta));normal=[x/distance for x in delta]
            bound=max(0.,-sum(a*b for a,b in zip(normal,data['velocity'])))-(distance-1.05)/.8
            assert sum(a*b for a,b in zip(normal,u))>=bound-1e-6
            speed2=sum(x*x for x in u)
            t=max(0.,min(2.,-sum(a*b for a,b in zip(delta,u))/speed2)) if speed2 else 0.
            minima.append(math.sqrt(sum((a+t*b)**2 for a,b in zip(delta,u))))
        assert min(minima)>=1.05
        # A genuinely incompatible response pair must still fail closed.
        req.agent_position=Point(z=2.);req.agent_velocity=Vector3(y=2.)
        req.laser_points=[0.,1.1,2.,0.,-1.1,2.]
        failed=call();assert not failed.success
        # Actual overlap must not be repaired by changing a tangent branch.
        req.agent_velocity=Vector3();req.laser_points=[0.,1.,2.]
        overlap=call();assert not overlap.success
        print(json.dumps(dict(passed=True,velocity=u,continuous_point_clearance=min(minima),infeasible_rejected=failed.error_code,overlap_rejected=overlap.error_code)))
    finally:
        node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
