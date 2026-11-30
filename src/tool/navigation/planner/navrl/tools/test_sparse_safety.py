#!/usr/bin/env python3
"""Real checked service: launch with time_horizon=2, safety_distance=.3, heights=.5/5."""
import json
import rclpy
from navigation_runner.srv import GetSafeActionChecked
rclpy.init()
node=rclpy.create_node('sparse_safety_fixture')
client=node.create_client(GetSafeActionChecked,'safe_action/get_checked_action')
rows=[]
try:
    assert client.wait_for_service(timeout_sec=10)
    for label,points,expected in [
        ('close_singleton',[.9,0.,2.],False),
        ('close_noise_beside_cluster',[.9,0.,2.,2.,-.05,2.,2.,.05,2.],False),
        ('close_cluster',[.9,-.05,2.,.9,.05,2.],False),
        ('distant_singleton',[1.5,0.,2.],True),
        ('no_hit_endpoint',[4.,0.,2.],True),
        ('empty',[],True)]:
        request=GetSafeActionChecked.Request()
        # Synthetic empty occupancy; isolate the independent sparse-ray constraint.
        request.static_lower.x=request.static_lower.y=request.static_lower.z=-10.
        request.static_upper.x=request.static_upper.y=request.static_upper.z=10.
        request.agent_position.z=2.;request.agent_size=.75
        request.max_velocity=.5;request.laser_range=4.;request.laser_res=10.
        request.rl_velocity.x=.5;request.laser_points=points
        future=client.call_async(request)
        rclpy.spin_until_future_complete(node,future,timeout_sec=3)
        response=future.result();assert response is not None
        rows.append(dict(case=label,success=response.success,message=response.message,
                         velocity=[response.safe_action.x,response.safe_action.y,response.safe_action.z]))
        assert response.success==expected,rows
        if label=='distant_singleton':assert response.safe_action.x<=.225001,rows
        if label in ['no_hit_endpoint','empty']:assert abs(response.safe_action.x-.5)<1e-6,rows
    print(json.dumps(dict(scope='actual native ROS service; synthetic sparse returns, no flight',passed=True,cases=rows),indent=2))
finally:
    node.destroy_node();rclpy.shutdown()
