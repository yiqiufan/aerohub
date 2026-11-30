#!/usr/bin/env python3
"""Real generated ROS checked-service success/failure semantics."""
import json
import math
import rclpy
from navigation_runner.srv import GetSafeActionChecked

rclpy.init()
node = rclpy.create_node('navrl_checked_contract_test')
try:
    client = node.create_client(GetSafeActionChecked, '/safe_action/get_checked_action')
    assert client.wait_for_service(timeout_sec=10), 'checked service unavailable'
    cases = []
    for valid in [True, False, True]:
        req = GetSafeActionChecked.Request()
        # Explicit synthetic bounded empty occupancy; ray/dynamic fixtures below are separate.
        req.static_lower.x=req.static_lower.y=req.static_lower.z=-10.
        req.static_upper.x=req.static_upper.y=req.static_upper.z=10.
        req.agent_position.z = 1.0
        req.agent_size = 0.3
        req.max_velocity = 1.0 if valid else 0.0
        req.laser_range = 4.0
        req.laser_res = math.pi / 18
        req.rl_velocity.x = 0.2
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        assert future.done() and future.result() is not None, 'request timed out'
        res = future.result()
        assert res.success == valid
        assert res.error_code == ('' if valid else 'INVALID_OR_INFEASIBLE')
        values = [res.safe_action.x, res.safe_action.y, res.safe_action.z]
        assert all(math.isfinite(x) for x in values)
        if valid: assert abs(values[0]-0.2) < 1e-6
        cases.append(dict(success=res.success, error_code=res.error_code, velocity=values))
    print(json.dumps(dict(scope='ROS service status semantics only, no motion', cases=cases), indent=2))
finally:
    node.destroy_node()
    rclpy.shutdown()
