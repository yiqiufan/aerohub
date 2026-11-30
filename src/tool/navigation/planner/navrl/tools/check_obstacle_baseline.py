#!/usr/bin/env python3
"""Synthetic geometry through the real ROS service; independent swept clearance oracle."""
import json
import math
import rclpy
from geometry_msgs.msg import Vector3
from navigation_runner.srv import GetSafeAction


def main():
    rclpy.init()
    node = rclpy.create_node('navrl_obstacle_baseline')
    results = []
    try:
        client = node.create_client(GetSafeAction, '/safe_action/get_safe_action')
        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError('service unavailable')
        # Static points form one tiny front-facing cluster. Its original inflated radius
        # is much smaller than the vehicle radius + configured 0.3m clearance.
        for label, static, preferred in [('static_front', True, 1.0),
                                          ('dynamic_front', False, 1.0),
                                          ('dynamic_stationary', False, 0.0),
                                          ('moving_agent_head_on', False, 1.0),
                                          ('off_axis', False, 1.0),
                                          ('approaching_obstacle', False, 1.0),
                                          ('initial_overlap', False, 1.0),
                                          ('max_range_no_hit', True, 1.0)]:
            req = GetSafeAction.Request()
            req.agent_position.z = 1.0
            req.agent_size = 0.3
            req.max_velocity = 1.0
            req.laser_range = 4.0
            req.laser_res = math.pi / 18
            req.rl_velocity.x = preferred
            obstacle_x, obstacle_y, obstacle_vx = 1.0, 0.0, 0.0
            if label == 'moving_agent_head_on': req.agent_velocity.x = 1.0
            if label == 'off_axis': obstacle_y = 0.3
            if label == 'approaching_obstacle': obstacle_vx = -0.2
            if label == 'initial_overlap': obstacle_x = 0.3
            if label == 'max_range_no_hit': obstacle_x = 4.0
            if static:
                req.laser_points = [obstacle_x, -0.02, 1.0, obstacle_x, 0.0, 1.0, obstacle_x, 0.02, 1.0]
                radius = 0.3 + 0.3 + 0.02
            else:
                req.obs_position = [Vector3(x=obstacle_x, y=obstacle_y, z=1.0)]
                req.obs_velocity = [Vector3(x=obstacle_vx)]
                req.obs_size = [Vector3(x=0.1, y=0.1, z=0.1)]
                radius = 0.3 + 0.3 + math.sqrt(3) * 0.05
            future = client.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=3)
            if not future.done() or future.result() is None:
                raise RuntimeError('request timed out: ' + label)
            v = future.result().safe_action
            output = [v.x, v.y, v.z]
            finite = all(math.isfinite(x) for x in output)
            clearance = None
            if finite:
                rel = [v.x-obstacle_vx, v.y, v.z]
                vv = sum(x*x for x in rel)
                closest_t = max(0.0, min(2.0, (obstacle_x*rel[0]+obstacle_y*rel[1])/vv)) if vv else 0.0
                distance = math.sqrt((obstacle_x-rel[0]*closest_t)**2 +
                                     (obstacle_y-rel[1]*closest_t)**2 + (rel[2]*closest_t)**2)
                clearance = distance - radius
            results.append(dict(case=label, velocity=output if finite else None,
                                rejected=not finite, swept_clearance_m=clearance,
                                safe_or_rejected=not finite or clearance >= -1e-6,
                                expected_status=(not finite if label == 'initial_overlap' else finite),
                                speed_height_valid=(not finite or (sum(x*x for x in output) <= 1.0+1e-6 and
                                    0.7-1e-6 <= 1.0+2.0*v.z <= 1.3+1e-6))))
        print(json.dumps(dict(scope='synthetic geometry, actual ROS service; no flight', cases=results), indent=2))
        if any(not case['speed_height_valid'] for case in results):
            raise AssertionError('obstacle solution violates speed/height bounds')
        if any(not case['safe_or_rejected'] for case in results):
            raise AssertionError('service accepted an unsafe swept-clearance velocity')
        if any(not case['expected_status'] for case in results):
            raise AssertionError('known feasible stationary-agent scene rejected; obstacle support incomplete')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
