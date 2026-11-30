#!/usr/bin/env python3
"""Probe original safe-action semantics without connecting a vehicle."""
import argparse
import json
import math

import rclpy
from navigation_runner.srv import GetSafeAction


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--require-bounds", action="store_true")
    parser.add_argument("--check-invalid", action="store_true")
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('navrl_safe_action_baseline')
    try:
        client = node.create_client(GetSafeAction, '/safe_action/get_safe_action')
        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError('safe-action service unavailable')
        cases = []
        for label, position_z, velocity in [
            ('nominal', 1.0, (0.2, 0.1, 0.0)),
            ('upward_height_violation', 1.2, (0.0, 0.0, 1.0)),
            ('speed_limit_violation', 1.0, (3.0, 0.0, 0.0)),
            ('downward_height_violation', 0.8, (0.0, 0.0, -1.0)),
            ('combined_constraints', 1.2, (3.0, 2.0, 1.0)),
        ]:
            req = GetSafeAction.Request()
            req.agent_position.z = position_z
            req.agent_size = 0.3
            req.max_velocity = 1.0
            req.laser_range = 4.0
            req.laser_res = math.pi / 18
            req.rl_velocity.x, req.rl_velocity.y, req.rl_velocity.z = velocity
            future = client.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=3)
            if not future.done() or future.result() is None:
                raise RuntimeError('service failed or timed out: ' + label)
            result = future.result().safe_action
            output = [result.x, result.y, result.z]
            if not all(math.isfinite(value) for value in output):
                raise RuntimeError('nonfinite response: ' + label)
            cases.append(dict(case=label, position_z=position_z, requested=velocity,
                              returned=output, speed=math.sqrt(sum(v*v for v in output))))
        failures = []
        if args.require_bounds:
            nominal = cases[0]['returned']
            if any(abs(a-b) > 1e-6 for a,b in zip(nominal, (0.2, 0.1, 0.0))):
                failures.append('nominal output changed')
            for case in cases:
                if case['speed'] > 1.0 + 1e-6:
                    failures.append(case['case'] + ': speed limit violated')
                projected_z = case['position_z'] + 2.0 * case['returned'][2]
                if not 0.7 - 1e-6 <= projected_z <= 1.3 + 1e-6:
                    failures.append(case['case'] + ': height limit violated')
        rejected = []
        if args.check_invalid:
            for label in ['nan_velocity', 'zero_speed_limit', 'malformed_rays',
                          'mismatched_obstacles', 'outside_height', 'zero_obstacle_size']:
                req = GetSafeAction.Request()
                req.agent_position.z = 1.0
                req.agent_size = 0.3
                req.max_velocity = 1.0
                req.laser_range = 4.0
                req.laser_res = math.pi / 18
                if label == 'nan_velocity': req.rl_velocity.x = float('nan')
                elif label == 'zero_speed_limit': req.max_velocity = 0.0
                elif label == 'malformed_rays': req.laser_points = [1.0]
                elif label == 'outside_height': req.agent_position.z = 2.0
                else:
                    from geometry_msgs.msg import Vector3
                    req.obs_position = [Vector3(x=2.0, z=1.0)]
                    if label == 'zero_obstacle_size':
                        req.obs_velocity = [Vector3()]
                        req.obs_size = [Vector3()]
                future = client.call_async(req)
                rclpy.spin_until_future_complete(node, future, timeout_sec=3)
                if not future.done() or future.result() is None:
                    raise RuntimeError('invalid request did not complete: ' + label)
                result = future.result().safe_action
                if not all(math.isnan(v) for v in (result.x, result.y, result.z)):
                    failures.append(label + ': missing explicit nonfinite rejection')
                else:
                    rejected.append(label)
        print(json.dumps(dict(rejected_invalid_cases=rejected, failures=failures, scope='service constraint diagnostic; no flight',
                              height_bounds=[0.7, 1.3], horizon_s=2.0,
                              max_velocity=1.0, cases=cases), indent=2))
        if failures:
            raise AssertionError('; '.join(failures))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
