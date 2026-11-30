"""Read actual ROS limits before arming; fail on a mixed deployment configuration."""
import json
import os
from pathlib import Path
import rclpy
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterType

out = Path('/evidence')
course = json.loads((out/'course.json').read_text()) if (out/'course.json').exists() else {}
limit = max(1., float(course.get('speed_limit_m_s', 1.)))
scale = float(os.environ.get('NAVRL_ACTION_LIMIT_MPS', '1.0'))
expected = {
    'execution_authority': {'max_speed': limit},
    'safe_action_node': {**({'safety_profile':os.environ['NAVRL_SAFETY_PROFILE']} if 'NAVRL_SAFETY_PROFILE' in os.environ else {}), 'static_response_time': float(os.environ.get('NAVRL_STATIC_RESPONSE_TIME','0.0')), **({'static_response_trajectory':os.environ.get('NAVRL_STATIC_RESPONSE_TRAJECTORY','0')=='1'} if 'NAVRL_SAFETY_PROFILE' in os.environ else ({'static_response_trajectory':True} if os.environ.get('NAVRL_STATIC_RESPONSE_TRAJECTORY','0')=='1' else {}))},
    'FollowReferenceBehavior': {'external_velocity.max_speed': limit,
        **{'follow_reference_max_speed_'+axis: limit for axis in 'xyz'}},
    'navrl_navigation': {'action_limit_mps': scale,'exact_inference_cache_enabled':os.environ.get('NAVRL_EXACT_INFERENCE_CACHE')=='1'},
    'navrl_inference': {'action_limit_mps': scale},
}
rclpy.init()
node = rclpy.create_node('navrl_speed_configuration_probe')
report = {'expected': expected, 'actual': {}, 'passed': False}
try:
    for name, values in expected.items():
        client = node.create_client(GetParameters, '/drone0/'+name+'/get_parameters')
        if not client.wait_for_service(timeout_sec=10.):
            raise RuntimeError('speed configuration service unavailable: '+name)
        request = GetParameters.Request(names=list(values))
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
        if not future.done() or future.result() is None:
            raise RuntimeError('speed configuration query timed out: '+name)
        response = future.result()
        if len(response.values) != len(values):
            raise RuntimeError('incomplete speed configuration: '+name)
        actual = {}
        for key, value in zip(values, response.values):
            is_bool=isinstance(values[key],bool)
            is_string=isinstance(values[key],str)
            expected_type=ParameterType.PARAMETER_STRING if is_string else (ParameterType.PARAMETER_BOOL if is_bool else ParameterType.PARAMETER_DOUBLE)
            if value.type != expected_type:
                raise RuntimeError('missing or mistyped speed parameter: '+name+'/'+key)
            actual[key] = value.string_value if is_string else (value.bool_value if is_bool else value.double_value)
        report['actual'][name] = actual
        if actual != values:
            raise RuntimeError('inconsistent speed configuration: '+name)
    report['passed'] = True
finally:
    (out/'speed-configuration.json').write_text(json.dumps(report, indent=2)+'\n')
    node.destroy_node()
    rclpy.shutdown()
