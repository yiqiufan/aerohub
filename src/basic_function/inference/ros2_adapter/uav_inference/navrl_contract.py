"""ROS-independent NavRL tensor and source-time contract, no TF/preprocessing."""
import math
from .yopo_contract import stamp_ns


def request_payload(request, now_ns, max_age_s, max_skew_s):
    if not request.request_id or len(request.request_id) > 128:
        raise ValueError('request_id requires 1..128 characters')
    headers = [request.state_header, request.lidar_header, request.obstacles_header]
    if any(not h.frame_id for h in headers) or len({h.frame_id for h in headers}) != 1:
        raise ValueError('all observations require the same fixed world frame')
    stamps = [stamp_ns(h.stamp) for h in headers]
    if any(t <= 0 or t > now_ns or now_ns-t > max_age_s*1e9 for t in stamps):
        raise ValueError('source observation missing, stale or in the future')
    if max(stamps)-min(stamps) > max_skew_s*1e9:
        raise ValueError('source timestamps exceed synchronization budget')
    def finite(values, length):
        result = [float(v) for v in values]
        if len(result) != length or any(not math.isfinite(v) or abs(v) > 3.4028234663852886e38 for v in result):
            raise ValueError('invalid finite float32 tensor dimensions/range')
        return result
    state = finite(request.state, 8)
    lidar = finite(request.lidar, 144)
    dynamic = finite(request.dynamic_obstacle, 50)
    direction = finite(request.direction, 3)
    if any(v < 0 or v > 4 for v in lidar):
        raise ValueError('lidar encoding must be in [0,4]')
    if direction[2] != 0 or math.hypot(*direction[:2]) < 1e-6:
        raise ValueError('direction must be a nonzero horizontal axis')
    return dict(request_id=request.request_id, state=state,
                lidar=[lidar[i:i+4] for i in range(0,144,4)],
                dynamic_obstacle=[dynamic[i:i+10] for i in range(0,50,10)], direction=direction)


def validate_result(result, request_id, action_limit=1.0):
    if not math.isfinite(action_limit) or not 0<action_limit<=2.:
        raise ValueError("invalid declared NavRL action limit")
    if not isinstance(result, dict) or result.get('request_id') != request_id:
        raise ValueError('mismatched inference request_id')
    for name in ('normalized_action', 'velocity_world'):
        values = result.get(name)
        if not isinstance(values, list) or len(values) != 3 or any(not math.isfinite(v) for v in values):
            raise ValueError('invalid model output: '+name)
    if any(v < 0 or v > 1 for v in result['normalized_action']):
        raise ValueError('normalized action outside Beta range')
    # Rotation preserves the actor xy norm; use the declared model scale,
    # independently of the downstream task speed/safety sphere.
    velocity = result['velocity_world']
    if math.hypot(*velocity[:2]) > action_limit*math.sqrt(2)+1e-5 or abs(velocity[2]) > action_limit+1e-5:
        raise ValueError('raw policy velocity exceeds model contract')
    identity='sha256:51fa3dbdc6ba89626b5dad3a4638deb53d40aa6f0caa9b289657da4a8e0b60c3:navrl-ppo-mean-v1:3725bcc2e7c1be4ecf1455d922299ae85042603a'
    allowed={identity+':action-limit-'+str(float(action_limit))}
    if action_limit==1.:allowed.add(identity)  # locked legacy deployment identity
    if result.get('model_version') not in allowed:
        raise ValueError('unexpected NavRL model identity or action scale')
    if result.get('device') != 'cuda':
        raise ValueError('NavRL ROS candidate requires actual CUDA execution')
