"""NavRL model adapter using the common inference execution engine."""
import hashlib
import os

import numpy as np
from aerohub_inference.engines import create_engine
from model import PolicyModule, REVISION, WEIGHTS, WEIGHT_SHA256
from schemas import InferRequest


def spec(shape):
    return {'shape': shape, 'dtype': 'float32'}


class Predictor:
    def __init__(self):
        if not WEIGHTS.is_file() or hashlib.sha256(WEIGHTS.read_bytes()).hexdigest() != WEIGHT_SHA256:
            raise RuntimeError('NavRL checkpoint missing or SHA-256 mismatch')
        self.backend = create_engine(
            'cuda', model_factory=PolicyModule, weights_path=WEIGHTS,
            model_id='navrl', device=os.environ.get('NAVRL_DEVICE', 'cuda'),
            inputs={'state': spec([1, 8]), 'lidar': spec([1, 1, 36, 4]),
                    'dynamic_obstacle': spec([1, 1, 5, 10]), 'direction': spec([3])},
            outputs={'normalized_action': spec([1, 3]),
                     'velocity_world': spec([1, 1, 3])}, load_on_cpu=True,
        )
        # Loading weights does not initialize CUDA kernels/allocator. Readiness is
        # published only after real forward passes, without widening call deadlines.
        warmup = dict(state=np.zeros((1,8), dtype=np.float32),
                      lidar=np.zeros((1,1,36,4), dtype=np.float32),
                      dynamic_obstacle=np.zeros((1,1,5,10), dtype=np.float32),
                      direction=np.array([1,0,0], dtype=np.float32))
        for _ in range(2):
            output, _timings = self.backend.warmup(warmup)
            if not all(np.isfinite(value).all() for value in output.values()):
                raise RuntimeError('NavRL warmup produced a nonfinite action')
        self.metadata = dict(self.backend.metadata)
        self.metadata['model_version'] += ':navrl-ppo-mean-v1:' + REVISION
        self.metadata['action_limit_mps'] = float(os.environ.get('NAVRL_ACTION_LIMIT_MPS', '1.0'))
        self.metadata['model_version'] += ':action-limit-' + str(self.metadata['action_limit_mps'])

    def infer(self, request):
        body = InferRequest.model_validate(request)
        inputs = {
            'state': np.asarray(body.state, dtype=np.float32).reshape(1, 8),
            'lidar': np.asarray(body.lidar, dtype=np.float32).reshape(1, 1, 36, 4),
            'dynamic_obstacle': np.asarray(body.dynamic_obstacle, dtype=np.float32).reshape(1, 1, 5, 10),
            'direction': np.asarray(body.direction, dtype=np.float32),
        }
        result, timings = self.backend.infer(inputs)
        if not all(np.isfinite(v).all() for v in result.values()):
            raise RuntimeError('NavRL produced a nonfinite action')
        return dict(request_id=body.request_id, model_version=self.metadata['model_version'],
                    device=self.metadata['device'], timings_ms=timings,
                    **{k: v.reshape(3).tolist() for k, v in result.items()})

    def close(self):
        self.backend.close()
