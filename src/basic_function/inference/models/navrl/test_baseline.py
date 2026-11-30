"""Real checkpoint/GPU comparison with the official ROS loader, without ROS imports."""
import ast
import hashlib
import json
import os
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np
from omegaconf import OmegaConf
import torch
from torchrl.data import CompositeSpec, UnboundedContinuousTensorSpec
from torchrl.envs.utils import ExplorationType, set_exploration_type
from pydantic import ValidationError

from adapter import Predictor
from model import SCRIPTS, WEIGHTS, observation
from schemas import InferRequest


def sample(yaw=0.0, obstacle=False):
    lidar = np.zeros((36, 4), dtype=np.float32)
    dynamic = np.zeros((5, 10), dtype=np.float32)
    if obstacle:
        lidar[:3] = 2.5
        dynamic[0] = [1, 0, 0, 2, 0, -0.5, 0.2, 0, 3, 1]
    return dict(request_id='baseline', state=[1, 0, 0, 3, 0, 0.2, -0.1, 0],
                lidar=lidar.tolist(), dynamic_obstacle=dynamic.tolist(),
                direction=[float(np.cos(yaw)), float(np.sin(yaw)), 0])


def official_loader(device):
    # Run the exact admitted init_model function body, excluding the ROS node's
    # subscriptions, publishers, simulator access and control side effects.
    tree = ast.parse((SCRIPTS / 'navigation.py').read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Navigation')
    fn = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'init_model')
    from ppo import PPO
    namespace = dict(torch=torch, os=os, __file__=str(SCRIPTS / 'navigation.py'),
                     PPO=PPO, CompositeSpec=CompositeSpec,
                     UnboundedContinuousTensorSpec=UnboundedContinuousTensorSpec)
    exec(compile(ast.fix_missing_locations(ast.Module(body=[fn], type_ignores=[])),
                 'official:init_model', 'exec'), namespace)
    cfg = OmegaConf.create(dict(device=device, algo=OmegaConf.load(SCRIPTS / 'cfg/ppo.yaml').algo))
    # Explicit deployment experiment: same official loader/checkpoint,
    # action scale selected from the admitted upstream training range.
    cfg.algo.actor.action_limit=float(os.environ.get('NAVRL_ACTION_LIMIT_MPS',cfg.algo.actor.action_limit))
    host = SimpleNamespace(cfg=cfg, lidar_hbeams=36,
                           get_logger=lambda: SimpleNamespace(info=lambda _: None))
    cfg.sensor = dict(lidar_vbeams=4)
    return namespace['init_model'](host, WEIGHTS.name).eval()


class Baseline(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not torch.cuda.is_available():
            raise RuntimeError('This baseline requires actual CUDA; no skip or CPU fallback')
        torch.set_num_threads(2)
        cls.predictor = Predictor()
        cls.reference = official_loader('cuda')
        cls.results = []

    @classmethod
    def tearDownClass(cls):
        cls.predictor.close()
        print(json.dumps(dict(
            check='real_gpu_policy_and_official_loader_comparison',
            device=torch.cuda.get_device_name(), torch=torch.__version__,
            weights_sha256=hashlib.sha256(WEIGHTS.read_bytes()).hexdigest(),
            metadata=cls.predictor.metadata, cases=cls.results,
            scope='model tensors only; synthetic observations; no sensor or flight validation',
        ), indent=2))

    def test_official_loader_matches_shared_engine(self):
        for yaw, obstacle in [(0, False), (0.7, True), (-1.2, True)]:
            body = sample(yaw, obstacle)
            actual = self.predictor.infer(body)
            tensors = dict(
                state=torch.tensor(body['state'], device='cuda').reshape(1, 8),
                lidar=torch.tensor(body['lidar'], device='cuda').reshape(1, 1, 36, 4),
                dynamic_obstacle=torch.tensor(body['dynamic_obstacle'], device='cuda').reshape(1, 1, 5, 10),
                direction=torch.tensor(body['direction'], device='cuda'),
            )
            with torch.inference_mode(), set_exploration_type(ExplorationType.MEAN):
                expected = self.reference(observation(**tensors))
            for key, tensor_key in [('normalized_action', 'action_normalized'),
                                    ('velocity_world', 'action')]:
                np.testing.assert_allclose(actual[key], expected['agents', tensor_key].cpu().numpy().reshape(3),
                                           rtol=1e-5, atol=1e-6)
            self.results.append(dict(yaw=yaw, obstacle=obstacle, **actual))

    def test_invalid_observations_rejected(self):
        for field, value in [('direction', [0, 0, 0]), ('direction', [1, 0, 1]),
                             ('state', [float('nan')] * 8), ('state', [1e40] * 8), ('lidar', [[0] * 4] * 35),
                             ('lidar', [[5] * 4] * 36), ('dynamic_obstacle', [[0] * 10] * 6)]:
            with self.subTest(field=field, value=str(value)[:30]):
                body = sample()
                body[field] = value
                with self.assertRaises((ValueError, ValidationError)):
                    self.predictor.infer(body)

    def test_http_contract(self):
        from fastapi.testclient import TestClient
        from aerohub_inference.app import create_app
        from schemas import InferResponse
        with TestClient(create_app(Predictor, InferRequest, InferResponse)) as client:
            self.assertEqual(client.get('/health/ready').status_code, 200)
            result = client.post('/infer', json=sample(0.5, True))
            self.assertEqual(result.status_code, 200, result.text)
            self.assertEqual(result.json()['request_id'], 'baseline')
            bad = sample(); bad['direction'] = [0, 0, 0]
            self.assertEqual(client.post('/infer', json=bad).status_code, 422)


if __name__ == '__main__':
    unittest.main(verbosity=2)
