"""Load the locked upstream PPO without importing its ROS node or simulator."""
from pathlib import Path
import hashlib
import json
import os
import math
import sys

import torch
from omegaconf import OmegaConf
from tensordict import TensorDict
from torchrl.data import CompositeSpec, UnboundedContinuousTensorSpec
from torchrl.envs.utils import ExplorationType, set_exploration_type

ROOT = Path(__file__).resolve().parents[5]
UPSTREAM = ROOT / 'src/tool/navigation/planner/navrl/upstream'
SCRIPTS = UPSTREAM / 'ros2/navigation_runner/scripts'
WEIGHTS = SCRIPTS / 'ckpts/navrl_checkpoint.pt'
REVISION = '3725bcc2e7c1be4ecf1455d922299ae85042603a'
WEIGHT_SHA256 = '51fa3dbdc6ba89626b5dad3a4638deb53d40aa6f0caa9b289657da4a8e0b60c3'


def build_policy(device='cpu'):
    if not (SCRIPTS / 'ppo.py').is_file():
        raise RuntimeError('Initialize the NavRL upstream submodule first')
    # A model owns its worker process; generic upstream ppo/utils names stay local.
    manifest = json.loads((UPSTREAM.parent / 'source.json').read_text())
    if manifest['commit'] != REVISION:
        raise RuntimeError('Unsupported NavRL source manifest revision')
    for name in ['ppo.py', 'utils.py', 'cfg/ppo.yaml']:
        relative = 'ros2/navigation_runner/scripts/' + name
        if hashlib.sha256((SCRIPTS / name).read_bytes()).hexdigest() != manifest['files'][relative]:
            raise RuntimeError('NavRL source hash mismatch: ' + relative)
    sys.path.insert(0, str(SCRIPTS))
    from ppo import PPO
    observation_spec = CompositeSpec({
        'agents': CompositeSpec({'observation': CompositeSpec({
            'state': UnboundedContinuousTensorSpec((8,), device=device),
            'lidar': UnboundedContinuousTensorSpec((1, 36, 4), device=device),
            'direction': UnboundedContinuousTensorSpec((1, 3), device=device),
            'dynamic_obstacle': UnboundedContinuousTensorSpec((1, 5, 10), device=device),
        })}).expand(1)
    }, shape=[1], device=device)
    action_spec = CompositeSpec({
        'agents': CompositeSpec({
            'action': UnboundedContinuousTensorSpec((3,), device=device)
        })
    }).expand(1, 3).to(device)
    cfg = OmegaConf.load(SCRIPTS / 'cfg/ppo.yaml').algo
    action_limit=float(os.environ.get('NAVRL_ACTION_LIMIT_MPS',cfg.actor.action_limit))
    if not math.isfinite(action_limit) or not 0<action_limit<=2.:
        raise ValueError('NAVRL_ACTION_LIMIT_MPS must be in (0,2], the upstream training range')
    cfg.actor.action_limit=action_limit
    return PPO(cfg, observation_spec, action_spec, device)


def observation(state, lidar, dynamic_obstacle, direction):
    return TensorDict({'agents': TensorDict({'observation': TensorDict({
        'state': state, 'lidar': lidar, 'dynamic_obstacle': dynamic_obstacle,
        'direction': direction,
    })})})


class PolicyModule(torch.nn.Module):
    def __init__(self):
        super().__init__()
        self.policy = build_policy()

    def load_state_dict(self, state_dict, strict=True, **kwargs):
        return self.policy.load_state_dict(state_dict, strict=strict, **kwargs)

    def forward(self, state, lidar, dynamic_obstacle, direction):
        with set_exploration_type(ExplorationType.MEAN):
            result = self.policy(observation(state, lidar, dynamic_obstacle, direction))
        return {
            'normalized_action': result['agents', 'action_normalized'],
            'velocity_world': result['agents', 'action'],
        }
