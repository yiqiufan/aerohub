#!/usr/bin/env python3
"""Compare native encoding to the exact side-effect-free official function prefix."""
import ast
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import numpy as np
import torch
from tensordict import TensorDict

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_adapter/native/navigation_runner/python'))
sys.path.insert(0, str(ROOT/'upstream/ros2/navigation_runner/scripts'))
from navrl_observation import encode
from navrl_cycle import requires_policy
from utils import vec_to_new_frame

source = ROOT/'upstream/ros2/navigation_runner/scripts/navigation.py'
cls = next(x for x in ast.parse(source.read_text()).body if isinstance(x, ast.ClassDef) and x.name == 'Navigation')
fn = next(x for x in cls.body if isinstance(x, ast.FunctionDef) and x.name == 'get_action')
index = next(i for i, x in enumerate(fn.body) if isinstance(x, ast.Assign) and any(isinstance(t, ast.Name) and t.id == 'obs' for t in x.targets))
fn.body = fn.body[:index+1] + [ast.Return(value=ast.Name(id='obs', ctx=ast.Load()))]
ns = dict(torch=torch, TensorDict=TensorDict, vec_to_new_frame=vec_to_new_frame)
exec(compile(ast.fix_missing_locations(ast.Module(body=[fn], type_ignores=[])), 'official:get_action:observation', 'exec'), ns)
branch_fn=next(x for x in cls.body if isinstance(x,ast.FunctionDef) and x.name=='check_obstacle')
exec(compile(ast.fix_missing_locations(ast.Module(body=[branch_fn],type_ignores=[])),
             'official:check_obstacle','exec'),ns)
branch_cases=0
for row,column,value in [(0,0,1.),(0,1,.199),(0,1,.2),(8,3,.201),(9,1,1.),(18,2,1.),(27,1,.2),(35,3,1.)]:
    for dynamic_present in [False,True]:
        lidar=np.zeros((36,4),dtype=np.float32);lidar[row,column]=value
        dynamic=np.zeros((5,10),dtype=np.float32)
        if dynamic_present:dynamic[0,0]=1.
        expected=ns['check_obstacle'](None,torch.tensor(lidar).reshape(1,1,36,4),torch.tensor(dynamic))
        assert requires_policy(dict(lidar=lidar,dynamic_obstacle=dynamic))==bool(expected)
        branch_cases+=1
rng = np.random.default_rng(20261125)
results = []
for case in range(12):
    pos = rng.uniform(-2, 2, 3).astype('float32')
    vel = rng.uniform(-1, 1, 3).astype('float32')
    goal = pos+rng.uniform(-3, 3, 3).astype('float32')
    yaw = case*0.43
    direction = np.array([np.cos(yaw), np.sin(yaw), 0], dtype='float32')
    rays = pos+rng.uniform(-4, 4, (144, 3)).astype('float32')
    count = case % 6
    obs = np.zeros((count, 9), dtype='float32')
    if count:
        obs[:, :3] = pos+rng.uniform(-1, 1, (count, 3)).astype('float32')
        obs[:, 3:6] = rng.uniform(-1, 1, (count, 3))
        obs[:, 6:] = rng.uniform(.1, 2, (count, 3))
    actual = encode(pos, vel, goal, direction, rays, obs, detector_ready=True)
    selected = obs[np.argsort(np.linalg.norm(obs[:, :2]-pos[:2], axis=1), kind='stable')]
    padded = np.zeros((5, 9), dtype='float32'); padded[:count] = selected
    host = SimpleNamespace(target_dir=torch.tensor(direction), raypoints=rays,
                           dynamic_obstacles=tuple(torch.tensor(padded[:, a:b]) for a,b in [(0,3),(3,6),(6,9)]),
                           robot_size=.3, cfg=SimpleNamespace(device='cpu',sensor=SimpleNamespace(lidar_range=4.,lidar_vbeams=4)),lidar_hbeams=36)
    expected = ns['get_action'](host, torch.tensor(pos), torch.tensor(vel), torch.tensor(goal))['agents','observation']
    errors = {}
    for field in ['state','lidar','dynamic_obstacle','direction']:
        reference = expected[field].numpy().reshape(np.asarray(actual[field]).shape)
        np.testing.assert_allclose(actual[field], reference, rtol=1e-5, atol=1e-6)
        errors[field] = float(np.max(np.abs(np.asarray(actual[field])-reference)))
    results.append(dict(case=case, obstacles=count, max_abs_errors=errors))
# Explicit selection test: unsorted rows, six in range and one outside the 4m range.
rows = np.zeros((7,9),dtype='float32')
rows[:,0] = [4.5,3.,.5,2.,1.,3.5,1.5]
rows[:,6:] = .5
selection = encode([0,0,0],[0,0,0],[3,0,0],[1,0,0],np.zeros((144,3)),rows,detector_ready=True)
np.testing.assert_allclose(np.array(selection['dynamic_obstacle'])[:,3], [.5,1.,1.5,2.,3.])
try:
    encode(pos, vel, goal, direction, rays, [], detector_ready=False)
except ValueError:
    pass
else:
    raise AssertionError('missing detector incorrectly accepted')
print(json.dumps(dict(scope='CPU observation arithmetic only, official AST prefix; no sensor validation',seed=20261125,official_branch_cases=branch_cases,cases=results),indent=2))
