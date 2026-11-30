#!/usr/bin/env python3
"""Compare actual recorded inputs against locked upstream AST observation code."""
import ast
import hashlib
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import numpy as np
import torch
from tensordict import TensorDict

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'upstream/ros2/navigation_runner/scripts'))
from utils import vec_to_new_frame

source=ROOT/'upstream/ros2/navigation_runner/scripts/navigation.py'
cls=next(x for x in ast.parse(source.read_text()).body if isinstance(x,ast.ClassDef) and x.name=='Navigation')
fn=next(x for x in cls.body if isinstance(x,ast.FunctionDef) and x.name=='get_action')
i=next(i for i,x in enumerate(fn.body) if isinstance(x,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='obs' for t in x.targets))
fn.body=fn.body[:i+1]+[ast.Return(value=ast.Name(id='obs',ctx=ast.Load()))]
ns=dict(torch=torch,TensorDict=TensorDict,vec_to_new_frame=vec_to_new_frame)
exec(compile(ast.fix_missing_locations(ast.Module(body=[fn],type_ignores=[])),'locked_upstream_observation','exec'),ns)
records=[json.loads(x) for x in Path(sys.argv[1]).read_text().splitlines()]
results=[]
for row in records:
    s=row.get('policy_sample')
    if not s or 'raypoints' not in s:continue
    dtype=torch.float32
    pos=np.array(s['position'],dtype='float32');rays=np.array(s['raypoints'],dtype='float32')
    obs=np.asarray(s['obstacles'],dtype='float32').reshape(-1,9)
    obs=obs[np.linalg.norm(obs[:,:2]-pos[:2],axis=1)<=4.]
    obs=obs[np.argsort(np.linalg.norm(obs[:,:2]-pos[:2],axis=1),kind='stable')][:5]
    padded=np.zeros((5,9),dtype='float32');padded[:len(obs)]=obs
    host=SimpleNamespace(target_dir=torch.tensor(s['encoded']['direction'],dtype=dtype),raypoints=rays,
        dynamic_obstacles=tuple(torch.tensor(padded[:,a:b]) for a,b in [(0,3),(3,6),(6,9)]),
        robot_size=s['robot_radius'],cfg=SimpleNamespace(device='cpu',sensor=SimpleNamespace(lidar_range=4.,lidar_vbeams=4)),lidar_hbeams=36)
    ref=ns['get_action'](host,torch.tensor(pos),torch.tensor(s['velocity'],dtype=dtype),torch.tensor(s['planning_goal'],dtype=dtype))['agents','observation']
    errors={}
    for key in ('state','dynamic_obstacle','direction','lidar'):
        expected=ref[key].numpy().reshape(np.asarray(s['encoded'][key]).shape)
        if key=='lidar':
            hits=np.linalg.norm(rays-pos,axis=1).reshape(36,4)<4.-1e-5
            expected=expected.copy();expected[hits]=np.minimum(4.,expected[hits]+s['policy_static_clearance'])
        actual=np.array(s['encoded'][key]);errors[key]=float(np.max(np.abs(actual-expected)))
        np.testing.assert_allclose(actual,expected,rtol=1e-5,atol=2e-6)
    results.append(dict(sequence=row['sequence'],errors=errors))
if not results:raise ValueError('requires raw geometry records')
report=dict(scope=__doc__+' Explicit experimental radial clearance accounted separately; no flight proof.',
    input_sha256=hashlib.sha256(Path(sys.argv[1]).read_bytes()).hexdigest(),samples=len(results),
    max_abs_error={key:max(r['errors'][key] for r in results) for key in results[0]['errors']},rows=results)
Path(sys.argv[2]).write_text(json.dumps(report,indent=2)+'\n');print(json.dumps({k:v for k,v in report.items() if k!='rows'},indent=2))
