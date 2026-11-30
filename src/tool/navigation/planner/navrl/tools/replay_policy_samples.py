#!/usr/bin/env python3
"""Offline evidence analysis; never a substitute for actual CUDA/flight validation."""
import sys,json,math
from pathlib import Path
root=Path(__file__).resolve().parents[6];sys.path.insert(0,str(root/'src/basic_function/inference/models/navrl'))
import torch
from model import PolicyModule,WEIGHTS
torch.set_num_threads(1);model=PolicyModule();model.load_state_dict(torch.load(WEIGHTS,map_location='cpu',weights_only=False));model.eval()
base=Path(sys.argv[1]);records=[json.loads(x) for x in (base/'calculation.jsonl').read_text().splitlines()];rows=[]
for record in records:
 s=record.get('policy_sample')
 if not s:continue
 e=s['encoded']
 with torch.no_grad():out=model(torch.tensor([e['state']]),torch.tensor(e['lidar']).reshape(1,1,36,4),torch.tensor(e['dynamic_obstacle']).reshape(1,1,5,10),torch.tensor(e['direction']))
 result=out['velocity_world'].reshape(3).tolist();error=max(abs(x-y) for x,y in zip(result,s['preferred']));rows.append(dict(sequence=record['sequence'],max_error=error,passed=error<1e-5))
report=dict(scope='CPU offline replay of recorded real CUDA policy outputs; not a new CUDA/flight test',samples=rows,passed=all(r['passed'] for r in rows));(base/'policy-replay.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2));assert report['passed'] and rows
