#!/usr/bin/env python3
"""CUDA counterfactual diagnostics on saved observations; never flight validation."""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[6]
sys.path.insert(0, str(ROOT/'src/basic_function/inference/models/navrl'))
from adapter import Predictor
import torch


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    records=[json.loads(line) for line in args.input.read_text().splitlines()]
    records=[r for r in records if r.get('policy_sample')]
    if not records or not torch.cuda.is_available():
        raise RuntimeError('requires saved samples and actual CUDA')
    end=records[-1]['policy_sample']['state_ns']
    records=[r for r in records if end-r['policy_sample']['state_ns']<=30e9]
    torch.set_num_threads(2)
    predictor=Predictor()
    report=dict(scope=__doc__,input_sha256=hashlib.sha256(args.input.read_bytes()).hexdigest(),
                metadata=predictor.metadata, samples=len(records),variants={})
    # Radius variants subtract extra clearance only from actual finite hits.
    # Max-range/unknown returns remain unchanged. These are sensitivity probes,
    # not exact Minkowski geometry or an approved observation contract.
    try:
        for name,velocity_scale,clearance in [('recorded',1.,0.),('zero_velocity',0.,0.),
                ('velocity_x2',2.,0.),('velocity_x4',4.,0.),
                ('extra_clearance_045',1.,.45),('extra_clearance_075',1.,.75)]:
            rows=[]
            for row in records:
                sample=row['policy_sample']; encoded=copy.deepcopy(sample['encoded'])
                encoded['state'][5:]=[v*velocity_scale for v in encoded['state'][5:]]
                encoded['lidar']=[[min(4.,v+clearance) if v>1e-5 else v for v in beam] for beam in encoded['lidar']]
                result=predictor.infer(dict(request_id=name+'-'+str(row['sequence']),**encoded))
                axis=encoded['direction'];norm=math.hypot(*axis[:2]);forward=[axis[0]/norm,axis[1]/norm,0.];left=[-forward[1],forward[0],0.]
                v=result['velocity_world']
                rows.append(dict(sequence=row['sequence'],velocity_world=v,
                    forward_mps=sum(x*y for x,y in zip(v,forward)),
                    left_mps=sum(x*y for x,y in zip(v,left)),
                    difference_from_recorded=math.dist(v,sample['preferred'])))
            report['variants'][name]=dict(rows=rows,
                mean_forward_mps=sum(r['forward_mps'] for r in rows)/len(rows),
                mean_left_mps=sum(r['left_mps'] for r in rows)/len(rows),
                left_over_01_count=sum(r['left_mps']>.1 for r in rows),
                max_difference_from_recorded=max(r['difference_from_recorded'] for r in rows))
        args.output.write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps({k:{a:b for a,b in v.items() if a!='rows'} for k,v in report['variants'].items()},indent=2))
    finally:
        predictor.close()


if __name__=='__main__':
    main()
