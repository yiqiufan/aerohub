#!/usr/bin/env python3
"""CUDA counterfactual clearance audit on fixed real inputs, never a flight result."""
import argparse
import copy
import json
import hashlib
from pathlib import Path
import sys
import numpy as np
import torch
ROOT=Path(__file__).resolve().parents[6]
sys.path.insert(0,str(ROOT/'src/basic_function/inference/models/navrl'))
sys.path.insert(0,str(ROOT/'src/tool/navigation/planner/navrl/ros2_adapter/native/navigation_runner/python'))
from adapter import Predictor
from navrl_observation import encode


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input',type=Path);parser.add_argument('output',type=Path)
    args=parser.parse_args()
    rows=[r for r in map(json.loads,args.input.read_text().splitlines()) if r.get('policy_sample')]
    end=rows[-1]['policy_sample']['state_ns']
    rows=[r for r in rows if end-r['policy_sample']['state_ns']<=30e9]
    if not torch.cuda.is_available():raise RuntimeError('actual CUDA required')
    torch.set_num_threads(2);predictor=Predictor();report={}
    try:
        for clearance in (0.,.45,.75,1.05,'sampled_sphere_045'):
            outputs=[];errors=[]
            for row in rows:
                s=row['policy_sample']
                encoded=encode(s['position'],s['velocity'],s['goal'],s['encoded']['direction'],s['raypoints'],s['obstacles'],detector_ready=True,robot_radius=s['robot_radius'],static_clearance=clearance if isinstance(clearance,float) else 0.)
                if isinstance(clearance,str):
                    # Diagnostic only: spheres around sampled physical hits.
                    # Unobserved surfaces are absent; this is not full grid dilation.
                    relative=np.asarray(s['raypoints'],dtype=np.float32)-np.asarray(s['position'],dtype=np.float32)
                    lengths=np.linalg.norm(relative,axis=1)
                    directions=relative/np.maximum(lengths[:,None],1e-6)
                    hits=relative[lengths<4.-1e-5]
                    distances=np.minimum(lengths,4.)
                    if len(hits):
                        projection=directions@hits.T
                        perpendicular=np.maximum(0.,np.sum(hits*hits,axis=1)[None,:]-projection**2)
                        valid=(perpendicular<=.45**2)&(projection>0)
                        entry=projection-np.sqrt(np.maximum(0.,.45**2-perpendicular))
                        entry=np.where(valid,np.maximum(0.,entry),np.inf)
                        distances=np.minimum(distances,np.min(entry,axis=1))
                    encoded['lidar']=(4.-distances).reshape(36,4).tolist()
                # Keep the exact original state/dynamics, varying only lidar.
                request=copy.deepcopy(s['encoded']);request['lidar']=encoded['lidar']
                velocity=predictor.infer(dict(request_id='clearance-audit',**request))['velocity_world']
                axis=np.array(request['direction']);axis=axis/np.linalg.norm(axis)
                left=np.array([-axis[1],axis[0],0.])
                outputs.append(dict(sequence=row['sequence'],velocity=velocity,forward=float(np.dot(velocity,axis)),left=float(np.dot(velocity,left))))
                recorded_geometry=s.get('policy_static_geometry','radial')
                baseline=((clearance==s.get('policy_static_clearance',0.) and recorded_geometry=='radial') or
                          (clearance=='sampled_sphere_045' and recorded_geometry=='sampled_spheres' and s.get('policy_static_clearance')==.45))
                if baseline:errors.append(max(abs(a-b) for a,b in zip(velocity,s['preferred'])))
            if errors and max(errors)>1e-5:raise AssertionError('baseline did not reproduce')
            report[str(clearance)]=dict(samples=len(outputs),baseline_error=max(errors) if errors else None,mean_forward=float(np.mean([r['forward'] for r in outputs])),mean_left=float(np.mean([r['left'] for r in outputs])),left_over_01=sum(r['left']>.1 for r in outputs),right_over_01=sum(r['left']<-.1 for r in outputs),rows=outputs)
        args.output.write_text(json.dumps(dict(scope=__doc__,input_sha256=hashlib.sha256(args.input.read_bytes()).hexdigest(),metadata=predictor.metadata,variants=report),indent=2)+'\n')
        print(json.dumps({k:{a:b for a,b in v.items() if a!='rows'} for k,v in report.items()},indent=2))
    finally:predictor.close()

if __name__=='__main__':main()
