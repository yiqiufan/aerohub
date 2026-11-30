#!/usr/bin/env python3
"""Partial observed-surface diagnostic; never grants motion or certifies clearance."""
import argparse
import json
from pathlib import Path
import numpy as np


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('depth',type=Path)
    parser.add_argument('--target',nargs=3,type=float,required=True)
    parser.add_argument('--tolerance',type=float,required=True)
    parser.add_argument('--horizontal-fov',type=float,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if not 0<args.horizontal_fov<180 or not np.isfinite(args.target).all() or not np.isfinite(args.tolerance) or args.tolerance<=0:
        parser.error('invalid geometry')
    with np.load(args.depth) as data:
        depth=data['depth'];camera=data['camera_position'];quaternion=data['quaternion_xyzw']
    height,width=depth.shape;v,u=np.indices(depth.shape)
    focal=width/(2*np.tan(np.radians(args.horizontal_fov)/2))
    points=np.stack([depth,(u-width/2)*depth/focal,(v-height/2)*depth/focal],-1)
    q=quaternion[:3];points+=2*np.cross(q,np.cross(q,points)+quaternion[3]*points)
    # Archive camera_position is explicitly ENU; quaternion rotates camera FRD into NED.
    points+=camera[[1,0,2]]*[1,1,-1]
    points=points[...,[1,0,2]].copy();points[...,2]*=-1
    points=points[np.isfinite(depth)&(depth>0)&(depth<30)]
    if len(points)==0:raise ValueError('no usable observed surface')
    target=np.asarray(args.target);candidates=[]
    for dx in np.linspace(-args.tolerance,args.tolerance,25):
        for dy in np.linspace(-args.tolerance,args.tolerance,25):
            point=target+[dx,dy,0];distance=float(np.linalg.norm(point-target))
            if distance>args.tolerance:continue
            candidates.append(dict(point=point.tolist(),goal_distance=distance,
                observed_surface_distance=float(np.linalg.norm(points-point,axis=1).min())))
    report=dict(scope='partial visible raw depth only; unknown/unseen surfaces are not certified free; horizontal candidates only',
                target=target.tolist(),tolerance=args.tolerance,horizontal_fov=args.horizontal_fov,
                best_candidates=sorted(candidates,key=lambda row:-row['observed_surface_distance'])[:10])
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
