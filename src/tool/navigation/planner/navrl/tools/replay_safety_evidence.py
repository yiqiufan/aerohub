#!/usr/bin/env python3
"""Actual native checked-service replay of recorded geometry; no flight commands."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import rclpy
from geometry_msgs.msg import Point, Vector3
from navigation_runner.srv import GetSafeActionChecked


def vector(value, cls=Vector3):
    result=cls();result.x,result.y,result.z=map(float,value);return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input',type=Path);parser.add_argument('output',type=Path)
    args=parser.parse_args()
    rows=[json.loads(x) for x in args.input.read_text().splitlines()]
    rows=[r for r in rows if r.get('policy_sample') and 'raypoints' in r['policy_sample']]
    if not rows:raise ValueError('exact stored physical rays required; do not reconstruct from contracted lidar')
    end=rows[-1]['policy_sample']['state_ns']
    rows=[r for r in rows if end-r['policy_sample']['state_ns']<=30e9]
    rclpy.init();node=rclpy.create_node('navrl_offline_safety_replay')
    client=node.create_client(GetSafeActionChecked,'safe_action/get_checked_action')
    report=dict(scope=__doc__+' Counterfactual velocities are local certificates only, not traversable routes.',
                input_sha256=hashlib.sha256(args.input.read_bytes()).hexdigest(),rows=[])
    try:
        if not client.wait_for_service(timeout_sec=15):raise TimeoutError('native safety service unavailable')
        for row in rows:
            sample=row['policy_sample'];axis=sample['encoded']['direction'];norm=math.hypot(*axis[:2])
            forward=[axis[0]/norm,axis[1]/norm,0.];left=[-forward[1],forward[0],0.]
            variants={'recorded':sample['preferred'],'left':[v*.5 for v in left],
                'right':[-v*.5 for v in left],'forward':[v*.5 for v in forward],
                'left_forward':[(a+b)*.5/math.sqrt(2) for a,b in zip(left,forward)]}
            answers={}
            for name,preferred in variants.items():
                req=GetSafeActionChecked.Request();req.agent_position=vector(sample['position'],Point)
                req.agent_velocity=vector(sample['velocity']);req.agent_size=float(sample['robot_radius'])
                req.max_velocity=float(sample['max_speed']);req.rl_velocity=vector(preferred)
                req.laser_points=[float(v) for point in sample['raypoints'] for v in point]
                req.laser_range=4.;req.laser_res=10.
                req.obs_position=[vector(o[:3]) for o in sample['obstacles']]
                req.obs_velocity=[vector(o[3:6]) for o in sample['obstacles']]
                req.obs_size=[vector(o[6:9]) for o in sample['obstacles']]
                future=client.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=3)
                result=future.result() if future.done() else None
                if result is None:raise TimeoutError('safety reply')
                velocity=[result.safe_action.x,result.safe_action.y,result.safe_action.z]
                answers[name]=dict(success=result.success,message=result.message,velocity=velocity,
                    forward_mps=sum(a*b for a,b in zip(velocity,forward)),
                    left_mps=sum(a*b for a,b in zip(velocity,left)))
            original=answers['recorded']
            error=math.dist(original['velocity'],row['velocity'])
            if not original['success'] or error>1e-5:
                raise AssertionError(f'baseline mismatch seq={row["sequence"]} error={error} {original}')
            report['rows'].append(dict(sequence=row['sequence'],baseline_error=error,position=sample['position'],variants=answers))
        report['samples']=len(rows)
        report['max_baseline_error']=max(r['baseline_error'] for r in report['rows'])
        report['variants']={name:dict(success_count=sum(r['variants'][name]['success'] for r in report['rows']),
            mean_forward_mps=sum(r['variants'][name]['forward_mps'] for r in report['rows'])/len(rows),
            mean_left_mps=sum(r['variants'][name]['left_mps'] for r in report['rows'])/len(rows)) for name in variants}
        args.output.write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps({k:v for k,v in report.items() if k!='rows'},indent=2))
    finally:node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
