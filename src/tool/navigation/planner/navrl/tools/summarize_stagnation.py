#!/usr/bin/env python3
"""Summarize recorded policy stages; offline evidence, never motion input."""
import argparse
import hashlib
import json
import math
from pathlib import Path


def summarize(path, seconds):
    samples = []
    with path.open() as stream:
        for line in stream:
            row = json.loads(line)
            if row.get('policy_sample'):
                samples.append(row)
    if not samples:
        raise ValueError('no recorded policy samples')
    end = samples[-1]['policy_sample']['state_ns']
    rows = [r for r in samples if end-r['policy_sample']['state_ns'] <= seconds*1e9]
    axis = rows[0]['policy_sample']['encoded']['direction']
    norm = math.hypot(*axis[:2])
    forward = [axis[0]/norm, axis[1]/norm, 0.]
    left = [-forward[1], forward[0], 0.]
    dot = lambda a, b: sum(x*y for x, y in zip(a, b))
    position = [r['policy_sample']['position'] for r in rows]
    stage = {}
    for name, vectors in (
            ('raw', [r['policy_sample']['preferred'] for r in rows]),
            ('safe', [r['velocity'] for r in rows]),
            ('measured', [r['policy_sample']['velocity'] for r in rows])):
        longitudinal = [dot(v, forward) for v in vectors]
        lateral = [dot(v, left) for v in vectors]
        stage[name] = dict(mean_forward_mps=sum(longitudinal)/len(rows),
            mean_left_mps=sum(lateral)/len(rows),
            forward_positive_count=sum(v>.05 for v in longitudinal),
            forward_negative_count=sum(v<-.05 for v in longitudinal),
            lateral_over_01_count=sum(abs(v)>.1 for v in lateral))
    exact = sum(math.dist(r['policy_sample']['preferred'], r['velocity']) < 1e-6 for r in rows)
    ranges = [[4-r['policy_sample']['encoded']['lidar'][h][1] for r in rows] for h in range(36)]
    return dict(scope='Recorded real flight policy samples; no new flight or causal proof.',
        input_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        requested_window_s=seconds, actual_window_s=(end-rows[0]['policy_sample']['state_ns'])/1e9,
        samples=len(rows), source_start_ns=rows[0]['policy_sample']['state_ns'], source_end_ns=end,
        position_min=[min(p[i] for p in position) for i in range(3)],
        position_max=[max(p[i] for p in position) for i in range(3)],
        forward_position_span_m=max(dot(p,forward) for p in position)-min(dot(p,forward) for p in position),
        left_position_span_m=max(dot(p,left) for p in position)-min(dot(p,left) for p in position),
        stages=stage, unchanged_safety_samples=exact,
        horizontal_v1_mean_range_m=[sum(values)/len(values) for values in ranges],
        dynamic_nonempty_samples=sum(any(any(v!=0 for v in obs) for obs in r['policy_sample']['encoded']['dynamic_obstacle']) for r in rows))


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--seconds',type=float,default=30.)
    args=parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds<=0:
        parser.error('seconds must be finite and positive')
    report=summarize(args.input,args.seconds)
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
