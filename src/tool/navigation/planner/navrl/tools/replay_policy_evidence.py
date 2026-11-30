#!/usr/bin/env python3
"""Replay recorded encoded observations on CUDA; no ROS, motion or new flight claim."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[6]
sys.path.insert(0, str(ROOT/'src/basic_function/inference/models/navrl'))
from adapter import Predictor
import torch


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('evidence', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    source = args.evidence/'calculation.jsonl'
    records = [json.loads(line) for line in source.read_text().splitlines()]
    records = [r for r in records if r.get('policy_sample')]
    if not records or not torch.cuda.is_available():
        raise RuntimeError('requires recorded policy samples and actual CUDA')
    torch.set_num_threads(2)
    predictor = Predictor()
    rows = []
    try:
        if not str(predictor.metadata['device']).startswith('cuda'):
            raise RuntimeError('CPU replay is not accepted')
        for record in records:
            sample = record['policy_sample']
            result = predictor.infer(dict(request_id='replay-'+str(record['sequence']), **sample['encoded']))
            error = max(abs(a-b) for a,b in zip(sample['preferred'], result['velocity_world']))
            rows.append(dict(sequence=record['sequence'],state_ns=sample['state_ns'],
                             position=sample['position'],goal=sample['goal'],
                             recorded=sample['preferred'],replayed=result['velocity_world'],
                             safe=record['velocity'],max_abs_error=error))
        report = dict(scope=__doc__,input_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                      metadata=predictor.metadata,samples=len(rows),
                      max_abs_error=max(r['max_abs_error'] for r in rows),rows=rows)
        args.output.write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps({k:v for k,v in report.items() if k!='rows'},indent=2))
        if report['max_abs_error'] > 1e-5:
            raise AssertionError('saved raw policy output differs from actual CUDA replay')
    finally:
        predictor.close()


if __name__ == '__main__':
    main()
