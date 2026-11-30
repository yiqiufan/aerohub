#!/usr/bin/env python3
"""Correlate raw camera acquisition timings with native consumed source epochs."""
import argparse
import json
from pathlib import Path
import re
from summarize_source_timing import stats

parser = argparse.ArgumentParser()
parser.add_argument('directory', type=Path)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
rows = [json.loads(line) for line in (args.directory/'sensor-timing.jsonl').read_text().splitlines()]
images = [r for r in rows if r['kind']=='camera' and r['image_type']==1]
pattern = re.compile(r'NAVRL_SOURCE node=detector phase=accepted source_ns=(\d+) ros_ns=(\d+) wall_ns=(\d+)')
accepted = []
for line in (args.directory/'aerohub-navrl-compute.log').read_text().splitlines():
    m = pattern.search(line)
    if m:
        accepted.append(dict(source_ns=int(m[1]), ros_ns=int(m[2]), wall_ns=int(m[3])))
raw_stamps = {r['stamp_ns'] for r in images}
accepted_stamps = {r['source_ns'] for r in accepted}
worst = sorted(zip(accepted, accepted[1:]), key=lambda pair:pair[1]['source_ns']-pair[0]['source_ns'], reverse=True)[:5]
transport = [r['rpc_transport'] for r in images if 'rpc_transport' in r]
report = dict(rpc_transport={key.replace('_wall_s', '_ms'): stats([r[key]*1000 for r in transport])
                           for key in ('first_byte_wall_s', 'after_first_byte_wall_s', 'decode_wall_s')} if transport else {},
    slowest_rpc_frames=sorted(images, key=lambda r:r['rpc_wall_s'], reverse=True)[:10],
    scope='whole run including startup/recovery; raw RPC wall times do not isolate UE render from server encoding/transport',
    camera_frames=len(images), native_accepted=len(accepted),
    raw_published_not_accepted=len(raw_stamps-accepted_stamps),
    rpc_ms=stats([r['rpc_wall_s']*1000 for r in images]),
    conversion_ms=stats([r['conversion_wall_s']*1000 for r in images]),
    publish_ms=stats([r['publish_wall_s']*1000 for r in images]),
    source_interval_ms=stats([(b['stamp_ns']-a['stamp_ns'])/1e6 for a,b in zip(images,images[1:])]),
    request_start_interval_ms=stats([(b['wall']-a['wall'])*1000 for a,b in zip(images,images[1:])]),
    largest_native_source_gaps=[dict(interval_ms=(b['source_ns']-a['source_ns'])/1e6,
       before=a, after=b,
       raw_frames=[r for r in images if a['source_ns']<=r['stamp_ns']<=b['source_ns']],
       raw_inside_not_accepted=[r['stamp_ns'] for r in images if a['source_ns']<r['stamp_ns']<b['source_ns'] and r['stamp_ns'] not in accepted_stamps])
       for a,b in worst])
args.output.write_text(json.dumps(report,indent=2)+'\n')
