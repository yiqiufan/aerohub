#!/usr/bin/env python3
"""Offline evidence analysis; never a substitute for actual CUDA/flight validation."""
import json,math,bisect,sys
from pathlib import Path
base=Path(sys.argv[1]);samples=[json.loads(x) for x in (base/'calculation.jsonl').read_text().splitlines()];samples=[r for r in samples if r.get('policy_sample')]
states=[json.loads(x) for x in (base/'state.jsonl').read_text().splitlines()];times=[r['stamp'][0]*10**9+r['stamp'][1] for r in states];rows=[]
for row in samples:
 s=row['policy_sample'];p=s['position'];v=s['velocity'];d=[g-a for g,a in zip(s.get('planning_goal',s['goal']),p)];length=math.hypot(*d);axis=s['encoded']['direction'];n=math.hypot(*axis);c,t=axis[0]/n,axis[1]/n
 expected=[(d[0]*c+d[1]*t)/length,(-d[0]*t+d[1]*c)/length,d[2]/length,math.hypot(*d[:2]),d[2],v[0]*c+v[1]*t,-v[0]*t+v[1]*c,v[2]]
 a=max(0,bisect.bisect_left(times,s['state_ns']-100_000_000));b=min(len(times)-1,bisect.bisect_left(times,s['state_ns']+100_000_000));dt=(times[b]-times[a])/1e9
 derivative=[(y-x)/dt for x,y in zip(states[a]['position'],states[b]['position'])] if dt else [0.,0.,0.]
 rows.append(dict(sequence=row['sequence'],position=p,distance=length,goal_state_error=max(abs(x-y) for x,y in zip(expected,s['encoded']['state'])),velocity_derivative_error=math.dist(v,derivative),raw_progress=sum(x*y for x,y in zip(s['preferred'],d))/length,safe_progress=sum(x*y for x,y in zip(row['velocity'],d))/length,preferred=s['preferred'],safe=row['velocity'],state=s['encoded']['state']))
print(json.dumps(rows[-4:],indent=2))
(base/'policy-analysis.json').write_text(json.dumps(dict(scope='offline measured-state/diagnostic analysis, not a new flight',samples=rows),indent=2)+'\n')
