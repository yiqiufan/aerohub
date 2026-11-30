#!/usr/bin/env python3
"""Analyze explicit ROS/steady timestamps; logger prefix wall time is not ROS time."""
import argparse
import collections
import json
import re
import statistics
from pathlib import Path


def summary(values):
    values=sorted(values)
    if not values:return dict(count=0)
    return dict(count=len(values),median_ms=statistics.median(values),
                p95_ms=values[int(.95*(len(values)-1))],max_ms=max(values))


def analyze(directory):
    path=directory/'calculation.jsonl'
    rows=list(map(json.loads,path.read_text().splitlines())) if path.exists() else []
    metrics=collections.defaultdict(list);services=collections.defaultdict(list);violations=[]
    for row in rows:
        metrics['source_age_at_publish'].append((row['computed_ns']-row['observation_ns'])/1e6)
        timing=row.get('timing')
        if not timing:continue
        metrics['snapshot_pairing'].append((timing['paired_wall_ns']-timing['began_wall_ns'])/1e6)
        metrics['calculation'].append((timing['published_wall_ns']-timing['paired_wall_ns'])/1e6)
        calls=timing['calls'];metrics['map_calls_per_cycle'].append(sum('raycast_stamped' in c['service'] for c in calls))
        for call in calls:services[call['service']].append(call['wall_ms'])
    for previous,current in zip(rows,rows[1:]):
        gap=(current['computed_ns']-previous['computed_ns'])/1e6
        budget=min(150.,300.-(previous['computed_ns']-previous['observation_ns'])/1e6)
        metrics['publish_ros_gap'].append(gap)
        if gap>budget:
            violations.append(dict(last_sequence=previous['sequence'],next_sequence=current['sequence'],
                gap_ms=gap,remaining_budget_ms=budget,overdue_ms=gap-budget))
    log=directory/'aerohub-navrl-compute.log'
    if not log.exists():log=directory/'partial-compute.log'
    text=log.read_text(errors='replace') if log.exists() else ''
    callbacks=collections.defaultdict(list);sources=collections.defaultdict(dict)
    wall_times=[row['timing']['began_wall_ns'] for row in rows if row.get('timing')]
    end_times=[row['timing']['published_wall_ns'] for row in rows if row.get('timing')]
    low,high=(min(wall_times),max(end_times)) if wall_times else (0,10**30)
    for line in text.splitlines():
        m=re.search(r'NAVRL_TIMING stage=(\S+) elapsed_ms=([\d.]+).*begin_wall_ns=(\d+) end_wall_ns=(\d+)',line)
        if m and low<=int(m[3])<=high:callbacks[m[1]].append(float(m[2]))
        m=re.search(r'NAVRL_SOURCE node=(\S+) phase=(\S+) source_ns=(\d+) ros_ns=(\d+) wall_ns=(\d+)',line)
        if m:
            node,phase,source,ros,wall=m.groups();sources[(node,int(source))][phase]=(int(ros),int(wall))
    source_metrics=collections.defaultdict(list)
    for (node,stamp),phases in sources.items():
        if 'completed' not in phases or not low<=phases['completed'][1]<=high:continue
        for phase,(ros,wall) in phases.items():source_metrics[node+'.'+phase+'_age'].append((ros-stamp)/1e6)
        if all(k in phases for k in ['accepted','begin','completed']):
            source_metrics[node+'.waiting_after_sync'].append((phases['begin'][1]-phases['accepted'][1])/1e6)
            source_metrics[node+'.processing_to_completion'].append((phases['completed'][1]-phases['begin'][1])/1e6)
    return dict(scope='explicit ROS ages and same-host steady durations, not logger prefix timestamps',
        callback_note='callback rows report only measured callbacks >=2ms; statistics are conditional on that filter',
        interval_note='budget violations compare consecutive published commands; EOF is not evaluated as a live stream',
        thresholds_ms=dict(command=150,observation=300,state_and_mode=200,synchronization=50,alignment_budget=120),
        samples=len(rows),metrics={k:summary(v) for k,v in metrics.items() if k!='map_calls_per_cycle'},
        max_map_calls_per_cycle=max(metrics.get('map_calls_per_cycle',[0])),
        services={k:summary(v) for k,v in services.items()},callbacks={k:summary(v) for k,v in callbacks.items()},
        source_stages={k:summary(v) for k,v in source_metrics.items()},
        zero_transport_budget_violations=violations,
        expiry_log=[line for line in text.splitlines() if 'Velocity revoked:' in line])


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('directory',type=Path);args=parser.parse_args()
    report=analyze(args.directory);(args.directory/'timing-analysis.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
