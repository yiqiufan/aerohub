#!/usr/bin/env python3
"""Separate recorded source cadence, callback scheduling and completion costs."""
import argparse
import json
from pathlib import Path
import re


def stats(values):
    values = sorted(values)
    if not values:
        return {'count': 0}
    return dict(count=len(values), p50=values[len(values)//2],
                p95=values[min(len(values)-1, int(len(values)*.95))],
                maximum=values[-1])


def summarize(path):
    pattern = re.compile(r'NAVRL_SOURCE node=(\w+) phase=(\w+) source_ns=(\d+) ros_ns=(\d+) wall_ns=(\d+) revision=(\d+)')
    events = {}
    for line in path.read_text().splitlines():
        match = pattern.search(line)
        if match:
            node, phase, source, ros, wall, revision = match.groups()
            events.setdefault(node, []).append(dict(phase=phase, source=int(source),
                ros=int(ros), wall=int(wall), revision=int(revision)))
    result = {}
    for node, rows in events.items():
        accepted = [r for r in rows if r['phase']=='accepted']
        by_source = {r['source']: r for r in accepted}
        pairs = [(by_source[r['source']], r) for r in rows
                 if r['phase']=='completed' and r['source'] in by_source]
        result[node] = dict(
            source_interval_ms=stats([(b['source']-a['source'])/1e6 for a,b in zip(accepted, accepted[1:])]),
            accepted_wall_interval_ms=stats([(b['wall']-a['wall'])/1e6 for a,b in zip(accepted, accepted[1:])]),
            accepted_source_age_ms=stats([(r['ros']-r['source'])/1e6 for r in accepted]),
            accepted_to_completed_wall_ms=stats([(b['wall']-a['wall'])/1e6 for a,b in pairs]),
            completed_source_age_ms=stats([(b['ros']-b['source'])/1e6 for _,b in pairs]))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('log', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.write_text(json.dumps(dict(input=str(args.log),
        scope='whole recorded run; startup and recovery included; not flight acceptance',
        nodes=summarize(args.log)), indent=2)+'\n')
