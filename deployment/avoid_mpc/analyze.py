"""Offline evidence summary; uses only the Python standard library."""
import argparse
import gzip
import collections
import csv
import json
import math
import re
from pathlib import Path
import sqlite3
import tempfile
import shutil
from contextlib import contextmanager
import statistics



def quantiles(values):
    if not values:
        return None
    values = sorted(values)
    return {'count': len(values), 'median': statistics.median(values),
            'p95': values[min(len(values)-1, int(.95*len(values)))], 'max': values[-1]}


def analyze(path):
    result = json.loads((path / 'result.json').read_text())
    samples = [json.loads(line) for line in ((path / 'samples.jsonl').read_text() if (path / 'samples.jsonl').exists() else gzip.open(path / 'samples.jsonl.gz', 'rt').read()).splitlines()]
    states = [x for x in samples if x['kind'] == 'state' and x['phase'] == 'navigation']
    summary = {'mission': result, 'navigation_samples': len(states),
               'peak_speed_m_s': max((x['speed'] for x in states), default=None),
               'peak_tilt_rad': max((x['tilt'] for x in states), default=None),
               'source_control_frames': sum(x['kind'] == 'control' for x in samples)}
    if states and result.get('start'):
        summary['peak_altitude_delta_m'] = max(abs(x['p'][2]-result['start'][2]) for x in states)
    phases = sorted({x['phase'] for x in samples if x['kind'] == 'state'})
    summary['phases'] = {}
    for phase in phases:
        rows = [x for x in samples if x['kind'] == 'state' and x['phase'] == phase]
        summary['phases'][phase] = {
            'samples': len(rows), 'peak_speed_m_s': max(x['speed'] for x in rows),
            'peak_tilt_rad': max(x['tilt'] for x in rows),
            'all_finite': all(math.isfinite(v) for x in rows for v in [*x['p'],x['speed'],x['tilt']]),
            'peak_altitude_delta_m': max(abs(x['p'][2]-result['start'][2]) for x in rows) if result.get('start') else None}
    task_states = [x for x in samples if x['kind'] == 'state' and x['phase'] in ('navigation','recovery')]
    tilt_limit=result['task'].get('tilt_limit_rad',.6)
    # Older evidence predates the switch and always enforced the tilt gate.
    tilt_guard=result['task'].get('tilt_guard_enabled',True)
    altitude_guard=result['task'].get('altitude_guard_enabled',True)
    summary['altitude_guard_enabled']=altitude_guard
    summary['samples_over_original_altitude_guard']=sum(abs(x['p'][2]-result['start'][2])>2 or x['p'][2]-result['start'][2]<-1 for x in task_states)
    summary['tilt_guard_enabled']=tilt_guard
    summary['tilt_limit_rad']=tilt_limit
    summary['samples_over_original_0_6rad']=sum(x['tilt']>.6 for x in task_states)
    summary['sampled_task_envelope_passed'] = bool(task_states) and all(
        all(math.isfinite(v) for v in [*x['p'],x['speed'],x['tilt']]) and (not tilt_guard or x['tilt']<=tilt_limit)
        and (not altitude_guard or (-1<=x['p'][2]-result['start'][2]<=2)) for x in task_states)
    summary['task_speed_above_request_samples'] = sum(x['speed']>result['task']['speed_m_s'] for x in task_states)
    mapped = [x for x in samples if x['kind']=='status' and ' near_body=' in x['status']]
    if mapped:
        closest=min(mapped,key=lambda x:float(re.search(r'near_body=([^ ]+)',x['status'])[1]))
        summary['map_evidence']={'solve_diagnostics':len(mapped), 'closest':closest}
    if result['task']['case']=='forest' and states:
        summary['forest_lateral_deviation_m']=max(abs(x['p'][0]-result['start'][0]) for x in states)
    if (path / 'native-timing.csv').exists():
        records = list(csv.DictReader((path / 'native-timing.csv').open()))
        images = [x for x in records if x['event'] == 'image_received']
        summary['image_receipt_age_s'] = quantiles([float(x['ros'])-float(x['source_stamp']) for x in images])
        summary['image_receipt_gap_s'] = quantiles([float(y['ros'])-float(x['ros']) for x,y in zip(images,images[1:])])
        starts = collections.deque()
        durations = []
        for record in records:
            if record['event'] == 'solve_start': starts.append(record)
            if record['event'] == 'solve_end' and starts:
                start = starts.pop(); starts.clear()
                durations.append(float(record['wall'])-float(start['wall']))
        summary['successful_solve_wall_s'] = quantiles(durations)
    counts = collections.Counter()
    # Read exact topic types from the bag rather than guessing PX4 version suffixes.
    for database in list((path / 'rosbag').glob('*.db3*'))+list((path / 'depthbag').glob('*.db3*')):
        if database.suffix not in ('.db3','.gz'):continue
        with recorded_database(database) as connection:
            topics = {i:(name,kind) for i,name,kind in connection.execute('SELECT id,name,type FROM topics')}
            for topic_id,count in connection.execute('SELECT topic_id,count(*) FROM messages GROUP BY topic_id'):
                counts[topics[topic_id][0]] += count
    summary['recorded_topic_counts'] = dict(counts)
    # These counts establish exercised interfaces; normal-navigation acceptance
    # additionally needs the complete matrix, lifecycle and command-value audit.
    summary['status'] = 'partial-evidence-summary'
    (path / 'analysis.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps({k:summary.get(k) for k in ('navigation_samples','peak_speed_m_s','peak_tilt_rad','peak_altitude_delta_m','successful_solve_wall_s')}))


@contextmanager
def recorded_database(database):
    with tempfile.TemporaryDirectory(prefix='avoid-analysis-') as scratch:
        actual=database
        if database.suffix=='.gz':
            actual=Path(scratch)/'bag.db3'
            with gzip.open(database,'rb') as source,actual.open('wb') as target:
                shutil.copyfileobj(source,target)
        connection=sqlite3.connect(actual)
        try:yield connection
        finally:connection.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('evidence',type=Path)
    analyze(parser.parse_args().evidence)


if __name__ == '__main__': main()
