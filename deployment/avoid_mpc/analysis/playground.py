"""Summarize recorded Playground flights without promoting reproduction maturity."""
import argparse
import gzip
import json
import math
import re
from pathlib import Path
import statistics


def summarize(folder):
    result = json.loads((folder / 'result.json').read_text())
    rows = [json.loads(line) for line in ((folder / 'samples.jsonl').read_text() if (folder / 'samples.jsonl').exists() else gzip.open(folder / 'samples.jsonl.gz', 'rt').read()).splitlines()]
    states = [r for r in rows if r['kind'] == 'state' and r['phase'] == 'navigation']
    if not states:
        return {'run': folder.name, 'success': result['success'], 'error': result.get('error'), 'navigation_samples': 0}
    start = result['start']
    target = result['target']
    delta = [b-a for a,b in zip(start,target)]
    length = math.dist(start,target)
    direction = [v/length for v in delta]
    points = [[v-a for v,a in zip(r['p'],start)] for r in states]
    progress = [sum(a*b for a,b in zip(p,direction)) for p in points]
    lateral = [math.sqrt(max(0.,sum(v*v for v in p)-s*s)) for p,s in zip(points,progress)]
    duration = states[-1]['sim'] - states[0]['sim']
    speeds = sorted(r['speed'] for r in states)
    nominal = result['task']['speed_m_s']
    first_hit = next((i for i,r in enumerate(states) if math.dist(r['p'],target)<=.6),None)
    transit = states[:first_hit+1] if first_hit is not None else []
    # State timer samples are approximate and may be irregular. Report counts,
    # not a purported continuous duration fraction or independently measured clearance.
    report = {
        'run': folder.name, 'scene': result['task']['scene'], 'request_m_s': nominal,
        'success': result['success'], 'error': result.get('error'),
        'landed_and_disarmed': result.get('landed_and_disarmed'),
        'distance_error_m': result.get('distance'), 'navigation_samples': len(states),
        'observed_navigation_duration_sim_s': duration,
        'time_to_first_within_0_6m_sim_s': states[first_hit]['sim']-states[0]['sim'] if first_hit is not None else None,
        'transit_median_speed_m_s': statistics.median(r['speed'] for r in transit) if transit else None,
        'sampled_peak_speed_m_s': max(speeds), 'sampled_median_speed_m_s': statistics.median(speeds),
        'sampled_speed_p95_m_s': speeds[min(len(speeds)-1, int(.95*len(speeds)))],
        'samples_at_least_90pct_request': sum(v>=.9*nominal for v in speeds),
        'sampled_max_cross_track_including_vertical_m': max(lateral),
        'sampled_peak_tilt_rad': max(r['tilt'] for r in states),
        'sampled_peak_altitude_delta_m': max(abs(p[2]) for p in points),
        'net_progress_m': progress[-1],
        'effective_progress_m_s_including_stop': (progress[-1]-progress[0])/duration if duration>0 else None,
        'px4_command_count': result.get('px4_command_count'),
        'scope': 'single-run project Playground diagnostic; not paper success-rate reproduction',
    }
    diagnostic_rows=[]
    for row in rows:
        if row['kind']!='status' or ' ref0_dist=' not in row['status']:continue
        fields=dict(re.findall(r'(ref0_dist|edge_queries|edge_candidates|mpc_solves)=([^ ]+)',row['status']))
        diagnostic_rows.append({'sim':row['sim'],**{k:float(v) for k,v in fields.items()}})
    if diagnostic_rows:
        tail=[r for r in diagnostic_rows if r['sim']>=diagnostic_rows[-1]['sim']-30]
        report['planner_diagnostics']={
            'steps':len(diagnostic_rows),
            'scope':'Legacy first-reference edge branch; excludes native EdgeGuide sector queries',
            'steps_querying_edge':sum(r['edge_queries']>0 for r in diagnostic_rows),
            'edge_queries':sum(r['edge_queries'] for r in diagnostic_rows),
            'edge_candidates':sum(r['edge_candidates'] for r in diagnostic_rows),
            'last_30s_steps':len(tail),
            'last_30s_edge_queries':sum(r['edge_queries'] for r in tail),
            'last_30s_ref0_distance_range_m':[min(r['ref0_dist'] for r in tail),max(r['ref0_dist'] for r in tail)],
        }
    escapes=[]
    for row in rows:
        if row['kind']!='status':continue
        fields=dict(re.findall(r'(escape_active|escape_selections)=([0-9]+)',row['status']))
        if fields:escapes.append(fields)
    if escapes:
        report['escape_diagnostics']={
            'reported_steps':len(escapes),
            'steps_with_active_guide':sum(int(r['escape_active']) for r in escapes),
            'max_cumulative_selections':max(int(r['escape_selections']) for r in escapes),
            'scope':'Planner guide selection only; not independent clearance or execution proof',
        }
    if (folder/'analysis.json').exists():
        analysis=json.loads((folder/'analysis.json').read_text())
        for key in ('successful_solve_wall_s','image_receipt_age_s','image_receipt_gap_s','map_evidence'):
            report[key]=analysis.get(key)
    (folder/'playground-summary.json').write_text(json.dumps(report,indent=2)+'\n')
    return report, states, points


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs',nargs='+',type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args()
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,3,figsize=(14,4))
    reports=[]
    for folder in args.runs:
        value=summarize(folder)
        if isinstance(value,dict):reports.append(value);continue
        report,states,points=value;reports.append(report)
        label=f"{folder.name}: {report['request_m_s']:g} m/s"
        times=[r['sim']-states[0]['sim'] for r in states]
        axes[0].plot(times,[r['speed'] for r in states],label=label)
        axes[1].plot([p[1] for p in points],[p[0] for p in points],label=label)
        axes[2].plot(times,[p[2] for p in points],label=label)
    axes[0].set(xlabel='Navigation sim time (s)',ylabel='Measured speed (m/s)')
    axes[1].set(xlabel='Forward / ENU Y (m)',ylabel='Lateral / ENU X (m)')
    axes[2].set(xlabel='Navigation sim time (s)',ylabel='Height change (m)')
    for ax in axes:ax.grid(alpha=.25)
    axes[0].legend(fontsize=7)
    fig.suptitle('Avoid-MPC / our Playground: individual diagnostic runs')
    fig.tight_layout()
    args.output.parent.mkdir(parents=True,exist_ok=True)
    fig.savefig(args.output.with_suffix('.png'),dpi=160)
    args.output.with_suffix('.json').write_text(json.dumps(reports,indent=2)+'\n')
    print(json.dumps([{k:r.get(k) for k in ('run','success','error','sampled_peak_speed_m_s','distance_error_m')} for r in reports],indent=2))


if __name__=='__main__':main()
