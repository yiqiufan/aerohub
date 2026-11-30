"""Inventory recorded edge seeds against an explicitly supplied floor height.

This uses reported planner coordinates only, not a historical map replay.
A point below a floor clearance threshold is a diagnostic, not proof that
MPC executed that point or that this caused a collision.
"""
import argparse
import json
import re
from pathlib import Path


def summarize(folder, floor_z, radius):
    rows = []
    for line in (folder / 'samples.jsonl').read_text().splitlines():
        item = json.loads(line)
        if item.get('kind') != 'status':
            continue
        text = item['status']
        count = re.search(r'edge_candidates=(\d+)', text)
        seed = re.search(r'edge_seed=([^ ]+)', text)
        if not count or int(count[1]) == 0 or not seed:
            continue
        point = [float(v) for v in seed[1].split(',')]
        rows.append({'sim': item['sim'], 'seed': point,
                     'height_above_floor_m': point[2] - floor_z})
    below = [r for r in rows if r['height_above_floor_m'] < radius]
    report = {
        'run': folder.name, 'floor_z_enu_m': floor_z, 'comparison_radius_m': radius,
        'steps_with_reported_last_edge_seed': len(rows),
        'steps_last_seed_below_floor_clearance': len(below),
        'min_seed_height_above_floor_m': min((r['height_above_floor_m'] for r in rows), default=None),
        'first_below_floor_clearance': below[0] if below else None,
        'last_below_floor_clearance': below[-1] if below else None,
        'limitation': 'Only the last outer-iteration seed per reported step. Floor height is caller supplied; not measured clearance to full scene, executed trajectory or collision causality.',
    }
    (folder / 'edge-candidates-review.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--floor-z', type=float, required=True)
    parser.add_argument('--radius', type=float, required=True)
    args = parser.parse_args()
    if args.radius <= 0:
        parser.error('radius must be positive')
    print(json.dumps(summarize(args.folder, args.floor_z, args.radius), indent=2))


if __name__ == '__main__':
    main()
