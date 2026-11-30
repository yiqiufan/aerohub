#!/usr/bin/env python3
"""Select the recorded migration profile; retain run.py as topology owner."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

APP = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--playground-editor-project', type=Path, required=True)
    parser.add_argument('--magnetic-reference-query', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--prepare-only', action='store_true')
    args = parser.parse_args()
    for path in (args.playground_editor_project, args.magnetic_reference_query):
        if not path.is_file():
            parser.error(f'required local input missing: {path}')
    profile = json.loads((APP / 'acceptance.json').read_text())
    image = profile['image_id']
    # Use the immutable ID directly, so a changed candidate tag cannot select another build.
    found = subprocess.check_output(
        ['docker', 'image', 'inspect', '--format', '{{.Id}}', image], text=True).strip()
    if found != image:
        parser.error('local image identity differs from the recorded acceptance')
    env = dict(os.environ, **profile['environment'], NAVRL_IMAGE=image)
    command = [sys.executable, str(APP / 'run.py'), '--case', 'playground',
               '--playground-section', '3', '--course-speed', '2.0',
               '--map-source', 'lidar', '--map-extent', '150',
               '--map-inflation-size', '0', '0', '0', '--worker-backend', 'host',
               '--playground-editor-project', str(args.playground_editor_project.resolve()),
               '--magnetic-reference-query', str(args.magnetic_reference_query.resolve()),
               '--output', str(args.output.resolve())]
    if args.prepare_only:
        command.append('--prepare-only')
    return subprocess.call(command, env=env)


if __name__ == '__main__':
    raise SystemExit(main())
