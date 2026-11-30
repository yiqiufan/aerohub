"""Fetch the pinned wheel and build the self-contained PC candidate."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
from identity import identity

ROOT = Path(__file__).resolve().parents[2]
UPSTREAM = ROOT / 'src/tool/navigation/planner/avoid_mpc/upstream'
REVISION = '04717780ba6f2a0d5f4daaec4d75290e29d627a8'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--download-only', action='store_true')
    args = parser.parse_args()
    actual = subprocess.check_output(['git', '-C', str(UPSTREAM), 'rev-parse', 'HEAD'], text=True).strip()
    if actual != REVISION:
        raise RuntimeError('Initialize the upstream submodule at the parent gitlink before building')
    if subprocess.check_output(['git', '-C', str(UPSTREAM), 'status', '--porcelain'], text=True).strip():
        raise RuntimeError('The locked upstream must be unmodified')
    dependency = json.loads((Path(__file__).parent / 'dependencies.json').read_text())['casadi']
    destination = ROOT / 'artifacts/avoid-mpc/dependencies' / dependency['filename']
    destination.parent.mkdir(parents=True, exist_ok=True)
    if not destination.exists():
        partial = destination.with_suffix('.partial')
        subprocess.run(['curl', '--fail', '--location', '--http1.1', '--retry', '3',
                        '--continue-at', '-', '--output', str(partial), dependency['url']], check=True)
        if hashlib.file_digest(partial.open('rb'), 'sha256').hexdigest() != dependency['sha256']:
            raise RuntimeError('Downloaded wheel checksum mismatch')
        partial.replace(destination)
    if hashlib.file_digest(destination.open('rb'), 'sha256').hexdigest() != dependency['sha256']:
        raise RuntimeError('Wheel checksum mismatch')
    if not args.download_only:
        digest, _ = identity()
        subprocess.run(['docker', 'build', '--build-arg', 'RUNTIME_INPUT_SHA256='+digest, '--tag', 'avoid-mpc:pc-candidate', '--tag', 'avoid-mpc:pc-compute', '--file',
                        'deployment/avoid_mpc/Dockerfile', '.'], cwd=ROOT, check=True)


if __name__ == '__main__':
    main()
