"""Deterministic build/runtime identity shared by preparation and acceptance."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def inputs():
    directories = [
        'src/tool/navigation/planner/avoid_mpc/ros2_adapter',
        'src/tool/navigation/planner/avoid_mpc/upstream/roswrapper/ros/src/avoid_mpc',
        'src/behavior/follow_reference', 'src/tool/navigation/interfaces',
        'src/tool/system/motion_resource', 'simulator/airsim/sensors',
        'deployment/airsim/config/as2',
    ]
    files = [p for directory in directories for p in (ROOT / directory).rglob('*')
             if p.is_file() and '__pycache__' not in p.parts and p.suffix != '.pyc']
    files += [p for p in (ROOT / 'deployment/avoid_mpc').iterdir()
              if p.is_file() and p.suffix in ('.py', '.json', '.yaml', '.sh')
              and p.name not in ('analyze.py', 'audit_bag.py', 'component.yaml')]
    files += [ROOT / 'deployment/avoid_mpc/Dockerfile',
              ROOT / 'deployment/avoid_mpc/Dockerfile.dockerignore',
              ROOT / 'deployment/airsim/as2/selected_behaviors.launch.py']
    return {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(set(files))}


def identity():
    manifest = inputs()
    digest = hashlib.sha256(json.dumps(manifest, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
    return digest, manifest
