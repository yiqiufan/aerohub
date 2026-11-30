#!/usr/bin/env python3
"""Test immutable native map history from a self-contained candidate image."""
import argparse
from pathlib import Path
import shlex
import subprocess


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('evidence',type=Path,help='directory with synthetic fixture map.yaml')
    parser.add_argument('--image',required=True)
    args=parser.parse_args();out=args.evidence.resolve()
    if not (out/'map.yaml').is_file():parser.error('missing fixture map.yaml')
    if (out/'native-history-test.log').exists():parser.error('preserve prior log; use a new evidence directory')
    fixture=Path(__file__).with_name('test_map_history.py').read_text()
    script='''set -e
source /opt/ros/humble/setup.bash
source /opt/navrl_ws/install/setup.bash
# Both fixture and native node are in this container. Use default shared-memory
# transport so the synthetic 640x480 depth is not dropped by host UDP limits.
unset FASTDDS_BUILTIN_TRANSPORTS FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=187 ROS_LOCALHOST_ONLY=1
ros2 run map_manager occupancy_map_node --ros-args --params-file /evidence/map.yaml > /evidence/native-map.log 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true' EXIT
python3 -c '''+shlex.quote(fixture)
    result=subprocess.run(['docker','run','--rm','-i','--network','host','-v',str(out)+':/evidence',
        '--entrypoint','bash',args.image],input=script,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    (out/'native-history-test.log').write_text(result.stdout)
    print(result.stdout[-3000:]);raise SystemExit(result.returncode)

if __name__=='__main__':main()
