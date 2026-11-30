#!/usr/bin/env python3
"""Run native safety replay in a self-contained image, mounting evidence only."""
import argparse
from pathlib import Path
import shlex
import subprocess


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input',type=Path,help='directory containing calculation.jsonl')
    parser.add_argument('output',type=Path)
    parser.add_argument('--image',required=True,help='exact candidate image with rebuilt safety consumer')
    args=parser.parse_args()
    source=args.input.resolve();output=args.output.resolve()
    if not (source/'calculation.jsonl').is_file():parser.error('missing calculation.jsonl')
    output.mkdir(parents=True,exist_ok=True)
    if (output/'safety-replay.json').exists():parser.error('use a new output directory to preserve previous replay')
    fixture=Path(__file__).with_name('replay_safety_evidence.py').read_text()
    script='''set -e
source /opt/ros/humble/setup.bash
source /opt/navrl_ws/install/setup.bash
export ROS_DOMAIN_ID=187 ROS_LOCALHOST_ONLY=1
ros2 run navigation_runner safe_action_node --ros-args -p time_horizon:=2.0 -p min_height:=0.5 -p max_height:=5.0 -p safety_distance:=0.3 > /output/native-safety.log 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true' EXIT
python3 -c '''+shlex.quote(fixture)+''' /input/calculation.jsonl /output/safety-replay.json
'''
    image_id=subprocess.run(['docker','image','inspect','--format','{{.Id}}',args.image],check=True,capture_output=True,text=True).stdout.strip()
    (output/'image-id.txt').write_text(image_id+'\n')
    result=subprocess.run(['docker','run','--rm','-i','--network','host',
        '-v',str(source)+':/input:ro','-v',str(output)+':/output',
        '--entrypoint','bash',args.image],input=script,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    (output/'safety-replay.log').write_text(result.stdout)
    print(result.stdout[-3000:])
    raise SystemExit(result.returncode)


if __name__=='__main__':main()
