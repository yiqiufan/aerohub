"""Offline native baseline build/parity in the existing tool image; no flight."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
from identity import identity

ROOT=Path(__file__).resolve().parents[2]

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image',default='avoid-mpc:pc-candidate')
    parser.add_argument('--output',type=Path,default=ROOT/'log/avoid-mpc/baseline-check')
    args=parser.parse_args()
    output=args.output.resolve();output.mkdir(parents=True,exist_ok=True)
    work=ROOT/'src/tool/navigation/planner/avoid_mpc/build/baseline';work.mkdir(parents=True,exist_ok=True)
    digest,inputs=identity()
    image=json.loads(subprocess.check_output(['docker','image','inspect',args.image],text=True))[0]['Id']
    command=['docker','run','--rm','--network','none','--user',f'{os.getuid()}:{os.getgid()}',
             '--entrypoint','/bin/bash','--mount',f'type=bind,src={ROOT},dst=/repo,readonly',
             '--mount',f'type=bind,src={work},dst=/work','--workdir','/work',image,'-lc',
             'source /opt/ros/humble/setup.bash && source /opt/aerostack2_ws/install/setup.bash && '
             'source /opt/avoid-mpc/ws/install/setup.bash && '
             'colcon --log-base /work/log build --base-paths /repo/src/tool/navigation/planner/avoid_mpc/ros2_adapter '
             '--packages-select uav_avoid_mpc_native uav_avoid_mpc_bridge '
             '--build-base /work/build --install-base /work/install --cmake-args -DCMAKE_BUILD_TYPE=Release && '
             'ctest --test-dir /work/build/uav_avoid_mpc_native --output-on-failure && '
             'source /work/install/setup.bash && '
             'python3 /repo/src/tool/navigation/planner/avoid_mpc/ros2_adapter/native/tests/runtime_check.py']
    record={'tool_image_id':image,'runtime_input_sha256':digest,'inputs':inputs,'command':command,
            'scope':'offline build/parity/load only; not simulator or flight acceptance'}
    with (output/'build.log').open('w') as log:
        result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT)
    final_digest,_=identity()
    record.update(returncode=result.returncode,inputs_unchanged=final_digest==digest,
                  log_sha256=hashlib.sha256((output/'build.log').read_bytes()).hexdigest())
    (output/'result.json').write_text(json.dumps(record,indent=2)+'\n')
    print((output/'build.log').read_text())
    if result.returncode or final_digest!=digest:
        raise SystemExit(result.returncode or 1)

if __name__=='__main__':main()
