#!/usr/bin/env python3
"""Disarmed simulator/PX4 magnetic audit. Truth is scoring only, never navigation input."""
import argparse
import json
import math
from pathlib import Path
import re
import subprocess
import sys
import time
import numpy as np
ROOT=Path(__file__).resolve().parents[4]
sys.path.insert(0,str(ROOT/'simulator/airsim/sensors'))
from uav_as2_sensor_adapter.rpc import Rpc


def main():
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,required=True);p.add_argument('--reference-query',type=Path,required=True);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    rpc=Rpc('127.0.0.1',args.port,timeout=5);rows=[];seen=set()
    try:
        deadline=time.monotonic()+15
        while len(rows)<80:
            mag=rpc.call('getMagnetometerData','magnetometer','PX4');stamp=mag['time_stamp']
            if stamp not in seen:
                seen.add(stamp);pose=rpc.call('simGetVehiclePose','PX4');q=pose['orientation'];v=np.array([mag['magnetic_field_body'][k] for k in ['x_val','y_val','z_val']]);u=np.array([q[k] for k in ['x_val','y_val','z_val']]);world=v+2*np.cross(u,np.cross(u,v)+q['w_val']*v)
                rows.append(dict(stamp=stamp,body_gauss=v.tolist(),world_gauss=world.tolist(),pose=pose))
            if time.monotonic()>deadline:raise TimeoutError('80 unique magnetic samples not available')
            time.sleep(.025)
        environment=rpc.call('simGetGroundTruthEnvironment','PX4');geo=environment['geo_point']
        reference=json.loads(subprocess.check_output([str(args.reference_query.resolve()),str(geo['latitude']),str(geo['longitude'])],text=True))
        script="""import json,subprocess
from pathlib import Path
p=Path('/tmp/px4-listener')
if not p.exists():p.symlink_to('/opt/px4-gazebo/bin/px4')
rows={}
for topic in ['vehicle_status','sensor_mag','vehicle_magnetometer','vehicle_attitude','estimator_status','estimator_status_flags']:
 r=subprocess.run([str(p),'--instance','80',topic,'-n','1'],capture_output=True,text=True,timeout=6)
 rows[topic]=dict(code=r.returncode,stdout=r.stdout,stderr=r.stderr)
print(json.dumps(rows))
"""
        topics=json.loads(subprocess.check_output(['docker','exec','aerohub-navrl-vehicle','python3','-c',script],text=True))
        status=topics['vehicle_status']['stdout'];assert re.search(r'arming_state:\s+1\b',status),'audit requires physically disarmed vehicle'
        means=np.array([r['world_gauss'] for r in rows]).mean(axis=0);sigma=np.array([r['world_gauss'] for r in rows]).std(axis=0)
        error=means-np.array(reference['field_ned_gauss']);q=rows[-1]['pose']['orientation'];truth_yaw=math.atan2(2*(q['w_val']*q['z_val']+q['x_val']*q['y_val']),1-2*(q['y_val']**2+q['z_val']**2))
        match=re.search(r'\bq:\s*\[([^]]+)\]',topics['vehicle_attitude']['stdout']);assert match,'actual PX4 attitude missing'
        w,x,y,z=[float(v.strip()) for v in match.group(1).split(',')];yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z));heading_error=math.degrees(math.atan2(math.sin(yaw-truth_yaw),math.cos(yaw-truth_yaw)))
        flags=topics['estimator_status_flags']['stdout'];estimator=topics['estimator_status']['stdout']
        fused=bool(re.search(r'cs_mag_(?:3d|hdg):\s+True\b',flags,re.I));disturbed=bool(re.search(r'pre_flt_fail_mag_field_disturbed:\s+True\b',estimator,re.I))
        passed=bool(np.max(np.abs(error))<=.003 and abs(heading_error)<=1. and fused and not disturbed)
        report=dict(scope='actual disarmed AirSim magnetic measurements and PX4 consumption; no flight acceptance',success=passed,disarmed=True,samples=rows,reference=reference,world_mean_gauss=means.tolist(),world_noise_sigma_gauss=sigma.tolist(),world_mean_error_gauss=error.tolist(),heading_error_deg=heading_error,magnetic_fusion_active=fused,magnetic_disturbance=disturbed,px4=topics,thresholds=dict(unique_samples=80,mean_axis_error_gauss=.003,heading_error_deg=1.))
        args.output.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps({k:v for k,v in report.items() if k not in ['samples','px4']},indent=2))
        return 0 if passed else 1
    finally:rpc.close()

if __name__=='__main__':raise SystemExit(main())
