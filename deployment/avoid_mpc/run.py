"""Isolated visible AirSim/PX4 PC acceptance; no runtime source mounts."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import time
import yaml
from identity import identity

ROOT=Path(__file__).resolve().parents[2]
APP=Path(__file__).resolve().parent


def call(command,**kwargs):return subprocess.run(list(map(str,command)),check=True,**kwargs)
def output(command,**kwargs):return subprocess.check_output(list(map(str,command)),text=True,**kwargs)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--case',choices=['short','forest','lateral','cancel','sensor_loss','algorithm_loss'],default='short')
    parser.add_argument('--scene',choices=['open-field','single-obstacle','alternating-gaps','staggered-forest','forest'],default='open-field')
    parser.add_argument('--speed',type=float,default=1.,help='Requested speed, m/s; actual speed is measured')
    parser.add_argument('--altitude-guard',action='store_true',help='Enable preventive altitude abort (1m loss or 2m absolute deviation); disabled in simulation by default')
    parser.add_argument('--tilt-guard',action='store_true',help='Enable task-side tilt abort protection; disabled by default')
    parser.add_argument('--tilt-limit-rad',type=float,default=.6,help='Tilt abort threshold when --tilt-guard is enabled; default 0.6 radians')
    parser.add_argument('--waypoint-clearance',type=float,help='Diagnostic override of original first-reference edge trigger; collision radius is unchanged')
    parser.add_argument('--record-depth',action='store_true',help='Record original depth topic for offline map diagnosis')
    parser.add_argument('--wall-start',choices=['first','second','side'],help='Stationary wall-front start in alternating-gaps; ten simulated seconds of real depth before navigation')
    parser.add_argument('--hud-port',type=int,default=19893,help='Our Playground HUD port; choose a free port for consecutive rounds')
    parser.add_argument('--distance',type=float,help='Forward distance in open-field, at most 30 m')
    parser.add_argument('--compute-image',default='avoid-mpc:pc-compute',help='Immutable compute-role candidate; task uses pc-candidate')
    parser.add_argument('--diagnostic-open',action='store_true',help='Use scene origin for a separate open-area diagnostic; does not replace forest acceptance')
    args=parser.parse_args()
    if not math.isfinite(args.tilt_limit_rad) or not 0 < args.tilt_limit_rad <= math.pi/2:parser.error('--tilt-limit-rad must be finite in (0,pi/2]')
    if args.waypoint_clearance is not None and (not math.isfinite(args.waypoint_clearance) or args.waypoint_clearance<=0):parser.error('--waypoint-clearance must be positive and finite')
    if not 1024<=args.hud_port<=65535 or args.hud_port in (24574,5493,5593):parser.error('invalid or conflicting --hud-port')
    if not math.isfinite(args.speed) or not 0 < args.speed <= 12:parser.error('--speed must be finite in (0,12]')
    if args.distance is not None and (args.scene!='open-field' or not math.isfinite(args.distance) or not 0<args.distance<=30):parser.error('--distance requires open-field and a finite distance in (0,30]')
    if args.diagnostic_open and args.scene!='forest':parser.error('--diagnostic-open applies only to historical forest scene')
    if args.wall_start and (args.scene!='alternating-gaps' or args.case!='short'):parser.error('--wall-start requires alternating-gaps and short case')
    if args.case=='forest' and args.scene!='forest':parser.error('historical --case forest requires --scene forest')
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    if(out/'manifest.json').exists():raise RuntimeError('Choose fresh output directory')
    config=out/'config';config.mkdir()
    names=['aerohub-avoid-mpc-'+name for name in ('vehicle','clock','compute','mission')]
    for name in names:
        if subprocess.run(['docker','inspect',name],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode==0:raise RuntimeError('Owned name already exists: '+name)
    for kind,ports in ((socket.SOCK_STREAM,(24574,5493,5593)+( (args.hud_port,) if args.scene!='forest' else ())),(socket.SOCK_DGRAM,(8973,15843,15883))):
        for port in ports:
            with socket.socket(socket.AF_INET,kind) as sock:
                if kind==socket.SOCK_STREAM:sock.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
                try:sock.bind(('0.0.0.0',port))
                except OSError as exc:raise RuntimeError(f'Task port unavailable: {port} ({kind.name})') from exc
    settings=json.loads((APP/'settings.json').read_text())
    case=None
    if args.scene!='forest':
        case=json.loads((APP/'playground-cases.json').read_text())['cases'][args.scene]
        if args.wall_start:
            case=dict(case)
            station=24.4 if args.wall_start=='second' else 9.4
            case['spawn_ned_m']=[23.+station,-4.8 if args.wall_start=='side' else 0.,0.]
            case['forward_distance_m']=36.5-station
        settings['Vehicles']['PX4'].update(zip(('X','Y','Z'),case['spawn_ned_m']))
    elif args.diagnostic_open:settings['Vehicles']['PX4'].update(X=0.0,Y=0.0)
    (config/'settings.json').write_text(json.dumps(settings,indent=2))
    (config/'display.json').write_text(json.dumps({'enabled':True,'port':args.hud_port}))
    algorithm=yaml.safe_load((APP/'algorithm.yaml').read_text())
    if args.waypoint_clearance is not None:algorithm['/**']['ros__parameters']['waypoint_clearance']=args.waypoint_clearance
    (config/'algorithm.yaml').write_text(yaml.safe_dump(algorithm))
    px4=json.loads(json.dumps(settings));px4['Vehicles']['PX4']['TcpPort']=5593
    (config/'px4-settings.json').write_text(json.dumps(px4,indent=2))
    profile=json.loads((APP/('forest-profile.json' if args.scene=='forest' else 'profile.json')).read_text())
    profile['settings']=str(config/'settings.json')
    if case is not None:profile['project']=case['map']
    scene_identity={'scene':args.scene,'project':profile['project'],'scope':'project Playground diagnostic, not original paper benchmark'}
    if args.scene!='forest':
        sys.path.insert(0,str(ROOT))
        from simulator.manager.resources import resolve_resource
        binary=resolve_resource(profile['binary_resource']).resolve()
        package=binary.parents[4]
        info=json.loads((package/'BUILD-INFO.json').read_text())
        pak=binary.parents[2]/'Content/Paks/Blocks-LinuxNoEditor.pak'
        for file,key in ((binary,'binary_sha256'),(pak,'pak_sha256')):
            actual=hashlib.file_digest(file.open('rb'),'sha256').hexdigest()
            if actual!=info[key]:raise RuntimeError('Playground package identity mismatch: '+str(file))
        scene_identity.update(package_version=info['version'],binary_sha256=info['binary_sha256'],pak_sha256=info['pak_sha256'])
    (out/'scene-identity.json').write_text(json.dumps(scene_identity,indent=2))
    profile['overhead_view']={'primary_view':True,'altitude_m':60.0}
    (out/'profile.json').write_text(json.dumps(profile,indent=2))
    as2=yaml.safe_load((ROOT/'deployment/airsim/config/as2/config.yaml').read_text())
    as2['/**/controller_manager']['ros__parameters'].update(cmd_freq=100.,info_freq=50.)
    (config/'as2.yaml').write_text(yaml.safe_dump(as2))
    (config/'platform.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':{'use_sim_time':True,'cmd_freq':100.,'info_freq':50.,'external_odom':False,'fmu_prefix':'/drone0','target_system_id':83,'max_thrust':15.,'min_thrust':.15}}}))
    task={'algorithm_variant':'native-upstream-baseline','diagnostic_open_area':args.diagnostic_open,'case':args.case,'offset_enu_m':[0.,20. if args.case=='forest' else 4.,0.], 'speed_m_s':args.speed,'timeout_sim_s':180.}
    if case is not None:task['offset_enu_m']=[0.,args.distance if args.distance is not None else case['forward_distance_m'],0.]
    task['altitude_guard_enabled']=args.altitude_guard
    task['tilt_guard_enabled']=args.tilt_guard
    task['tilt_limit_rad']=args.tilt_limit_rad
    task['scene']=args.scene
    task['free_yaw']=True # Unconstrained contract; native preserves original zero heading.
    task['record_depth']=args.record_depth
    if args.wall_start:task.update(wall_start=args.wall_start,stationary_observation_sim_s=10.)
    task['timeout_sim_s']=180.
    if args.case=='lateral':task['offset_enu_m']=[2.,4.,0.]
    (config/'task.json').write_text(json.dumps(task,indent=2))
    sources={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for directory in (APP,ROOT/'src/tool/navigation/planner/avoid_mpc/ros2_adapter',ROOT/'src/behavior/follow_reference',ROOT/'simulator/airsim/sensors',ROOT/'simulator/manager',ROOT/'simulator/airsim/manager',ROOT/'deployment/swarm') for p in directory.rglob('*') if p.is_file() and '__pycache__' not in p.parts}
    inspected={name:json.loads(output(['docker','image','inspect',name]))[0] for name in ('onboard_computer:v0.1.2',args.compute_image,'avoid-mpc:pc-candidate','flight_board:v0.1.0')}
    digest, build_inputs=identity()
    for name in (args.compute_image,'avoid-mpc:pc-candidate'):
        if (inspected[name]['Config'].get('Labels') or {}).get('org.aerohub.runtime-input-sha256')!=digest:
            raise RuntimeError('Runtime inputs changed or image identity missing: prepare the candidate before acceptance: '+name)
    images={name:info['Id'] for name,info in inspected.items()}
    (out/'runtime-inputs.json').write_text(json.dumps({'sha256':digest,'inputs':build_inputs},indent=2))
    (out/'manifest.json').write_text(json.dumps({'case':task,'source_sha256':sources,'runtime_input_sha256':digest,'images':images,'upstream':'04717780ba6f2a0d5f4daaec4d75290e29d627a8','domain':192,'topology':'visible simulator + PX4 board + onboard algorithm/AS2 + separate workstation task','runtime_mounts':'generated config, evidence and motion lease only'},indent=2))
    manager=[sys.executable,ROOT/'simulator/manager/manager.py']
    def scene(action):return manager+[action,'--profile',out/'profile.json','--run-dir',out/'scene']
    started=[];relay=None;mission=None;telemetry=None;scene_started=False;display=None
    common=['docker','run','--rm','--detach','--init','--network','host','--log-opt','max-size=10m','--log-opt','max-file=2','-e','ROS_DOMAIN_ID=192','-e','AIRSIM_RPC_PORT=24574','-e','VEHICLE_NAME=PX4']
    try:
        scene_environment=dict(os.environ)
        if args.scene!='forest':scene_environment['AEROHUB_DISPLAY_CONFIG']=str(config/'display.json')
        call(scene('start')+['--timeout','90'],env=scene_environment);scene_started=True
        stream=(out/'relay.log').open('w')
        relay=subprocess.Popen([sys.executable,ROOT/'deployment/airsim/demos/ipc_control/relay.py','--output',out,'--listen-port','5593','--upstream-port','5493'],stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
        deadline=time.monotonic()+5
        while not(out/'relay.json').exists():
            if relay.poll() is not None or time.monotonic()>deadline:raise RuntimeError('relay startup failed')
            time.sleep(.1)
        call(common+['--name',names[0],'-e','PX4_INSTANCE=82','-e','PX4_SYSTEM_ID=83','-e','XRCE_AGENT_PORT=8973','-e','VEHICLE_NAMESPACE=drone0','-e','FLIGHT_BOARD_CAMERAS=0','-e','FLIGHT_BOARD_SENSORS=0','-v',str(config/'px4-settings.json')+':/config/settings.json:ro','flight_board:v0.1.0','vehicle']);started.append(names[0])
        call(common+['--name',names[1],'flight_board:v0.1.0','clock']);started.append(names[1])
        deadline=time.monotonic()+80
        while 'Ready for takeoff!' not in output(['docker','logs',names[0]],stderr=subprocess.STDOUT):
            if time.monotonic()>deadline:raise RuntimeError('PX4 not ready')
            time.sleep(.25)
        if args.scene!='forest':
            sys.path.insert(0,str(ROOT/'simulator/airsim/sensors'))
            from uav_as2_sensor_adapter.rpc import Rpc
            rpc=Rpc('127.0.0.1',24574,timeout=5)
            marker=case['marker']
            objects=rpc.call('simListSceneObjects',marker+'.*')
            vehicles=rpc.call('listVehicles')
            pose=rpc.call('simGetVehiclePose','PX4')
            (out/'scene-readiness.json').write_text(json.dumps({'marker':marker,'objects':objects,'vehicles':vehicles,'spawn_pose':pose},indent=2))
            if not objects or vehicles!=['PX4']:raise RuntimeError('Unexpected Playground map or vehicle identity')
            rpc.close()
            from simulator.projectairsim.extension_client import ProjectAirSimExtensionClient
            display=ProjectAirSimExtensionClient(port=args.hud_port)
            display.call('SetTitle',text='AVOID-MPC / '+args.scene.upper(),side='left')
            (out/'hud-startup.json').write_text(json.dumps(display.call('GetDisplayState'),indent=2))
            telemetry_script=package/'runtime/simulator/airsim/playground/display_telemetry.py'
            scene_identity['telemetry_sha256']=hashlib.file_digest(telemetry_script.open('rb'),'sha256').hexdigest()
            (out/'scene-identity.json').write_text(json.dumps(scene_identity,indent=2))
            with (out/'display-telemetry.log').open('w') as telemetry_log:
                telemetry=subprocess.Popen([sys.executable,str(telemetry_script),'--rpc-port','24574','--hud-port',str(args.hud_port),'--vehicle','PX4'],stdout=telemetry_log,stderr=subprocess.STDOUT,start_new_session=True)
        preflight=output(['docker','exec',names[0],'/opt/px4-gazebo/bin/px4-listener','--instance','82','vehicle_status','-n','1'],timeout=10)
        (out/'preflight-uorb.txt').write_text(preflight)
        if 'pre_flight_checks_pass: True' not in preflight:raise RuntimeError('PX4 full preflight failed')
        call(common+['--name',names[2],'-e','AS2_BEHAVIORS=takeoff,land','-v',str(config)+':/config:ro','-v',str(out)+':/evidence','-v',str(out/'motion')+':/tmp/aerohub-motion',args.compute_image,'compute']);started.append(names[2])
        # Separate workstation role. Shares only generated config and evidence.
        log=(out/'mission.log').open('w')
        command=['docker','run','--rm','--init','--network','host','--name',names[3],'-e','ROS_DOMAIN_ID=192','-e','AIRSIM_RPC_PORT=24574','-v',str(config)+':/config:ro','-v',str(out)+':/evidence','avoid-mpc:pc-candidate','python3','/opt/avoid-mpc/runtime/mission.py']
        if display is not None:display.call('ControlRun',vehicle_id='PX4',event='start')
        mission=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT);started.append(names[3])
        while mission.poll() is None:
            if(out/'need-hover').exists() and not(out/'hover.json').exists():
                sample=output(['docker','exec',names[0],'/opt/px4-gazebo/bin/px4-listener','--instance','82','vehicle_attitude_setpoint','-n','1'],timeout=10)
                (out/'hover-uorb.txt').write_text(sample)
                match=re.search(r'thrust_body:\s*\[([^\]]+)\]',sample)
                if not match:raise RuntimeError('PX4 hover thrust unavailable')
                thrust=-float(match.group(1).split(',')[2])
                if not .1<thrust<.85:raise RuntimeError('hover calibration out of range')
                (out/'hover.tmp').write_text(json.dumps({'normalized_thrust':thrust,'source':'PX4 vehicle_attitude_setpoint before MPC takeover'}))
                (out/'hover.tmp').replace(out/'hover.json')
            time.sleep(.1)
        log.close()
        if display is not None:
            display.call('ControlRun',vehicle_id='PX4',event='finish')
            (out/'hud-finish.json').write_text(json.dumps(display.call('GetDisplayState'),indent=2))
        if telemetry is not None and telemetry.poll() is not None:raise RuntimeError('Playground telemetry stopped unexpectedly')
        if mission.returncode:raise RuntimeError('Acceptance failed; inspect result.json and mission.log')
    finally:
        result=json.loads((out/'result.json').read_text()) if(out/'result.json').exists() else {}
        safe=(mission is None or result.get('landed_and_disarmed',False))
        if safe:
            if telemetry is not None and telemetry.poll() is None:
                os.killpg(telemetry.pid,signal.SIGTERM);telemetry.wait(timeout=5)
            for name in reversed(started):
                if subprocess.run(['docker','inspect',name],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode==0:
                    with (out/(name+'.docker.log')).open('w') as stream:subprocess.run(['docker','logs',name],stdout=stream,stderr=subprocess.STDOUT)
                    subprocess.run(['docker','stop','--time','15',name],stdout=subprocess.DEVNULL)
            if scene_started:call(scene('stop'))
            if relay is not None and relay.poll() is None:os.killpg(relay.pid,signal.SIGTERM);relay.wait(timeout=5)
            (out/'cleanup.json').write_text(json.dumps({'owned_resources_stopped':True,'confirmed_disarmed':result.get('landed_and_disarmed')}))
        else:print('Recovery unconfirmed: owned resources retained at '+str(out),file=sys.stderr)


if __name__=='__main__':main()
