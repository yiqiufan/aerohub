#!/usr/bin/env python3
"""Own an isolated development AirSim/PX4/ROS image + host CUDA worker topology."""
import argparse
import hashlib
import math
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import threading
from urllib.request import ProxyHandler,build_opener
import yaml
ROOT=Path(__file__).resolve().parents[4];APP=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'deployment/airsim/demos/catora_open_field'))
from sim_startup import StartupRelay
sys.path.insert(0,str(ROOT/'simulator/airsim/sensors'))
from uav_as2_sensor_adapter.rpc import Rpc
IMAGE=os.environ.get('NAVRL_IMAGE','aerohub/navrl:pc-candidate');BOARD=os.environ.get('NAVRL_BOARD_IMAGE','flight_board:v0.1.2')
NAMES=['aerohub-navrl-compute','aerohub-navrl-vehicle','aerohub-navrl-clock','aerohub-navrl-mission','aerohub-navrl-worker']
PORTS=dict(rpc=int(os.environ.get('NAVRL_RPC_PORT','44476')),tcp=4886,relay=4986,agent=8966,control_local=15741,control_remote=15781)
def run(args,**kwargs):return subprocess.run(list(map(str,args)),check=True,**kwargs)
def check(args):return subprocess.check_output(list(map(str,args)),text=True,stderr=subprocess.STDOUT)
def docker(name,out,*args):return ['docker','run','--rm','--init','--network','host','--ipc','host','--name',name,'--label','aerohub.navrl.output='+str(out),'-e','NAVRL_SAFETY_AUDIT='+os.environ.get('NAVRL_SAFETY_AUDIT','0'),'-e','NAVRL_EXACT_INFERENCE_CACHE='+os.environ.get('NAVRL_EXACT_INFERENCE_CACHE','0'),'-e','NAVRL_SAFETY_PROFILE='+os.environ.get('NAVRL_SAFETY_PROFILE','native_geometry'),'-e','NAVRL_STATIC_RESPONSE_TIME='+os.environ.get('NAVRL_STATIC_RESPONSE_TIME','0.0'),'-e','NAVRL_STATIC_RESPONSE_TRAJECTORY='+os.environ.get('NAVRL_STATIC_RESPONSE_TRAJECTORY','0'),'-e','NAVRL_ACTION_LIMIT_MPS='+os.environ.get('NAVRL_ACTION_LIMIT_MPS','1.0'),'-e','NAVRL_POLICY_GEOMETRY='+os.environ.get('NAVRL_POLICY_GEOMETRY','radial'),'-e','NAVRL_ARRIVAL_REGION='+os.environ.get('NAVRL_ARRIVAL_REGION','0'),'-e','NAVRL_TIMING_DIAGNOSTICS='+os.environ.get('NAVRL_TIMING_DIAGNOSTICS','0'),'-e','ROS_DOMAIN_ID=186','-e','ROS_LOCALHOST_ONLY=1','-v',str(out)+':/evidence',*args]
def manager(action,out):return [ROOT/'.venv/bin/python',ROOT/'simulator/manager/manager.py',action,'--profile',out/'profile.json','--run-dir',out/'scene']
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,default=ROOT/'log/navrl/simulation')
    parser.add_argument('--magnetic-reference-query',type=Path);parser.add_argument('--playground-editor-project',type=Path);parser.add_argument('--playground-section',type=int,choices=range(1,6));parser.add_argument('--worker-backend',choices=['host','container'],default='host');parser.add_argument('--worker-image',default='aerohub/navrl:worker-candidate')
    parser.add_argument('--diagnostic-magnetic-declination',type=float);parser.add_argument('--diagnostic-goal-offset',type=float,nargs=3)
    parser.add_argument('--prepare-only',action='store_true');parser.add_argument('--course-speed',type=float,default=.5);parser.add_argument('--forest-from-stage2-end',action='store_true')
    parser.add_argument('--map-source',choices=['depth','lidar'],default='depth');parser.add_argument('--case',choices=['normal','cancel','input-loss','timing','policy-forward','policy-approach','geometry-survey','playground'],default='normal');parser.add_argument('--survey-target',nargs=3,type=float);parser.add_argument('--map-extent',type=float,default=20.);parser.add_argument('--map-inflation-size',type=float,nargs=3);args=parser.parse_args();
    if os.environ.get('NAVRL_MAP_HISTORY','1')!='1':parser.error('checked safety requires completed map history with immutable occupied geometry; NAVRL_MAP_HISTORY must be 1')
    if args.diagnostic_magnetic_declination is not None and (not math.isfinite(args.diagnostic_magnetic_declination) or not -180<=args.diagnostic_magnetic_declination<=180):parser.error('invalid diagnostic magnetic declination')
    if args.diagnostic_goal_offset is not None and (not all(math.isfinite(x) for x in args.diagnostic_goal_offset) or abs(math.hypot(*args.diagnostic_goal_offset)-8.)>1e-5 or args.diagnostic_goal_offset[2]!=0):parser.error('diagnostic goal offset must be horizontal and length 8m')
    if not math.isfinite(args.map_extent) or args.map_extent<=0:parser.error('map extent must be positive and finite')
    if args.map_inflation_size is not None and any(not math.isfinite(x) or x<0 for x in args.map_inflation_size):parser.error('map inflation dimensions must be finite and nonnegative')
    if args.playground_editor_project is not None and (args.playground_section is None or not args.playground_editor_project.is_file()):parser.error('editor project requires a valid uproject and playground section')
    if args.case=='playground' and args.playground_section is None:parser.error('playground case requires --playground-section')
    if not math.isfinite(args.course_speed) or not 0<args.course_speed<=2.:parser.error('course speed must be in (0,2] m/s')
    if args.forest_from_stage2_end and args.playground_section!=3:parser.error('stage2-end start requires playground section 3')
    if args.playground_section is not None and args.diagnostic_goal_offset is not None:parser.error('playground uses fixed course goals, not diagnostic goal offsets')
    if args.case=='geometry-survey' and args.survey_target is None:parser.error('geometry-survey requires --survey-target x y z')
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    worker_image=check(['docker','image','inspect','--format','{{.Id}}',args.worker_image]).strip() if args.worker_backend=='container' else None
    selected=[APP,ROOT/'src/behavior/follow_reference_velocity',ROOT/'src/tool/navigation/planner/navrl/ros2_adapter']
    hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for base in selected for p in base.rglob('*') if p.is_file() and not set(p.parts)&{'workspace','__pycache__','build','install','log'}}
    (out/'inputs.json').write_text(json.dumps({'hashes':hashes,'ports':PORTS,'ros_domain':186,'ipc':'host','host_rmem_max':int(Path('/proc/sys/net/core/rmem_max').read_text()),'diagnostic_magnetic_declination':args.diagnostic_magnetic_declination,'diagnostic_goal_offset':args.diagnostic_goal_offset,'arrival_region_enabled':os.environ.get('NAVRL_ARRIVAL_REGION')=='1','diagnostic_px4_sim_time':os.environ.get('NAVRL_PX4_SIM_TIME')=='1','map_source':args.map_source,'requested_map_extent':args.map_extent,'requested_map_inflation_size':args.map_inflation_size,'image':check(['docker','image','inspect','--format','{{.Id}}',IMAGE]).strip(),'worker':args.worker_backend,'worker_image':worker_image,'board_image':check(['docker','image','inspect','--format','{{.Id}}',BOARD]).strip()},indent=2)+'\n')
    settings=json.loads((ROOT/'simulator/airsim/scenarios/super_forest/settings.json').read_text())
    settings['ApiServerPort']=PORTS['rpc'];vehicle=settings['Vehicles']['PX4']
    if args.diagnostic_magnetic_declination is not None:vehicle.setdefault('Parameters',{}).update(EKF2_DECL_TYPE=0,EKF2_MAG_DECL=args.diagnostic_magnetic_declination)
    vehicle.update(TcpPort=PORTS['tcp'],ControlPortLocal=PORTS['control_local'],ControlPortRemote=PORTS['control_remote'])
    vehicle['Sensors'].pop('Lidar',None)
    lidar_profile=yaml.safe_load((APP/'lidar.yaml').read_text()) if args.map_source=='lidar' else None
    if lidar_profile:vehicle['Sensors']['Lidar']=lidar_profile['sensor']
    camera=lidar_profile['camera'] if lidar_profile else dict(width=640,height=480)
    camera_intrinsics=[camera['width']/2.,camera['width']/2.,camera['width']/2.,camera['height']/2.]
    vehicle['Cameras']={'FrontCamera':{'X':.4,'Y':0.,'Z':-.2,'Pitch':0.,'Roll':0.,'Yaw':0.,'CaptureSettings':[{'ImageType':1,'Width':camera['width'],'Height':camera['height'],'FOV_Degrees':90.}]}}
    settings['CameraDefaults']={'CaptureSettings':[]};(out/'settings.json').write_text(json.dumps(settings,indent=2)+'\n')
    px4=json.loads(json.dumps(settings));px4['Vehicles']['PX4']['TcpPort']=PORTS['relay'];(out/'px4-settings.json').write_text(json.dumps(px4,indent=2)+'\n')
    profile={'binary_resource':'airsim_nh','project':'AirSimNH','settings':str(out/'settings.json'),'args':['-windowed','-ResX=960','-ResY=540','-vulkan','-nosound','-NoMouseCapture','-ini:Input:[/Script/Engine.InputSettings]:bCaptureMouseOnLaunch=False,DefaultViewportMouseCaptureMode=NoCapture,bDefaultViewportMouseLock=False,DefaultViewportMouseLockMode=DoNotLock']}
    course=None
    if args.playground_section is not None:
        from playground import configure
        course=configure(settings,profile,args.playground_section,speed=args.course_speed,forest_from_stage2_end=args.forest_from_stage2_end)
        if args.playground_editor_project is not None:
            profile.update(binary_resource='ue4_editor',project=str(args.playground_editor_project.resolve()))
            profile['args']=['/Game/AerohubObstacleCourse','-game',*profile['args']]
        (out/'course.json').write_text(json.dumps(course,indent=2)+'\n')
        (out/'settings.json').write_text(json.dumps(settings,indent=2)+'\n')
        px4=json.loads(json.dumps(settings));px4['Vehicles']['PX4']['TcpPort']=PORTS['relay']
        (out/'px4-settings.json').write_text(json.dumps(px4,indent=2)+'\n')
    (out/'profile.json').write_text(json.dumps(profile,indent=2)+'\n')
    if args.playground_editor_project is not None:
        project=args.playground_editor_project.resolve()
        scene_files=[project,project.parent/'Plugins/AirSim/Binaries/Linux/libUE4Editor-AirSim.so',ROOT/'config/simulator/blocks_obstacle_course.yaml']
        if args.magnetic_reference_query is not None:scene_files.append(args.magnetic_reference_query.resolve())
        scene_hashes={str(path):hashlib.sha256(path.read_bytes()).hexdigest() for path in scene_files}
        (out/'scene-inputs.json').write_text(json.dumps({'mode':'editor-game development candidate','files':scene_hashes,'scope':'selected files on disk; runtime magnetic measurements separately verify model behavior'},indent=2)+'\n')
    (out/'platform.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':{'use_sim_time':True,'fmu_prefix':'/drone0','target_system_id':81,'cmd_freq':50.,'info_freq':20.}}}))
    # Runtime launch loads the baked image profile. Archive that exact profile,
    # so comparing an older image never silently records current checkout values.
    vehicle_profile=yaml.safe_load(check(['docker','run','--rm','--network','none',
        '--entrypoint','cat',IMAGE,'/opt/navrl_app/vehicle.yaml']))
    (out/'vehicle.yaml').write_text(yaml.safe_dump(vehicle_profile))
    for name,file in [('map','map_manager/cfg/map_param.yaml'),('detector','onboard_detector/cfg/dynamic_detector_param.yaml')]:
        content=yaml.safe_load((ROOT/'src/tool/navigation/planner/navrl/ros2_adapter/native'/file).read_text());parameters=next(iter(content.values()))['ros__parameters']
        parameters.update(timing_diagnostics=os.environ.get("NAVRL_TIMING_DIAGNOSTICS")=="1",use_sim_time=True,world_frame='earth',depth_image_topic='/drone0/sensor_measurements/FrontCamera/depth_planar/image',pose_topic='/drone0/self_localization/pose',depth_intrinsics=camera_intrinsics)
        extrinsic=[0.,0.,1.,.4,-1.,0.,0.,0.,0.,-1.,0.,.2,0.,0.,0.,1.]
        if name=='map':parameters.update(body_to_depth_sensor=extrinsic,map_size=[args.map_extent,args.map_extent,6.],local_map_size=[6.,6.,5.])
        else:
            parameters.update(body_to_camera_depth=extrinsic,body_to_camera_color=list(extrinsic))
            if lidar_profile:parameters.update(image_cols=camera['width'],image_rows=camera['height'],depth_skip_pixel=camera['depth_skip_pixel'],depth_filter_margin=camera['depth_filter_margin'])
        if name=='map':
            parameters['completed_history_size']=8
            parameters['robot_size']=args.map_inflation_size if args.map_inflation_size is not None else vehicle_profile['map_inflation_size_m']
            parameters['input_source']='pointcloud' if lidar_profile else 'depth'
            if os.environ.get('NAVRL_MAP_DIAGNOSTICS')=='1':
                parameters.update(diagnostic_capture_directory='/evidence/map-captures',
                                  diagnostic_capture_bounds=[-4.,6.,0.,4.,13.,4.])
            if lidar_profile:
                parameters.update(lidar_profile['map'])
        (out/(name+'.yaml')).write_text(yaml.safe_dump({'/**':{'ros__parameters':parameters}}))
    if args.prepare_only:return
    run(['docker','run','--rm','--network','none',IMAGE,'test','-x','/opt/navrl_ws/install/lib/uav_navrl_tool/navrl_navigation'])
    if args.case not in ['timing','geometry-survey'] and int(Path('/proc/sys/net/core/rmem_max').read_text())<4194304:
        raise RuntimeError('Image DDS requires host rmem_max>=4194304 before receiver startup; see deployment/airsim/config/dds/README.md')
    for name in NAMES:
        if subprocess.run(['docker','container','inspect',name],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode==0:raise RuntimeError('existing owned-name container retained: '+name)
    for key,port in {**PORTS,'worker':18082}.items():
        kind=socket.SOCK_STREAM if key in ['rpc','tcp','relay','worker'] else socket.SOCK_DGRAM
        with socket.socket(socket.AF_INET,kind) as probe:
            if kind==socket.SOCK_STREAM:probe.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
            try:probe.bind(('127.0.0.1',port))
            except OSError as error:raise RuntimeError(f'port unavailable: {key}={port}: {error}') from error
    relay=None;started=[];scene=False;worker=None;worker_log=None;geometry_probe=None;geometry_log=None
    observe_stop=threading.Event();observer=None;lidar_observer=None;events=[];source_probe=None;source_probe_log=None
    try:
        run(manager('start',out)+['--timeout','90']);scene=True
        relay=StartupRelay(('127.0.0.1',PORTS['relay']),('127.0.0.1',PORTS['tcp']))
        for name,role in [(NAMES[1],'vehicle'),(NAMES[2],'clock')]:
            run(docker(name,out,'-d','-e','VEHICLE_NAME=PX4','-e','VEHICLE_NAMESPACE=drone0','-e','PX4_INSTANCE=80','-e','PX4_SYSTEM_ID=81',*(['-e','PX4_PARAM_UXRCE_DDS_SYNCT=0'] if os.environ.get('NAVRL_PX4_SIM_TIME')=='1' else []),'-e','XRCE_AGENT_PORT='+str(PORTS['agent']),'-e','AIRSIM_RPC_PORT='+str(PORTS['rpc']),'-e','FLIGHT_BOARD_CAMERA_RATE_HZ='+str(lidar_profile['camera_rate_hz'] if lidar_profile else 10.),'-e','FLIGHT_BOARD_LIDAR_RATE_HZ='+str(lidar_profile['lidar_poll_rate_hz'] if lidar_profile else 10.),'-e','FLIGHT_BOARD_SENSOR_TIMING_FILE='+('/evidence/sensor-timing.jsonl' if os.environ.get('NAVRL_TIMING_DIAGNOSTICS')=='1' else ''),'-v',str(out/'px4-settings.json')+':/config/settings.json:ro',BOARD,role));started.append(name)
        deadline=time.monotonic()+90
        while 'Ready for takeoff!' not in check(['docker','logs',NAMES[1]]):
            if time.monotonic()>deadline:raise RuntimeError('PX4 preflight timeout')
            time.sleep(.5)
        query="""import subprocess,json
from pathlib import Path
p=Path('/tmp/px4-param')
if not p.exists():p.symlink_to('/opt/px4-gazebo/bin/px4')
assert p.resolve()==Path('/opt/px4-gazebo/bin/px4').resolve()
rows=[]
for key in ['EKF2_MAG_DECL','EKF2_DECL_TYPE','EKF2_MAG_TYPE','EKF2_MAG_CHECK','UXRCE_DDS_SYNCT']:
 r=subprocess.run([str(p),'--instance','80','show',key],capture_output=True,text=True,timeout=4)
 assert r.returncode==0,(key,r.stdout,r.stderr)
 line=next(line for line in r.stdout.splitlines() if key+' [' in line)
 rows.append(dict(parameter=key,value=float(line.rsplit(':',1)[1]),raw=line))
print(json.dumps(rows))
"""
        readback=json.loads(check(['docker','exec',NAMES[1],'python3','-c',query]))
        (out/'px4-magnetic-readback.json').write_text(json.dumps(readback,indent=2)+'\n')
        values={r['parameter']:r['value'] for r in readback}
        if os.environ.get('NAVRL_PX4_SIM_TIME')=='1' and values['UXRCE_DDS_SYNCT']!=0:raise RuntimeError('simulation time synchronization parameter readback mismatch')
        if args.diagnostic_magnetic_declination is not None and (abs(values['EKF2_MAG_DECL']-args.diagnostic_magnetic_declination)>.001 or values['EKF2_DECL_TYPE']!=0 or values['EKF2_MAG_TYPE']!=0 or values['EKF2_MAG_CHECK']!=1):raise RuntimeError('diagnostic magnetic parameter readback mismatch')
        if args.magnetic_reference_query is not None:
            time.sleep(10)
            magnetic=subprocess.run([ROOT/'.venv/bin/python',APP/'verify_magnetic_model.py','--port',str(PORTS['rpc']),'--reference-query',args.magnetic_reference_query.resolve(),'--output',out/'magnetic-validation.json'])
            if magnetic.returncode:
                report=json.loads((out/'magnetic-validation.json').read_text()) if (out/'magnetic-validation.json').exists() else {}
                if report.get('disarmed'):(out/'result.json').write_text(json.dumps(dict(success=False,disarmed=True,scope='disarmed magnetic validation failed'))+'\n')
                raise RuntimeError('magnetic model gate failed before arming')
        model=ROOT/'src/basic_function/inference/models/navrl';worker_log=(out/'worker.log').open('w')
        if args.worker_backend=='host':
            worker=subprocess.Popen([model/'.venv/bin/python','-m','uvicorn','serve:app','--host','127.0.0.1','--port','18082'],cwd=model,env=dict(os.environ,NAVRL_DEVICE='cuda',PYTHONDONTWRITEBYTECODE='1'),stdout=worker_log,stderr=subprocess.STDOUT)
        else:
            # Standard CDI path; no host dependency/source/driver-library bind mounts.
            run(['docker','run','--rm','--init','--network','host','--name',NAMES[4],
                 '--label','aerohub.navrl.output='+str(out),'--device','nvidia.com/gpu=all',
                 '-e','NAVRL_DEVICE=cuda','-e','NAVRL_ACTION_LIMIT_MPS='+os.environ.get('NAVRL_ACTION_LIMIT_MPS','1.0'),'-e','PYTHONDONTWRITEBYTECODE=1','-d',worker_image])
            started.append(NAMES[4])
        opener=build_opener(ProxyHandler({}));deadline=time.monotonic()+30
        while True:
            if worker is not None and worker.poll() is not None:raise RuntimeError('worker exited')
            if args.worker_backend=='container' and check(['docker','inspect','--format','{{.State.Running}}',NAMES[4]]).strip()!='true':raise RuntimeError('worker container exited')
            try:
                with opener.open('http://127.0.0.1:18082/health/ready',timeout=.5) as response:
                    if response.status==200:
                        ready=json.load(response)
                        (out/'worker-ready.json').write_text(json.dumps(ready,indent=2)+'\n')
                        if ready.get('action_limit_mps')!=float(os.environ.get('NAVRL_ACTION_LIMIT_MPS','1.0')):
                            raise RuntimeError('worker action scale does not match deployment')
                        break
            except OSError:pass
            if time.monotonic()>deadline:raise RuntimeError('worker not ready')
            time.sleep(.1)
        def observe():
            rpc=Rpc('127.0.0.1',PORTS['rpc'],timeout=2)
            last_collision=None
            with (out/'simulator-observer.jsonl').open('w',buffering=1) as stream:
                paused_pid=None
                while not observe_stop.is_set():
                    try:
                        phase=json.loads((out/'phase.json').read_text())['phase'] if (out/'phase.json').exists() else 'startup'
                        if (out/'fault-request').exists() and paused_pid is None:
                            processes=json.loads(check(['docker','exec',NAMES[1],'cat','/run/flight_board/state.json']))
                            paused_pid=processes['processes']['sensors']['pid']
                            command=check(['docker','exec',NAMES[1],'cat',f'/proc/{paused_pid}/cmdline'])
                            if 'airsim_sensor_node' not in command:raise RuntimeError('owned sensor identity mismatch')
                            # Supervisor starts the ros2 launcher in its own session.
                            # Stop its entire verified process group, including the
                            # actual node child; stopping only ros2 leaves images live.
                            probe="""import os,signal,json,time
from pathlib import Path
p=PID
assert p>1 and os.getpgid(p)==p
os.killpg(p,signal.SIGSTOP)
for attempt in range(30):
    members=[]
    for d in Path('/proc').iterdir():
        if not d.name.isdigit():continue
        try:fields=(d/'stat').read_text().split(') ')[1].split()
        except (FileNotFoundError,ProcessLookupError):continue
        if int(fields[2])==p:members.append(dict(pid=int(d.name),state=fields[0]))
    if members and all(m['state'] in ['T','t'] for m in members):break
    time.sleep(.01)
print(json.dumps(members))
""".replace('PID',str(paused_pid))
                            members=json.loads(check(['docker','exec',NAMES[1],'python3','-c',probe]))
                            if not members or any(m['state'] not in ['T','t'] for m in members):raise RuntimeError('sensor process group did not stop')
                            (out/'fault-effective.json').write_text(json.dumps({'pid':paused_pid,'members':members,'wall':time.monotonic(),'signal':'STOP','scope':'owned sensor launcher process group; PX4/Agent remain active'})+'\n')
                        if paused_pid and phase=='land' and not (out/'fault-resumed.json').exists():
                            run(['docker','exec',NAMES[1],'python3','-c','import os,signal; p='+str(paused_pid)+'; assert p>1 and os.getpgid(p)==p; os.killpg(p,signal.SIGCONT)'])
                            (out/'fault-resumed.json').write_text(json.dumps({'pid':paused_pid,'wall':time.monotonic()})+'\n')
                        collision=rpc.call('simGetCollisionInfo','PX4')
                        truth=rpc.call('simGetVehiclePose','PX4')
                        record={'phase':phase,'wall':time.monotonic(),'collision':collision,'truth':truth}
                        stream.write(json.dumps(record)+'\n')
                        if collision['has_collided'] and collision['time_stamp']!=last_collision:
                            events.append({'phase':phase,'collision':collision})
                        last_collision=collision['time_stamp']
                    except Exception as error:stream.write(json.dumps({'error':str(error)})+'\n')
                    observe_stop.wait(.2)
        if os.environ.get('NAVRL_MAP_DIAGNOSTICS')=='1':
            def observe_lidar_source():
                # Source pose is diagnostic truth, never published to the planner.
                from uav_as2_sensor_adapter.conversion import lidar_payload
                rpc=Rpc('127.0.0.1',PORTS['rpc'],timeout=2)
                last=None
                try:
                    with (out/'lidar-source-truth.jsonl').open('w',buffering=1) as stream:
                        while not observe_stop.is_set():
                            try:
                                response=rpc.call('getLidarData','Lidar','PX4')
                                stamp=int(response['time_stamp'])
                                if stamp!=last:
                                    payload=lidar_payload(response,'SensorLocalFrame')
                                    stream.write(json.dumps(dict(sensor_ns=stamp,pose=response['pose'],
                                        flu_xyz_sha256=hashlib.sha256(payload).hexdigest(),
                                        point_count=len(payload)//12,wall_ns=time.monotonic_ns()))+'\n')
                                    last=stamp
                            except Exception as error:stream.write(json.dumps(dict(error=str(error),wall_ns=time.monotonic_ns()))+'\n')
                            observe_stop.wait(.025)
                finally:rpc.close()
            lidar_observer=threading.Thread(target=observe_lidar_source);lidar_observer.start()
        observer=threading.Thread(target=observe);observer.start()
        run(docker(NAMES[0],out,'-d','-v',str(out/'motion')+':/motion',IMAGE,'compute'));started.append(NAMES[0]);time.sleep(8)
        with (APP/'verify_speed_configuration.py').open('r') as speed_probe:
            subprocess.run(['docker','exec','-i',NAMES[0],'bash','-lc','source /opt/navrl_ws/install/setup.bash && python3 -'],stdin=speed_probe,check=True)
        if args.case=='timing':
            source_probe_log=(out/'publisher-image-timing.jsonl').open('w')
            with (APP/'image_timing.py').open('r') as source_script:
                source_probe=subprocess.Popen(['docker','exec','-i',NAMES[1],'bash','-c','source /opt/ros/humble/setup.bash; python3 -'],stdin=source_script,stdout=source_probe_log,stderr=subprocess.STDOUT)
        if args.case=='geometry-survey':
            geometry_log=(out/'geometry-survey.log').open('w')
            geometry_probe=subprocess.Popen([ROOT/'.venv/bin/python',APP/'geometry_survey.py','--port',str(PORTS['rpc']),
                '--target',*map(str,args.survey_target),'--output',str(out/'geometry-survey.json')],stdout=geometry_log,stderr=subprocess.STDOUT)
        with (out/'mission.log').open('w') as log:
            mission=subprocess.Popen(docker(NAMES[3],out,'-e','NAVRL_CASE='+args.case,'-e','NAVRL_COURSE='+json.dumps(course),'-e','NAVRL_DIAGNOSTIC_GOAL_OFFSET='+json.dumps(args.diagnostic_goal_offset),IMAGE,'python3','/opt/navrl_app/'+('timing.py' if args.case in ['timing','geometry-survey'] else 'mission.py')),stdout=log,stderr=subprocess.STDOUT)
            deadline=time.monotonic()+5
            while subprocess.run(['docker','container','inspect',NAMES[3]],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode:
                if mission.poll() is not None or time.monotonic()>deadline:raise RuntimeError('mission container unavailable for mount audit')
                time.sleep(.05)
            actual=json.loads(check(['docker','container','inspect',*started,NAMES[3]]))
            audit=[dict(name=c['Name'],image=c['Image'],mounts=c['Mounts'],network=c['HostConfig']['NetworkMode']) for c in actual]
            (out/'container-mounts.json').write_text(json.dumps(audit,indent=2)+'\n')
            for container in audit:
                for mount in container['mounts']:
                    if mount['Type']!='bind' or not Path(mount['Source']).is_relative_to(out):raise RuntimeError('undeclared runtime mount: '+str(mount))
            mission.wait()
        summary=json.loads((out/'result.json').read_text())
        summary['diagnostic_magnetic_declination']=args.diagnostic_magnetic_declination;summary['diagnostic_goal_offset']=args.diagnostic_goal_offset
        if args.diagnostic_magnetic_declination is not None:summary['scope']='diagnostic manual magnetic declination, actual sensors/CUDA/Behavior; not full magnetic model repair or delivery acceptance'
        summary['playground_course']=course
        summary['worker_backend']=args.worker_backend;summary['worker_image']=worker_image
        if args.worker_backend=='container':summary['scope']='development AirSim/PX4 case validation; actual sensors/CUDA/Behavior, self-contained CDI worker image'
        if geometry_probe:
            geometry_probe.wait(timeout=60)
            summary['geometry_probe_returncode']=geometry_probe.returncode
            summary['success']=summary['success'] and geometry_probe.returncode==0
            summary['scope']='disarmed timing and scene geometry diagnostics; no motion/navigation acceptance'
        observe_stop.set();observer.join(timeout=3)
        summary['new_collisions_by_phase']=events
        if any(e['phase']=='navigation' for e in events):summary['success']=False
        temporary=out/'result.json.tmp'
        temporary.write_text(json.dumps(summary,indent=2)+'\n');temporary.replace(out/'result.json')
        if mission.returncode or not summary['success']:raise RuntimeError('mission failed: '+str(summary))
    finally:
        observe_stop.set()
        if observer:observer.join(timeout=3)
        if lidar_observer:lidar_observer.join(timeout=3)
        for name in reversed(started):
            with (out/(name+'.log')).open('w') as log:subprocess.run(['docker','logs',name],stdout=log,stderr=subprocess.STDOUT)
        summary=json.loads((out/'result.json').read_text()) if (out/'result.json').exists() else {}
        if started and not summary.get('disarmed'):
            (out/'RECOVERY_REQUIRED').write_text('Owned runtime retained; inspect actual platform and perform controlled System Land.\n')
            # Relay and worker must remain with this coordinator until recovery.
            print('Recovery required: owned runtime retained',flush=True)
            while True:time.sleep(1)
        for name in reversed(started):subprocess.run(['docker','stop','--time','10',name],stdout=subprocess.DEVNULL)
        if worker:worker.terminate();worker.wait(timeout=10)
        if worker_log:worker_log.close()
        if source_probe:
            source_probe.wait(timeout=5)
            source_probe_log.close()
        if geometry_probe and geometry_probe.poll() is None:
            geometry_probe.terminate();geometry_probe.wait(timeout=5)
        if geometry_log:geometry_log.close()
        if relay:relay.close()
        scene_stop=subprocess.run(manager('stop',out)).returncode if scene else None
        absent={name:subprocess.run(['docker','container','inspect',name],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode!=0 for name in NAMES}
        (out/'cleanup.json').write_text(json.dumps(dict(containers_absent=absent,worker_exited=worker is None or worker.poll() is not None,scene_stop_returncode=scene_stop),indent=2)+'\n')
if __name__=='__main__':main()
