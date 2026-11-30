"""Owned compute-role processes in the self-contained delivery image."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time


def main():
    out=Path(os.environ.get('AVOID_EVIDENCE','/evidence'))
    out.mkdir(parents=True,exist_ok=True)
    root=Path('/opt/avoid-mpc')
    commands={
        'platform':['ros2','launch','as2_platform_pixhawk','pixhawk_launch.py','namespace:=drone0','platform_config_file:=/config/platform.yaml'],
        'state':['ros2','launch','as2_state_estimator','state_estimator_launch.py','namespace:=drone0','plugin_name:=raw_odometry','use_sim_time:=true','config_file:=/config/as2.yaml','plugin_config_file:=/config/as2.yaml'],
        'controller':['ros2','launch','as2_motion_controller','controller_launch.py','namespace:=drone0','plugin_name:=pid_speed_controller','use_sim_time:=true','config_file:=/config/as2.yaml','plugin_config_file:='+str(root/'config/as2/pid_speed_controller.yaml')],
        'behaviors':['ros2','launch',str(root/'runtime/selected_behaviors.launch.py'),'namespace:=drone0','use_sim_time:=true','config_file:=/config/as2.yaml'],
        'execution':['ros2','launch','uav_follow_reference_acro','external_acro.launch.py','namespace:=drone0','use_sim_time:=true','control_mode:=attitude','output_enabled:=true'],
        'sensors':['ros2','run','uav_as2_sensor_adapter','airsim_sensor_node','--ros-args','-p','settings_file:=/config/settings.json','-p','rpc_port:='+os.environ['AIRSIM_RPC_PORT'],'-p','camera_rate_hz:=15.0','-p','camera_reliable:=true','-p','timing_file:='+str(out/'sensor-timing.jsonl'),'-p','use_sim_time:=true'],
        'algorithm':['ros2','run','uav_avoid_mpc_native','avoid_mpc_node','--ros-args','--params-file','/config/algorithm.yaml','-p','timing_file:='+str(out/'native-timing.csv'),'-p','diagnostic_file:='+str(out/'planner-trace.csv'),'-r','__ns:=/drone0','-p','use_sim_time:=true'],
        'navigation':['ros2','run','uav_avoid_mpc_bridge','navigation','--ros-args','--params-file','/config/algorithm.yaml','-r','__ns:=/drone0','-p','use_sim_time:=true'],
        'record':['ros2','bag','record','--output',str(out/'rosbag'),
            '/clock','/tf','/tf_static','/drone0/self_localization/pose','/drone0/self_localization/twist',
            '/drone0/sensor_measurements/imu/data','/drone0/sensor_measurements/avoid_front/depth_planar/camera_info',
            '/drone0/avoid_mpc/status','/drone0/avoid_mpc/ready','/drone0/external_acro/session',
            '/drone0/external_acro/control','/drone0/controller/info','/drone0/motion_reference/pose','/drone0/motion_reference/thrust',
            '/drone0/actuator_command/pose','/drone0/actuator_command/thrust','/drone0/fmu/in/vehicle_attitude_setpoint_v1'],
    }
    if json.loads(Path('/config/task.json').read_text()).get('record_depth',False):
        # Keep large image callbacks out of the control evidence recorder.
        commands['depth_record']=['ros2','bag','record','--max-bag-size','134217728',
            '--output',str(out/'depthbag'),'/drone0/sensor_measurements/avoid_front/depth_planar/image']
        commands['archive']=['python3',str(root/'runtime/archive_bags.py'),str(out)]
    children=[];stopping=False;faulted=set();stopped_once=set()
    def stop(*_):
        nonlocal stopping
        stopping=True
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    try:
        for name,command in commands.items():
            stream=(out/(name+'.log')).open('w')
            child=subprocess.Popen(command,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
            children.append((name,child,stream))
        while not stopping:
            for index,(name,child,stream) in enumerate(children):
                marker=out/('inject-stop-'+name)
                if marker.exists() and name not in stopped_once:
                    # Only this owned process group; explicit verification fault.
                    os.killpg(child.pid,signal.SIGSTOP);faulted.add(name);stopped_once.add(name)
                    (out/('injected-'+name)).write_text(str(time.monotonic()))
                resume=out/('inject-resume-'+name)
                if resume.exists() and name in faulted:
                    os.killpg(child.pid,signal.SIGCONT);faulted.remove(name)
                    (out/('resumed-'+name)).write_text(str(time.monotonic()))
                restart=out/('inject-restart-'+name)
                restarted=out/('restarted-'+name)
                if restart.exists() and not restarted.exists():
                    if name!='algorithm':raise RuntimeError('Only owned algorithm restart is supported')
                    if name in faulted:os.killpg(child.pid,signal.SIGCONT);faulted.remove(name)
                    os.killpg(child.pid,signal.SIGINT)
                    try:child.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        os.killpg(child.pid,signal.SIGTERM)
                        try:child.wait(timeout=2)
                        except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
                    child=subprocess.Popen(commands[name],stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
                    children[index]=(name,child,stream)
                    restarted.write_text(str(time.monotonic()))
                if child.poll() is not None:
                    raise RuntimeError(name+' exited '+str(child.returncode))
            time.sleep(.1)
    finally:
        for name,child,_ in reversed(children):
            if child.poll() is None:
                if name in faulted:os.killpg(child.pid,signal.SIGCONT)
                os.killpg(child.pid,signal.SIGINT)
        for _,child,stream in reversed(children):
            try:child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid,signal.SIGTERM)
                try:child.wait(timeout=3)
                except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
            stream.close()


if __name__=='__main__':main()
