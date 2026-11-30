"""One managed control ingress. Native takeoff/land only; other Behaviors absent."""
import os
import yaml
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction,IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node,SetRemap

APP=Path('/opt/navrl_app')
def include(package,name,**args):
    path=Path(get_package_share_directory(package))/'launch'/name
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),launch_arguments=args.items())
def generate_launch_description():
    config=str(APP/'as2/config.yaml');namespace='drone0'
    vehicle=yaml.safe_load((APP/'vehicle.yaml').read_text())
    map_parameters=yaml.safe_load(Path('/evidence/map.yaml').read_text())['/**']['ros__parameters']
    course_path=Path('/evidence/course.json')
    import json
    execution_limit=max(1.,float(json.loads(course_path.read_text())['speed_limit_m_s'])) if course_path.exists() else 1.
    base={'namespace':namespace,'config_file':config,'use_sim_time':'true'}
    controller=GroupAction(actions=[
        SetRemap(src='controller/set_control_mode',dst='execution/controller/set_control_mode'),
        *[SetRemap(src='motion_reference/'+kind,dst='execution/accepted/motion_reference/'+kind) for kind in ['pose','twist']],
        *[SetRemap(src='motion_reference/'+kind,dst='execution/disconnected/'+kind) for kind in ['trajectory','thrust']],
        include('as2_motion_controller','controller_launch.py',**base,plugin_name='pid_speed_controller',
                plugin_config_file=str(APP/'as2/pid_speed_controller.yaml'))])
    native=GroupAction(actions=[
        SetRemap(src='controller/set_control_mode',dst='execution/system/controller/set_control_mode'),
        *[SetRemap(src='motion_reference/'+kind,dst='execution/system/motion_reference/'+kind) for kind in ['pose','twist']],
        *[Node(package='as2_behaviors_motion',executable=kind+'_behavior_node',namespace=namespace,
            parameters=[str(Path(get_package_share_directory('as2_behaviors_motion'))/(kind+'_behavior/config/config_default.yaml')),config,{'use_sim_time':True,'plugin_name':plugin}],output='screen')
          for kind,plugin in [('takeoff','takeoff_plugin_position'),('land','land_plugin_speed')]]])
    return LaunchDescription([
        include('as2_platform_pixhawk','pixhawk_launch.py',namespace=namespace,platform_config_file='/evidence/platform.yaml'),
        include('as2_state_estimator','state_estimator_launch.py',**base,plugin_name='raw_odometry'),
        controller,native,
        Node(package='uav_follow_reference_velocity',executable='execution_authority.py',namespace=namespace,
            parameters=[{'use_sim_time':True,'output_enabled':True,'native_system_enabled':True,
                         'max_speed':execution_limit,'velocity_frame':'drone0/base_link','allowed_owners':['/drone0/FollowReferenceBehavior']}],output='screen'),
        Node(package='uav_follow_reference_velocity',executable='follow_reference_velocity_node',namespace=namespace,
            parameters=[str(Path(get_package_share_directory('uav_follow_reference_velocity'))/'config/external_velocity.yaml'),
                        {'use_sim_time':True,'external_velocity.output_enabled':True,'external_velocity.max_speed':execution_limit,
                         **{'follow_reference_max_speed_'+axis:execution_limit for axis in 'xyz'}}],output='screen'),
        Node(package='uav_system_tool',executable='system_tool',namespace=namespace,parameters=[{'use_sim_time':True}],output='screen'),
        Node(package='uav_inference',executable='navrl_node',namespace=namespace,
             parameters=[{'use_sim_time':True,'endpoint':'http://127.0.0.1:18082','action_limit_mps':float(os.environ.get('NAVRL_ACTION_LIMIT_MPS','1.0'))}],output='screen'),
        Node(package='uav_navrl_tool',executable='navrl_navigation',namespace=namespace,
             parameters=[{'use_sim_time':True,'output_enabled':True,'planning_frame':'earth','action_limit_mps':float(os.environ.get('NAVRL_ACTION_LIMIT_MPS','1.0')),'map_history_enabled':map_parameters.get('completed_history_size',0)>0,'independent_perception_sources':map_parameters.get('input_source','depth')=='pointcloud','robot_radius':vehicle['robot_radius_m'],'policy_static_geometry':os.environ.get('NAVRL_POLICY_GEOMETRY','radial'),'policy_static_clearance':vehicle.get('policy_static_clearance_m',0.),'safety_distance':vehicle['safety_distance_m'],'arrival_region_enabled':os.environ.get('NAVRL_ARRIVAL_REGION')=='1','exact_inference_cache_enabled':os.environ.get('NAVRL_EXACT_INFERENCE_CACHE')=='1','timing_diagnostics':os.environ.get('NAVRL_TIMING_DIAGNOSTICS')=='1'}],output='screen'),
        Node(package='map_manager',executable='occupancy_map_node',namespace=namespace,parameters=['/evidence/map.yaml'],output='screen'),
        Node(package='onboard_detector',executable='dynamic_detector_node',namespace=namespace,parameters=['/evidence/detector.yaml'],output='screen'),
        Node(package='navigation_runner',executable='safe_action_node',namespace=namespace,
             parameters=[{'use_sim_time':True,'world_frame':'earth','safety_profile':os.environ.get('NAVRL_SAFETY_PROFILE','native_geometry'),'static_response_time':float(os.environ.get('NAVRL_STATIC_RESPONSE_TIME','0.0')),'static_response_trajectory':os.environ.get('NAVRL_STATIC_RESPONSE_TRAJECTORY','0')=='1','time_horizon':2.,'min_height':.5,'max_height':5.,'safety_distance':vehicle['safety_distance_m']}],output='screen')])
