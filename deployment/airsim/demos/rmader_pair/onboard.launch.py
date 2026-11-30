"""One Blocks vehicle's platform, estimator, controller, Behavior, planner and adapter."""
import json
from pathlib import Path
import tempfile
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap


def stack(context):
    args = context.launch_configurations
    vehicles = json.loads(Path(args["settings"]).read_bytes())["Vehicles"]
    ids = list(range(1, len(vehicles)+1))
    i = int(args["vehicle_index"])
    if i+1 not in ids or {f"Drone{j-1}" for j in ids} != set(vehicles):
        raise ValueError("vehicle_index and Drone0..N-1 identities must match the fleet settings")
    if not args["session"].strip():
        raise ValueError("a shared execution session is required")
    model = vehicles[f"Drone{i}"]
    if model["VehicleType"] != "PX4Multirotor" or model["UseSerial"] or model.get("Yaw", 0) != 0:
        raise ValueError("the Blocks odometry bridge requires zero-yaw PX4 SITL vehicles")
    if len({m["VehicleSysID"] for m in vehicles.values()}) != len(vehicles):
        raise ValueError("PX4 system IDs must be unique")
    vehicle, ns = f"drone{i}", f"agent_{i+1}"
    common = {"agent_id": i+1, "execution_session": args["session"], "use_sim_time": True}
    config = Path("/opt/onboard_computer")
    with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", delete=False) as platform:
        yaml.safe_dump({"/**":{"ros__parameters":{"use_sim_time":True, "cmd_freq":50., "info_freq":10.,
            "external_odom":False, "fmu_prefix":"/"+vehicle, "target_system_id":model["VehicleSysID"]}}}, platform)
    roles = [
        ("as2_platform_pixhawk", "pixhawk_launch.py", {"platform_config_file":platform.name}),
        ("as2_state_estimator", "state_estimator_launch.py", {"plugin_name":"raw_odometry",
            "config_file":str(config/"config.yaml"), "plugin_config_file":str(config/"config.yaml")}),
        ("as2_motion_controller", "controller_launch.py", {"plugin_name":"pid_speed_controller",
            "config_file":str(config/"config.yaml"), "plugin_config_file":str(config/"pid_speed_controller.yaml")}),
        ("uav_follow_path_execution", "motion_behaviors.launch.py", {"config_file":str(config/"config.yaml")}),
    ]
    actions = [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
        Path(get_package_share_directory(pkg))/"launch"/file)), launch_arguments={
            "namespace":vehicle,"use_sim_time":"true",**params}.items()) for pkg,file,params in roles]
    actions[-1] = GroupAction(actions=[SetRemap(src=f"FollowPathBehavior:/{vehicle}/self_localization/pose",
        dst=f"/{vehicle}/rmader_execution_pose"), actions[-1]])
    actions += [
        Node(package="rmader_as2_adapter", executable="fleet_odometry", namespace=ns,
             parameters=[{"vehicle":vehicle,"origin_enu":[float(model["Y"]),float(model["X"]),-float(model["Z"])],
                          "use_sim_time":True}]),
        Node(package="rmader_node", executable="planner", namespace=ns, parameters=[{
            **common, "agents_ids":ids, "drone_bbox":[1.24]*3, "v_max":[1.5]*3, "a_max":[2.0]*3,
            "j_max":[4.0]*3, "stalled_peer_detour_sec":3., "bounds.z_min":1.25, "bounds.z_max":4.,
            "alpha":0.25, "beta":0.15}]),
        Node(package="rmader_as2_adapter", executable="online_adapter", namespace=ns,
             parameters=[{**common, "vehicle":vehicle, "execution_state_dir":args["state_dir"],
                          "lead_seconds":0.20}], remappings=[("/tf_static","/rmader_scene/tf_static")]),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("vehicle_index"), DeclareLaunchArgument("settings"),
        DeclareLaunchArgument("session"), DeclareLaunchArgument("state_dir"),
        OpaqueFunction(function=stack)])
