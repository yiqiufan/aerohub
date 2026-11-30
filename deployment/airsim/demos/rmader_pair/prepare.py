"""Render a fresh pair of onboard services and the matching Blocks vehicle settings."""
import argparse
import ipaddress
import json
from pathlib import Path
import sys
import uuid

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[3]))
from deployment.swarm.topology import load_config, render_airsim_settings, resolve_topology


def prepare(config_path, output, network, domain, subnet, *, station_command=None):
    config = load_config(config_path)
    if station_command is not None:
        config["ground_station"] = {"required": True, "placement": "pc", "launch_command": station_command}
    topology = resolve_topology(config)
    members = topology["onboard_computer_vehicles"]
    if topology["deployment_stage"] != "pc_simulation" or len(members) != 2:
        raise ValueError("the RMADER pair profile requires two simulated onboard computers")
    if not 0 <= domain <= 232:
        raise ValueError("ROS domain ID must be in [0,232]")
    settings = render_airsim_settings(config)
    session = uuid.uuid4().hex
    services = {}
    for member in members:
        i = member["index"]
        vehicle = member["name"]
        if vehicle != f"drone{i}" or member["airsim_name"] != f"Drone{i}":
            raise ValueError("this Blocks profile uses droneN ROS namespaces and DroneN simulator names")
        model = settings["Vehicles"][member["airsim_name"]]
        # Rotate the shared topology's horizontal formation onto the Blocks east-west corridor.
        east, north = member["initial_xy_m"]
        model.update(X=north, Y=east, VehicleSysID=member["px4_system_id"], EnableCollisions=True)
        services[vehicle] = {
            "image":topology["onboard_computer_image"], "init":True, "pull_policy":"never",
            "environment":{"ROS_DOMAIN_ID":str(domain), "ROS_LOCALHOST_ONLY":"0"},
            "volumes":["./settings.json:/config/settings.json:ro",f"./claims/{vehicle}:/run/rmader/claims"],
            "command":["ros2","launch","/opt/rmader-aerohub/onboard.launch.py", f"vehicle_index:={i}",
                       f"session:={session}", "settings:=/config/settings.json", "state_dir:=/run/rmader/claims"],
        }
    compose = {"name":"rmader-"+session[:12], "services":services}
    if network:
        compose["networks"] = {"default":{"external":True,"name":network}}
    else:
        slot = int(session[:4],16) % 8192
        cidr = subnet or ipaddress.IPv4Network(f"198.{18 + slot // 4096}.{slot//16 % 256}.{slot%16*16}/28")
        if cidr.num_addresses < len(services)+3:
            raise ValueError("subnet is too small for the configured onboard computers")
        compose["networks"] = {"default":{"ipam":{"config":[{"subnet":str(cidr)}]}}}
    output.mkdir(exist_ok=False, parents=True)
    for vehicle in services:
        (output/"claims"/vehicle).mkdir(parents=True)
    (output/"compose.yaml").write_text(yaml.safe_dump(compose, sort_keys=False),encoding="utf-8")
    for name, value in (("settings",settings), ("topology",topology)):
        (output/f"{name}.json").write_text(json.dumps(value,indent=2)+"\n",encoding="utf-8")
    print(output/"compose.yaml")
    return compose, topology, settings, session


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--config", type=Path, default=HERE/"swarm.yaml")
    networks = parser.add_mutually_exclusive_group()
    networks.add_argument("--network", help="existing Docker network shared with a PC simulation")
    networks.add_argument("--subnet", type=ipaddress.IPv4Network, help="subnet for a new network")
    parser.add_argument("--domain", type=int, default=83)
    args = parser.parse_args()
    prepare(args.config, args.output.resolve(), args.network, args.domain, args.subnet)
