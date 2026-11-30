"""Render the RMADER flight compose project from the shared pair topology."""
import ipaddress
import json
from xml.etree import ElementTree as ET

import yaml

from prepare import HERE, prepare
from mission.scoring import check_settings

ROOT = HERE.parents[3]
MISSION = "/opt/rmader-aerohub/mission"
BLOCKS_MAP = "/Game/FlyingCPP/Maps/FlyingExampleMap"
RELEASE = ROOT / "deployment/releases/v0.1.1.json"


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def write_dds(path, addresses):
    profiles = ET.Element("profiles", xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles")
    desc = ET.SubElement(ET.SubElement(profiles, "transport_descriptors"), "transport_descriptor")
    ET.SubElement(desc, "transport_id").text = "pair_udp"
    ET.SubElement(desc, "type").text = "UDPv4"
    # Each onboard launch includes several independent ROS participants.
    ET.SubElement(desc, "maxInitialPeersRange").text = "32"
    participant = ET.SubElement(profiles, "participant", profile_name="pair_udp", is_default_profile="true")
    rtps = ET.SubElement(participant, "rtps")
    peers = ET.SubElement(ET.SubElement(rtps, "builtin"), "initialPeersList")
    for address in addresses:
        locator = ET.SubElement(ET.SubElement(peers, "locator"), "udpv4")
        ET.SubElement(locator, "address").text = address
    ET.SubElement(ET.SubElement(rtps, "userTransports"), "transport_id").text = "pair_udp"
    ET.SubElement(rtps, "useBuiltinTransports").text = "false"
    ET.ElementTree(profiles).write(path, xml_declaration=True, encoding="utf-8")


def render(output, scenario, domain, subnet, *, linux_scene_image=None, ground_only=False):
    if subnet is not None and subnet.num_addresses < 10:
        raise ValueError("the six flight services need at least a /28 subnet")
    compose, topology, settings, session = prepare(
        HERE / "swarm.yaml", output, None, domain, subnet,
        station_command=["docker", "compose", "-f", "{output}/compose.yaml", "up", "--no-deps", "station"])
    check_settings(settings)
    release = json.loads(RELEASE.read_bytes())
    board_release = release["images"]["flight_board"]
    board = board_release["registry_reference"].rsplit(":", 1)[0] + "@" + board_release["registry_digest"]
    services = compose["services"]
    (output / "evidence").mkdir()
    members = topology["onboard_computer_vehicles"]
    for member in members:
        i = member["index"]
        vehicle = member["airsim_name"]
        model = settings["Vehicles"][vehicle]
        model.update(SimSysID=200+i, OffboardSysID=240+i, SimCompID=42,
                     VehicleCompID=1, OffboardCompID=1, QgcHostIp="", LogViewerHostIp="")
        port = model["ControlPortRemote"]
        services[f"px4-{i}"] = {
            "image": board, "command": ["vehicle"], "ports": [f"127.0.0.1:{port}:{port}/udp"],
            "environment": {"VEHICLE_NAME": vehicle, "VEHICLE_NAMESPACE": member["name"],
                            "PX4_INSTANCE": str(member["px4_instance"]),
                            "PX4_SYSTEM_ID": str(member["px4_system_id"]),
                            "XRCE_AGENT_PORT": str(member["xrce_agent_port"]),
                            "PX4_PARAM_SENS_GPS0_DELAY": "200", "FLIGHT_BOARD_CAMERAS": "0",
                            "FLIGHT_BOARD_SENSORS": "0"}}
    services["clock"] = {"image": board, "command": ["clock"], "environment": {"VEHICLE_NAME": "Drone0"}}
    services["station"] = {
        "image": topology["onboard_computer_image"], "volumes": ["./evidence:/evidence"],
        "command": ["python3", MISSION + "/run.py", "--settings", "/config/settings.json",
                    "--task-config", MISSION + "/completion.yaml", "--session", session]}
    if scenario == "moving-obstacle":
        services["station"]["command"].append("--crossing-obstacle")
    if ground_only:
        services["station"]["command"].append("--ground-only")
    cidr = ipaddress.IPv4Network(compose["networks"]["default"]["ipam"]["config"][0]["subnet"])
    addresses = [str(cidr.network_address + 2 + i) for i in range(len(services))]
    for (name, service), ip in zip(services.items(), addresses):
        service.update(init=True, pull_policy="never", networks={"default": {"ipv4_address": ip}})
        env = service.setdefault("environment", {})
        env.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY="0",
                   FASTRTPS_DEFAULT_PROFILES_FILE="/config/fastdds.xml")
        if name not in ("drone0", "drone1"):
            # PX4 accepts a numeric simulator address. The live runner resolves this in Docker Desktop.
            env.update(AIRSIM_HOST="${RMADER_SIM_IP:-host.docker.internal}",
                       AIRSIM_RPC_PORT=str(settings["ApiServerPort"]))
            service.setdefault("volumes", []).append("./settings.json:/config/settings.json:ro")
        service["volumes"].append("./fastdds.xml:/config/fastdds.xml:ro")
    if linux_scene_image:
        # Bind only inside the private scene namespace. No host RPC or PX4 ports are published.
        scene_ip = str(cidr.network_address + 2 + len(services))
        settings["LocalHostIp"] = scene_ip
        for member in members:
            vehicle = settings["Vehicles"][member["airsim_name"]]
            px4 = services[f"px4-{member['index']}"]
            vehicle.update(LocalHostIp=scene_ip, ControlIp=px4["networks"]["default"]["ipv4_address"])
            del px4["ports"]
        for service in services.values():
            if "AIRSIM_HOST" in service["environment"]:
                service["environment"]["AIRSIM_HOST"] = scene_ip
        services["scene"] = {
            "image": linux_scene_image, "init": True, "pull_policy": "never",
            "environment": {"NVIDIA_DRIVER_CAPABILITIES": "graphics,utility,compute,display"},
            "entrypoint": ["xvfb-run", "-a", "-s", "-screen 0 1024x768x24 -nolisten tcp",
                           "/opt/blocks/Blocks/Binaries/Linux/Blocks"],
            "command": ["Blocks", BLOCKS_MAP, "-game", "-windowed", "-vulkan", "-NoSound", "-NoSplash",
                        "-ResX=960", "-ResY=680", "-settings=/config/settings.json", "-stdout",
                        "-FullStdOutLogOutput", "-UserDir=/tmp/blocks-user"],
            "networks": {"default": {"ipv4_address": scene_ip}},
            "volumes": ["./settings.json:/config/settings.json:ro"],
            "deploy": {"resources": {"reservations": {"devices": [
                {"driver": "nvidia", "device_ids": ["0"], "capabilities": ["gpu"]}]}}}}
    write_dds(output / "fastdds.xml", addresses)
    write_json(output / "settings.json", settings)
    (output / "compose.yaml").write_text(yaml.safe_dump(compose, sort_keys=False), encoding="utf-8")
    plan = {"scenario": scenario, "session": session, "project": compose["name"],
            "board_image": board, "component_image": topology["onboard_computer_image"],
            "services": list(services), "ros_domain": domain, "ground_only": ground_only}
    if linux_scene_image:
        plan.update(scene_image=linux_scene_image, scene_ip=scene_ip)
    write_json(output / "flight-plan.json", plan)
    return plan, settings
