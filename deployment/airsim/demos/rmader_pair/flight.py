"""Run a private Blocks/PX4 pair on Windows or a native Linux Docker bridge."""
import argparse
from contextlib import ExitStack
import ipaddress
import json
import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
import sys
import time

from flight_config import BLOCKS_MAP as MAP, HERE, ROOT, MISSION, render, write_json
from deployment.swarm.topology import load_config
from simulator.manager.resources import resolve_resource

def command(args, **kwargs):
    return subprocess.run(args, check=True, stdin=subprocess.DEVNULL, text=True, encoding="utf-8", errors="replace",
                          timeout=kwargs.pop("timeout", 60), **kwargs)


def available_ports(settings):
    ports = [(socket.SOCK_STREAM, settings["ApiServerPort"])]
    for model in settings["Vehicles"].values():
        ports.append((socket.SOCK_STREAM, model["TcpPort"]))
        ports.extend((socket.SOCK_DGRAM, model[key]) for key in ("ControlPortLocal", "ControlPortRemote"))
    for kind, port in ports:
        with socket.socket(socket.AF_INET, kind) as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            sock.bind(("127.0.0.1", port))


def private_project(source, output, editor, moving):
    project = output / "Blocks/Blocks.uproject"
    if source == output or source in output.parents:
        raise ValueError("run directory must be outside the installed Blocks project")
    project.parent.mkdir()
    shutil.copy2(source / "Blocks.uproject", project)
    plugin = Path("Plugins/AirSim")
    for directory in ("Config", "Content", "Binaries", "Source", plugin / "Content", plugin / "Binaries"):
        shutil.copytree(source / directory, project.parent / directory,
                        ignore=shutil.ignore_patterns("*.pdb"))
    shutil.copy2(source / plugin / "AirSim.uplugin", project.parent / plugin)
    # Restrict viewport settings and any map writes to the private copy.
    with (project.parent / "Config/DefaultInput.ini").open("a", encoding="utf-8") as ini:
        ini.write("\n[/Script/Engine.InputSettings]\nbCaptureMouseOnLaunch=False\n"
                  "DefaultViewportMouseCaptureMode=NoCapture\nDefaultViewportMouseLockMode=DoNotLock\n")
    if moving:
        doc = json.loads(project.read_bytes())
        plugins = doc.setdefault("Plugins", [])
        for name in ("PythonScriptPlugin", "EditorScriptingUtilities"):
            entry = next((p for p in plugins if p["Name"] == name), None)
            if entry is None:
                plugins.append({"Name": name, "Enabled": True})
            else:
                entry["Enabled"] = True
        write_json(project, doc)
        with (output / "cube-editor.log").open("w", encoding="utf-8") as log:
            command([str(editor.with_name("UE4Editor-Cmd.exe")), str(project), MAP,
                     f'-ExecutePythonScript="{HERE / "prepare_cube.py"}"', "-unattended", "-NoSound",
                     "-NoSplash", "-stdout"], stdout=log, stderr=subprocess.STDOUT, timeout=180)
        geometry = json.loads((output / "cube-geometry.json").read_bytes())
        if geometry["name"] != "RMaderCrossingCube" or geometry["collision"] != "BlockAllDynamic":
            raise RuntimeError(f"unverified obstacle geometry: {geometry}")
    return project


def start_process(stack, args, log):
    stream = stack.enter_context(log.open("w", encoding="utf-8"))
    process = subprocess.Popen(args, stdout=stream, stderr=subprocess.STDOUT)
    def stop():
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=10)
    stack.callback(stop)
    return process


def wait_for_scene(is_alive, settings, host):
    sys.path.insert(0, str(ROOT / "simulator/airsim/sensors"))
    from uav_as2_sensor_adapter.rpc import Rpc
    deadline = time.monotonic() + 100
    rpc = Rpc(host, settings["ApiServerPort"], timeout=2)
    try:
        while time.monotonic() < deadline:
            if not is_alive():
                raise RuntimeError("Blocks exited during startup, see the scene log")
            try:
                live = json.loads(rpc.call("getSettingsString"))
            except (OSError, RuntimeError):
                time.sleep(.5)
                continue
            if live["Vehicles"] != settings["Vehicles"] or sorted(rpc.call("listVehicles")) != ["Drone0", "Drone1"]:
                raise RuntimeError("private Blocks instance did not load the run's two vehicles")
            return
        raise TimeoutError("private Blocks RPC did not start")
    finally:
        rpc.close()


def gps_readback(compose, output, member):
    # Verify both the runtime parameter and the actual sample age before arming.
    i = member["index"]
    base = [*compose, "exec", "-T", "-w", "/var/lib/flight_board", f"px4-{i}"]
    instance = ["--instance", str(member["px4_instance"])]
    deadline = time.monotonic() + 55
    last = ""
    while time.monotonic() < deadline:
        try:
            param = command([*base, "/opt/px4-gazebo/bin/px4-param", *instance, "show",
                             "SENS_GPS0_DELAY"], capture_output=True, timeout=8).stdout
            sample = command([*base, "/opt/px4-gazebo/bin/px4-listener", *instance,
                              "vehicle_gps_position", "-n", "1"], capture_output=True, timeout=8).stdout
            last = param + sample
            delay = re.search(r"SENS_GPS0_DELAY.*?:\s*([0-9.]+)", param)
            publish = re.search(r"^\s*timestamp:\s*(\d+)", sample, re.MULTILINE)
            acquire = re.search(r"^\s*timestamp_sample:\s*(\d+)", sample, re.MULTILINE)
            if delay and publish and acquire and float(delay[1]) == 200 and int(publish[1])-int(acquire[1]) == 200000:
                (output / f"gps-{i}.log").write_text(last, encoding="utf-8")
                return
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
            last = str(exc) + " " + str(exc.stderr)
        time.sleep(.5)
    (output / f"gps-{i}.log").write_text(last, encoding="utf-8")
    raise RuntimeError(f"px4-{i} GPS delay readback failed")


def live(args, output, plan, settings):
    linux = "scene_image" in plan
    if linux and not sys.platform.startswith("linux"):
        raise RuntimeError("the containerized scene needs a native Linux Docker bridge")
    if not linux and os.name != "nt":
        raise RuntimeError("supply --linux-scene-image for live Linux runs")
    import msgpack  # Required by the shared camera tracker and scene RPC.
    config = load_config(HERE / "swarm.yaml")["airsim"]
    if not linux:
        source = (args.blocks or (resolve_resource(config["scene_resource"]) / config["project"]).parent).resolve()
        editor = (args.editor or resolve_resource("ue4_editor")).resolve()
        if not (source / "Blocks.uproject").is_file() or not editor.is_file():
            raise FileNotFoundError("supply the installed Blocks directory and UE4Editor.exe via resources or --blocks/--editor")
        available_ports(settings)
    compose = ["docker", "compose", "-p", plan["project"], "-f", str(output / "compose.yaml")]
    command([*compose, "config", "--quiet"])
    images = {}
    for role in ("board_image", "component_image", *(["scene_image"] if linux else [])):
        images[role] = command(["docker", "image", "inspect", "--format", "{{.Id}}", plan[role]],
                               capture_output=True).stdout.strip()
    write_json(output / "image-ids.json", images)
    command(["docker", "run", "--rm", "--pull", "never", "--network", "none",
             "-v", f"{output / 'settings.json'}:/config/settings.json:ro", plan["component_image"],
             "python3", MISSION + "/run.py", "--check-task-config", "--settings", "/config/settings.json",
             "--task-config", MISSION + "/completion.yaml"])
    # Desktop forwards host loopback TCP/UDP via its host gateway. PX4 needs the numeric IPv4.
    ip = plan.get("scene_ip")
    if not linux:
        ip = command(["docker", "run", "--rm", "--pull", "never", "--entrypoint", "python3",
                      plan["component_image"], "-c", "import socket; print(socket.gethostbyname('host.docker.internal'))"],
                     capture_output=True).stdout.strip()
    env = dict(os.environ, RMADER_SIM_IP=str(ipaddress.IPv4Address(ip)))
    evidence = output / "evidence"
    camera_file = evidence / "overhead.json"
    with ExitStack() as stack:
        scene_processes = stack.enter_context(ExitStack())
        # Register cleanup before compose up, including a partially started project.
        def down():
            try:
                with (output / "services.log").open("w", encoding="utf-8") as log:
                    command([*compose, "logs", "--no-color"], stdout=log, stderr=subprocess.STDOUT, env=env)
            finally:
                command([*compose, "down", "--timeout", "10"], env=env)
        stack.callback(down)
        if linux:
            command([*compose, "up", "-d", "--no-build", "scene"], env=env)
            def scene_alive():
                return bool(command([*compose, "ps", "--status", "running", "-q", "scene"],
                                    capture_output=True, env=env).stdout.strip())
            host = ip
        else:
            project = private_project(source, output, editor, args.scenario == "moving-obstacle")
            scene = start_process(scene_processes, [str(editor), str(project), MAP, "-game", "-windowed",
                "-ResX=960", "-ResY=680", "-unattended", "-NoSplash", "-NoSound",
                f"-settings={output / 'settings.json'}", f"-abslog={output / 'unreal.log'}"], output / "editor.log")
            def scene_alive():
                return scene.poll() is None
            host = "127.0.0.1"
        wait_for_scene(scene_alive, settings, host)
        if linux:
            logs = command([*compose, "logs", "--no-color", "scene"], capture_output=True).stdout
            if f"Bringing World {MAP}." not in logs:
                raise RuntimeError("could not verify the loaded RMADER Blocks map in the UE startup log")
        command([*compose, "up", "-d", "--no-build",
                 *[s for s in plan["services"] if s not in ("scene", "station")]], env=env)
        members = json.loads((output / "topology.json").read_bytes())["onboard_computer_vehicles"]
        for member in members:
            gps_readback(compose, output, member)
        with (evidence / "graph.json").open("w", encoding="utf-8") as graph:
            command([*compose, "exec", "-T", "drone0", "bash", "/opt/rmader-aerohub/entrypoint.sh",
                     "python3", "/opt/rmader-aerohub/check_graph.py"], stdout=graph, env=env)
        camera = config["camera"]
        tracker = start_process(stack, [sys.executable, str(ROOT / "deployment/swarm/overhead_view.py"),
            "--host", host, "--settings", str(output / "settings.json"), "--state-file", str(camera_file),
            "--camera-name", camera["name"], "--altitude", str(camera["altitude_m"]),
            "--update-hz", str(camera["update_hz"])], output / "overhead.log")
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline and tracker.poll() is None:
            if camera_file.is_file() and json.loads(camera_file.read_bytes()).get("update_count", 0) > 0:
                break
            time.sleep(.2)
        else:
            raise RuntimeError("overhead tracker did not obtain real vehicle poses")
        command([*compose, "up", "-d", "--no-build", "station"], env=env)
        station = command([*compose, "ps", "--all", "--quiet", "station"], capture_output=True, env=env).stdout.strip()
        status = command(["docker", "wait", station], timeout=600, capture_output=True).stdout.strip()
        if tracker.poll() is not None or not scene_alive():
            raise RuntimeError("scene or overhead tracker exited during the run")
        if plan["ground_only"]:
            result = json.loads((evidence / "ground-result.json").read_bytes())
            if (status != "0" or result["status"] != "passed" or result["run_session"] != plan["session"]
                    or result["arm_attempts"] != [] or result["disarmed_action_probe"] != ["rejected", "rejected"]):
                raise RuntimeError("disarmed ground check failed")
            return
        result = json.loads((evidence / "pair-result.json").read_bytes())
        if (status != "0" or result["status"] != "passed" or result["run_session"] != plan["session"]
                or result.get("landed_disarmed") != [0, 1] or not result["score"]["complete"]
                or ("crossing_obstacle" in result) != (args.scenario == "moving-obstacle")):
            raise RuntimeError("flight mission did not pass, see evidence/pair-result.json")
        view = json.loads(camera_file.read_bytes())
        if (not view.get("last_update_unix_s") or time.time()-view["last_update_unix_s"] > 3
                or view.get("max_centroid_displacement_m", 0) <= .1):
            raise RuntimeError("missing live centroid tracking evidence")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", choices=["crossing", "moving-obstacle"])
    parser.add_argument("output", type=Path, help="fresh directory for this run")
    parser.add_argument("--plan-only", action="store_true", help="render config without starting Docker or Blocks")
    parser.add_argument("--ground-only", action="store_true", help="finish after both disarmed PX4/Action checks")
    parser.add_argument("--linux-scene-image", help="local packaged RMADER Blocks image with Xvfb and Vulkan")
    parser.add_argument("--blocks", type=Path, help="installed directory containing Blocks.uproject")
    parser.add_argument("--editor", type=Path, help="UE4Editor.exe")
    parser.add_argument("--domain", type=int, default=83)
    parser.add_argument("--subnet", type=ipaddress.IPv4Network)
    args = parser.parse_args()
    output = args.output.resolve()
    plan, settings = render(output, args.scenario, args.domain, args.subnet,
                            linux_scene_image=args.linux_scene_image, ground_only=args.ground_only)
    if args.plan_only:
        print(output / "flight-plan.json")
        return
    status = {"scenario": args.scenario, "session": plan["session"], "ground_only": args.ground_only, "status": "failed"}
    try:
        live(args, output, plan, settings)
        status["status"] = "passed"
    except BaseException as error:
        status["error"] = repr(error)
        raise
    finally:
        summary = output / ("ground-summary.json" if args.ground_only else "flight-result.json")
        write_json(summary, status)
        print(summary)


if __name__ == "__main__":
    # AeroHub's shared resource loader reads UTF-8 YAML using the process encoding.
    if os.name == "nt" and not sys.flags.utf8_mode:
        raise SystemExit(subprocess.call([sys.executable, "-X", "utf8", "-B", *sys.argv]))
    main()
