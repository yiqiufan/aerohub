#!/usr/bin/env python3
"""Run the CabinLake umbrella episode against the AirHunt real-flight execution side.

Repo-ized from the M2 flight-day script (server /data/wjb/airhunt-m2/m2-run-launch.py,
green run evidence /data/wjb/airhunt-m2/evidence/m2-flight2-55739bcb/):

  * ROOT now points at the catalog repo's AirHunt upstream submodule checkout
    (AIRHUNT_REPO_ROOT/src/tool/navigation/planner/airhunt/upstream) instead of
    the loose /data/wjb/AirHunt unpack tree;
  * the ROS1 catkin workspace, runtime env, asset dir and AirSimNH binary are
    environment driven (AIRHUNT_WS / AIRHUNT_ASSETS / AIRHUNT_AIRSIM_BIN);
  * 单场景统一：不再启动 CabinLake ghost，感知相机直接读飞行 sim（AirSimNH
    45471）机身上的相机；sensor_bridge 不再做位姿投影。
  * the planner roslaunch passes odom_feed:=true (plus explicit tcp/self_test/
    world_origin_z/world_yaw_offset) so pos_cmd_relay feeds AS2 truth back to
    /simulator/odom instead of echoing commands; the K12 origin spell is
    unchanged: init_x:=y init_y:=x init_z:=-z init_yaw:=pi/2-yaw;
  * the recording safety timeout defaults to 360 s so it outlasts the proxy
    mission_timeout (300 s);
  * DASHSCOPE_API_KEY is required (real perception closed loop);
  * M2_INIT_* env overrides (exported by airhunt_flight.sh for the proxy) are
    cross-checked against the episode-computed origin so proxy and relay
    cannot drift apart.

Environment / roscore / perception / recording / planner chain, output layout
and final camera capture are identical to the validated M2 script.
"""

import argparse, datetime, json, math, os, signal, socket, subprocess, time
from pathlib import Path
import airsim
import cv2
import numpy as np
from omegaconf import OmegaConf

REPO_ROOT = Path(os.environ.get(
    "AIRHUNT_REPO_ROOT", "/data/wjb/aerohub-pc-skill-rule-catalog"))
ROOT = REPO_ROOT / "src/tool/navigation/planner/airhunt/upstream"
WS = Path(os.environ.get("AIRHUNT_WS", "/data/wjb/airhunt-ws"))
ASSETS = Path(os.environ.get("AIRHUNT_ASSETS", "/data/wjb/airhunt-assets"))
# 单场景统一：不再启动 CabinLake ghost；飞行 sim（AirSimNH :45471）由 airhunt_flight.sh Phase A 启动。


def listening(port):
    with socket.socket() as s:
        return s.connect_ex(("127.0.0.1", port)) == 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=int, default=360)
    args = parser.parse_args()
    if listening(11311):
        raise SystemExit(
            "Stop the existing ROS master / AirSim before running this example."
        )
    if not (WS / "devel/setup.bash").exists():
        raise SystemExit("Build the ROS1 workspace first (missing devel/setup.bash).")
    weights = Path(os.environ["AIRHUNT_CHECKPOINTS"])
    for name in ["sam2.1_hiera_large.pt", "groundingdino_swint_ogc.pth"]:
        if not (weights / name).is_file():
            raise SystemExit(f"Missing model: {weights/name}")
    if not os.environ.get("DASHSCOPE_API_KEY"):
        raise SystemExit(
            "DASHSCOPE_API_KEY missing; source "
            + str(ASSETS / ".env") + " first."
        )
    out = (
        Path(os.environ.get("AIRHUNT_OUTROOT", ASSETS / "outputs"))
        / datetime.datetime.now().strftime("navigation-%Y%m%d-%H%M%S")
    )
    out.mkdir(parents=True)
    episode = json.loads((ROOT / "examples/cabinlake_umbrella/episode.json").read_text(encoding="utf-8-sig"))
    (out / "episode.json").write_text(json.dumps(episode, indent=2))
    cfg = OmegaConf.load(ROOT / "configs/perception.yaml")
    dataset = {"scenes": {cfg.default_env: {"episodes": [episode]}}}
    (out / "dataset.json").write_text(json.dumps(dataset, indent=2))
    cfg.dataset_path = str(out / "dataset.json")
    for k in ["concept_graph_config_path", "grounding_dino_config"]:
        cfg[k] = str(ROOT / cfg[k])
    for k in ["sam2_checkpoint", "grounding_dino_checkpoint"]:
        cfg[k] = str(weights / cfg[k])
    cfg.output_parent_dir = str(out / "perception")
    OmegaConf.save(cfg, out / "perception.yaml")
    children = []
    handles = []
    client = None
    monitor = None

    def start(command, name, cwd=out):
        f = (out / (name + ".log")).open("w")
        handles.append(f)
        p = subprocess.Popen(
            command, cwd=cwd, stdout=f, stderr=subprocess.STDOUT, start_new_session=True
        )
        children.append(p)
        return p

    def wait_for(condition, process, seconds, description):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if condition():
                return
            if process.poll() is not None:
                raise RuntimeError(f"{description} exited; see {out}")
            time.sleep(0.5)
        raise RuntimeError(f"{description} startup timeout; see {out}")

    def ros_command(*command):
        return [
            "bash",
            "-c",
            f"source {WS}/devel/setup.bash; exec \"$@\"",
            "--",
            *command,
        ]

    print("Output:", out, flush=True)
    try:
        # 飞行 sim（AirSimNH）已由 airhunt_flight.sh Phase A 在 45471 启动；这里不再启动 ghost。
        master = start(ros_command("roscore"), "roscore")
        wait_for(lambda: listening(11311), master, 30, "ROS master")
        semantic = start(
            ros_command(
                "python",
                "-u",
                "-m",
                "airhunt.server",
                "-cf",
                str(out / "perception.yaml"),
            ),
            "perception",
        )
        wait_for(
            lambda: "Starting continuous camera data collection"
            in (out / "perception.log").read_text(errors="replace"),
            semantic,
            180,
            "Perception",
        )
        monitor = start(
            ros_command(
                "python",
                "-u",
                "-m",
                "airhunt.recording",
                "--output",
                str(out),
                "--timeout",
                str(args.timeout),
            ),
            "recording",
        )
        x, y, z = episode["start_position"]
        qx, qy, qz, qw = episode["start_rotation"]
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        init = (y, x, -z, math.pi / 2 - yaw)
        env_init = [os.environ.get("M2_INIT_" + k) for k in ("X", "Y", "Z", "YAW")]
        if any(v is not None for v in env_init):
            want = [float(v) for v in env_init]
            if any(abs(a - b) > 1e-6 for a, b in zip(init, want)):
                raise SystemExit(f"INIT_MISMATCH computed={init} env={want}")
        planner = start(
            ros_command(
                "roslaunch",
                "airhunt_exec_adapter",
                "adapter_navigation.launch",
                f"init_x:={init[0]}",
                f"init_y:={init[1]}",
                f"init_z:={init[2]}",
                f"init_yaw:={init[3]}",
                "odom_feed:=true",
                "tcp_host:=127.0.0.1",
                "tcp_port:=28502",
                "self_test:=false",
                "world_origin_z:=0.0",
                "world_yaw_offset:=0.0",
            ),
            "planner",
        )
        while monitor.poll() is None:
            if planner.poll() is not None or semantic.poll() not in (None, 0):
                raise RuntimeError(
                    "A runtime process exited; inspect planner/perception.log"
                )
            if "process has died" in (out / "planner.log").read_text(errors="replace"):
                raise RuntimeError("A ROS node died; inspect planner.log")
            time.sleep(0.5)
    finally:
        # Stop the ROS/perception group before taking the actual final camera image.
        for p in reversed(children[1:]):
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        for p in reversed(children[1:]):
            try:
                p.wait(timeout=8)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except subprocess.TimeoutExpired:
                    pass
                p.wait()
        if True:
            try:
                if client is None:
                    client = airsim.VehicleClient(ip="127.0.0.1", port=45471, timeout_value=15)
                pose = client.simGetVehiclePose(vehicle_name="PX4").position
                (out / "final-pose.json").write_text(
                    json.dumps([pose.x_val, pose.y_val, pose.z_val])
                )
                requests = [
                    airsim.ImageRequest(camera, airsim.ImageType.Scene, False, False)
                    for camera in ["front_camera", "left_camera", "right_camera"]
                ]
                responses = client.simGetImages(requests, vehicle_name="PX4")
                for name, response in zip(["camera", "left", "right"], responses):
                    frame = np.frombuffer(
                        response.image_data_uint8, dtype=np.uint8
                    ).reshape(response.height, response.width, 3)
                    cv2.imwrite(str(out / f"final-{name}.png"), frame)
            except Exception as exc:
                print("Final capture:", type(exc).__name__, flush=True)
        for p in children:
            try:
                os.killpg(p.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except subprocess.TimeoutExpired:
                    pass
                p.wait()
        for f in handles:
            f.close()
    result = json.loads((out / "result.json").read_text(encoding="utf-8-sig"))
    print(json.dumps(result, indent=2), flush=True)
    print(
        "Review final-camera.png and detections before claiming category success.",
        flush=True,
    )
    return 0 if result["completed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
