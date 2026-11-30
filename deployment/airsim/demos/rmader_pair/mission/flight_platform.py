"""AS2/PX4 workstation operations and independent Blocks measurements."""
from collections import Counter
import math
import os
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from as2_msgs.action import Land, Takeoff
from as2_msgs.msg import ControllerInfo, ControlMode, PlatformInfo, PlatformStatus, TrajectorySetpoints
from as2_msgs.srv import SetControlMode
from nav_msgs.msg import Odometry
from px4_msgs.msg import TrajectorySetpoint, VehicleControlMode, VehicleStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import SetBool, Trigger
from uav_planner_framework.completion import FleetCompletion
from uav_planner_framework.trajectory import Vector3
from uav_planner_interfaces.action import FollowTimedPath

from airsim_rpc import Rpc
from scoring import SPAWNS_NED

HEIGHT = 2.0
TARGETS = tuple((east, north, HEIGHT) for north, east, _ in reversed(SPAWNS_NED))


def load_completion(path):
    values = yaml.safe_load(path.read_text(encoding="utf-8"))["completion"]
    if set(values) != {"position_tolerance", "hold_duration", "task_timeout"}:
        raise ValueError("invalid RMADER completion fields")
    if not all(type(v) in (int, float) and math.isfinite(v) and v > 0 for v in values.values()):
        raise ValueError("completion limits must be positive finite numbers")
    return values


class FlightPlatform(Node):
    def __init__(self, config):
        super().__init__("rmader_pair_workstation",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.completion_config = config
        self.fleet_completion = FleetCompletion(
            {f"drone{i}": Vector3(*p) for i, p in enumerate(TARGETS)},
            config["position_tolerance"], config["hold_duration"])
        self.completion_poses = {}
        self.data = {}
        self.count = Counter()
        self.takeoff, self.land, self.timed = [], [], []
        self.rpc = Rpc(os.environ["AIRSIM_HOST"], int(os.environ["AIRSIM_RPC_PORT"]), 2.)
        self.phase = "preflight"
        self.report = {"status": "failed", "arm_attempts": [], "takeoff": [], "land": [],
                       "truth": [], "completion_config": config}
        self.truth_ground_down = []
        self.next_truth = 0.
        topics = (("platform", PlatformInfo, "platform/info"),
                  ("controller", ControllerInfo, "controller/info"),
                  ("mode", VehicleControlMode, "fmu/out/vehicle_control_mode"),
                  ("status", VehicleStatus, "fmu/out/vehicle_status_v4"),
                  ("odom", Odometry, "sensor_measurements/odom"),
                  ("reference", TrajectorySetpoints, "motion_reference/trajectory"),
                  ("px4_setpoint", TrajectorySetpoint, "fmu/in/trajectory_setpoint"))
        for i in range(2):
            prefix = f"/drone{i}/"
            for name, kind, topic in topics:
                self.create_subscription(kind, prefix + topic,
                    lambda msg, key=(i, name): self.observe(key, msg), qos_profile_sensor_data)
            self.takeoff.append(ActionClient(self, Takeoff, prefix + "TakeoffBehavior"))
            self.land.append(ActionClient(self, Land, prefix + "LandBehavior"))
            self.timed.append(ActionClient(self, FollowTimedPath, prefix + "follow_timed_path"))

    def observe(self, key, msg):
        self.data[key] = msg
        self.count[key] += 1
        i, name = key
        if name == "odom":
            stamp = msg.header.stamp.sec + 1.e-9 * msg.header.stamp.nanosec
            p = msg.pose.pose.position
            north, east, down = SPAWNS_NED[i]
            position = Vector3(p.x + east, p.y + north, p.z - down)
            if msg.header.frame_id != f"drone{i}/odom" or stamp <= 0 or not position.finite():
                self.completion_poses.pop(i, None)
                self.fleet_completion.reset()
            elif i not in self.completion_poses or stamp >= self.completion_poses[i][0]:
                self.completion_poses[i] = (stamp, position)

    def phase_set(self, phase):
        self.phase = phase
        print(phase, flush=True)

    def wait(self, predicate, why, timeout=20, track=False):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise TimeoutError(why)
            rclpy.spin_once(self, timeout_sec=.025)
            if track:
                self.sample()

    def sample(self, force=False):
        if not force and time.monotonic() < self.next_truth:
            return
        self.next_truth = time.monotonic() + .1
        pair = []
        for i, (north, east, _) in enumerate(SPAWNS_NED):
            try:
                truth = self.rpc.call("simGetGroundTruthKinematics", f"Drone{i}")
            except (OSError, RuntimeError) as error:
                self.report.setdefault("truth_errors", []).append(str(error))
                return
            p, v = truth["position"], truth["linear_velocity"]
            position = [p["y_val"] + east, p["x_val"] + north, self.truth_ground_down[i] - p["z_val"]]
            velocity = [v["y_val"], v["x_val"], -v["z_val"]]
            if not all(map(math.isfinite, position + velocity)):
                raise ValueError(f"invalid Blocks truth for Drone{i}")
            pair.append({"p": position, "v": velocity})
        self.report["truth"].append({"t": self.now_s(), "stage": self.phase, "states": pair})

    def call(self, kind, i, suffix, req):
        name = f"/drone{i}/{suffix}"
        client = self.create_client(kind, name)
        try:
            self.wait(client.service_is_ready, f"{name} absent", 8)
            future = client.call_async(req)
            self.wait(future.done, f"{name} timed out", 12)
            result = future.result()
            if not result.success:
                raise RuntimeError(f"{name} rejected: {result}")
            return result
        finally:
            self.destroy_client(client)

    def prepare(self):
        start = self.now_s()
        def ready():
            return (self.now_s() > start and len(self.completion_poses) == 2
                    and all((i, key) in self.data for i in range(2)
                            for key in ("platform", "controller", "mode", "status"))
                    and all(self.data[i, "status"].pre_flight_checks_pass for i in range(2))
                    and all(c.server_is_ready() for c in self.land + self.takeoff + self.timed))
        self.wait(ready, "PX4 preflight, advancing clock, odometry or AS2 actions unavailable", 100)
        for i in range(2):
            platform = self.data[i, "platform"]
            if (self.data[i, "mode"].flag_armed or platform.armed or
                    platform.status.state not in (PlatformStatus.DISARMED, PlatformStatus.LANDED)):
                raise RuntimeError(f"drone{i} did not start disarmed on the ground")
            position = self.rpc.call("simGetVehiclePose", f"Drone{i}")["position"]
            if math.hypot(position["x_val"], position["y_val"]) > .15:
                raise RuntimeError(f"Drone{i} differs from its configured spawn")
            self.truth_ground_down.append(position["z_val"])
            probe = self.timed[i].send_goal_async(FollowTimedPath.Goal())
            self.wait(probe.done, f"drone{i} disarmed Action probe timed out", 10)
            if probe.result().accepted:
                raise RuntimeError(f"drone{i} accepted an empty path while disarmed")
            self.call(SetControlMode, i, "controller/set_control_mode",
                      SetControlMode.Request(control_mode=ControlMode(control_mode=ControlMode.HOVER)))
        self.report["disarmed_action_probe"] = ["rejected", "rejected"]
        self.wait(lambda: all(self.data[i, "controller"].output_control_mode.control_mode
                              == ControlMode.SPEED for i in range(2)), "controller setup timed out", 8)

    def launch_pair(self):
        self.phase_set("arming")
        for i in range(2):
            self.report["arm_attempts"].append(i)
            self.call(SetBool, i, "set_arming_state", SetBool.Request(data=True))
            self.wait(lambda: self.data[i, "mode"].flag_armed and self.data[i, "platform"].armed,
                      f"drone{i} arming unconfirmed")
            self.call(SetBool, i, "set_offboard_mode", SetBool.Request(data=True))
            self.wait(lambda: self.data[i, "mode"].flag_control_offboard_enabled and
                      self.data[i, "platform"].offboard, f"drone{i} offboard unconfirmed", 12)
            self.call(SetControlMode, i, "set_platform_control_mode", SetControlMode.Request(
                control_mode=self.data[i, "controller"].output_control_mode))
        self.phase_set("takeoff")
        self.actions(self.takeoff, [0, 1], Takeoff.Goal(takeoff_height=HEIGHT, takeoff_speed=.4),
                     "takeoff_success", "takeoff")

    def actions(self, clients, vehicles, goal, field, phase):
        replies = {i: clients[i].send_goal_async(goal) for i in vehicles}
        self.wait(lambda: all(f.done() for f in replies.values()), f"{phase} acknowledgement timed out")
        results = {i: f.result().get_result_async() for i, f in replies.items() if f.result().accepted}
        self.wait(lambda: all(f.done() for f in results.values()), f"{phase} result timed out", 75)
        for i in vehicles:
            result = results[i].result() if i in results else None
            self.report[phase].append({"vehicle": i, "accepted": result is not None,
                "success": bool(result and result.status == GoalStatus.STATUS_SUCCEEDED
                                and getattr(result.result, field))})
        if not all(row["success"] for row in self.report[phase]):
            raise RuntimeError(f"{phase} failed: {self.report[phase]}")

    def hover(self):
        self.phase_set("hover")
        start = time.monotonic()
        self.wait(lambda: time.monotonic() - start >= 5, "hover timed out", 10, track=True)
        self.sample(force=True)
        pair = self.report["truth"][-1]["states"]
        if abs(pair[0]["p"][2] - pair[1]["p"][2]) > .2 or any(math.hypot(*s["v"]) > .3 for s in pair):
            raise RuntimeError("pair did not settle at a common altitude")

    def collision_checkpoint(self):
        return [self.rpc.call("simGetCollisionInfo", f"Drone{i}") for i in range(2)]

    def cleanup(self):
        self.deactivate_planners()
        vehicles = self.report["arm_attempts"]
        for i in vehicles:
            try:
                self.call(Trigger, i, "follow_timed_path/_behavior/stop", Trigger.Request())
            except Exception as error:
                self.report.setdefault("stop_responses", []).append(str(error))
        self.phase_set("landing")
        landing = []
        for i in vehicles:
            platform = self.data[i, "platform"]
            if platform.status.state in (PlatformStatus.FLYING, PlatformStatus.LANDING):
                landing.append(i)
            elif platform.status.state == PlatformStatus.LANDED and platform.armed:
                self.call(SetBool, i, "set_arming_state", SetBool.Request(data=False))
        if landing:
            self.actions(self.land, landing, Land.Goal(land_speed=.3), "land_success", "land")
        self.wait(lambda: all(not self.data[i, "mode"].flag_armed and not self.data[i, "platform"].armed
                              and self.data[i, "platform"].status.state in (PlatformStatus.DISARMED, PlatformStatus.LANDED)
                              for i in vehicles), "land/disarm confirmation missing", 22)
        self.report["landed_disarmed"] = list(vehicles)
