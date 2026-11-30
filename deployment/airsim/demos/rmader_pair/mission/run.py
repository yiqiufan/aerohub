"""Run the RMADER swap in the isolated two-PX4 Blocks workstation container."""
import argparse
import json
import math
import os
from pathlib import Path
import time
import traceback

from flight_platform import FlightPlatform, TARGETS, load_completion
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rmader_msgs.msg import DynTraj, ExecutionReceipt, ExecutionRequest
from std_msgs.msg import String
from std_srvs.srv import Trigger
from uav_planner_interfaces.action import FollowTimedPath
from scoring import BOX_WIDTH, MAX_SAMPLE_GAP, PairScore, check_settings


def xyz(v):
    return [v.x, v.y, v.z]


class Station(FlightPlatform):
    def __init__(self, config, settings, evidence, session, crossing_obstacle=False):
        super().__init__(config)
        self.settings = settings
        self.evidence = evidence
        self.session = session
        self.obstacle = None
        if crossing_obstacle:
            from crossing_obstacle import CrossingObstacle
            self.obstacle = CrossingObstacle(self)
        self.events = (evidence / "events.jsonl").open("x", buffering=1)
        self.report["planner"] = "RMADER / NLopt"
        self.report["goals_world_enu_m"] = TARGETS
        self.report["stop_confirmed"] = []
        self.report["pre_stop_faults"] = []
        self.active = []
        self.previous_odom_stamps = {}
        self.stage_clients = {}
        self.goals, self.result_clients, self.outcomes = {}, {}, {}
        self.plan_events = [set(), set()]
        self.moving_plans = [set(), set()]
        self.receipts = [set(), set()]
        self.rejected = [set(), set()]
        self.unresolved = [set(), set()]
        self.requests = [set(), set()]
        self.feedback_revisions = [set(), set()]
        self.sessions = {}
        self.action_ids = {}
        self.completed = {}
        self.reference_speed = [0., 0.]
        self.setpoint_speed = [0., 0.]
        self.fault = None
        self.finishing = False
        self.score = PairScore(TARGETS, config["position_tolerance"], config["hold_duration"])
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for i in range(2):
            ns = f"/agent_{i+1}"
            for name in ("activate", "deactivate"):
                self.stage_clients[i, name] = self.create_client(Trigger, ns+"/"+name)
            self.goals[i] = self.create_publisher(PoseStamped, ns+"/term_goal", 1)
            self.create_subscription(DynTraj, ns+"/trajs", lambda m,k=i:self.peer(k,m), 100)
            self.create_subscription(ExecutionRequest, ns+"/execution_request",
                                     lambda m,k=i:self.execution(k,m,False), 100)
            self.create_subscription(ExecutionReceipt, ns+"/execution_receipt",
                                     lambda m,k=i:self.execution(k,m,True), 100)
            self.create_subscription(String, ns+"/execution_fault",
                                     lambda m,k=i:self.on_fault(k,m.data), latched)
            self.create_subscription(String, ns+"/execution_completed",
                                     lambda m,k=i:self.on_completed(k,m.data), latched)
            action = f"/drone{i}/follow_timed_path/_action"
            self.result_clients[i] = self.create_client(FollowTimedPath.Impl.GetResultService, action+"/get_result")
            self.create_subscription(FollowTimedPath.Impl.FeedbackMessage, action+"/feedback",
                                     lambda m,k=i:self.feedback(k,m), qos_profile_sensor_data)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1.e-9

    def wait(self, predicate, why, timeout=20, track=False):
        def checked():
            if self.fault and not self.finishing:
                raise RuntimeError(self.fault)
            return predicate()
        super().wait(checked, why, timeout, track)

    def event(self, kind, **fields):
        self.events.write(json.dumps({"sim_s":self.now_s(), "phase":self.phase, "kind":kind,
                                     **fields}, allow_nan=False)+"\n")

    def on_fault(self, i, message):
        if not self.finishing:
            self.fault = f"drone{i}: {message}"
            self.report["pre_stop_faults"].append(self.fault)
        self.event("executor_fault", vehicle=i, reason=message, cleanup=self.finishing)

    def peer(self, i, m):
        if (m.id != i+1 or not m.is_agent or m.header.frame_id != "world" or len(m.bbox) != 3
                or any(not math.isclose(v,BOX_WIDTH,abs_tol=1.e-6) for v in m.bbox)):
            self.on_fault(i, "unexpected peer identity, frame or bounding box")
            return
        key = (m.traj_id, m.is_committed)
        if key in self.plan_events[i]:
            return
        self.plan_events[i].add(key)
        moving = any(abs(v)>1.e-7 for axis in (m.pwp.coeff_x,m.pwp.coeff_y,m.pwp.coeff_z)
                     for c in axis for v in (c.a,c.b,c.c))
        if moving and m.is_committed:
            self.moving_plans[i].add(m.traj_id)
        self.event("peer_trajectory", vehicle=i, revision=m.traj_id, committed=m.is_committed,
                   moving=moving, box=list(m.bbox), knots=list(m.pwp.times),
                   coefficients=[[[c.a,c.b,c.c,c.d] for c in axis]
                                 for axis in (m.pwp.coeff_x,m.pwp.coeff_y,m.pwp.coeff_z)])

    def execution(self, i, m, receipt):
        agent = m.agent_id if receipt else m.trajectory.id
        revision = m.revision if receipt else m.trajectory.traj_id
        if agent != i+1 or m.session_id != self.session:
            return
        self.sessions[i] = m.session_id
        if receipt:
            if m.status == ExecutionReceipt.APPLIED:
                self.receipts[i].add(m.revision)
                self.unresolved[i].discard(revision)
            elif m.status == ExecutionReceipt.REJECTED:
                self.rejected[i].add(revision)
                self.unresolved[i].discard(revision)
                if revision == 0:
                    self.on_fault(i, "initial hover hold was rejected: "+m.reason)
            elif m.status == ExecutionReceipt.UNKNOWN and revision not in self.receipts[i] | self.rejected[i]:
                self.unresolved[i].add(revision)
            self.event("execution_receipt", vehicle=i, session=m.session_id, revision=m.revision,
                       status=m.status, reason=m.reason)
        else:
            self.requests[i].add(revision)
            if revision not in self.receipts[i] | self.rejected[i]:
                self.unresolved[i].add(revision)
            self.event("execution_request", vehicle=i, session=m.session_id, revision=revision)

    def feedback(self, i, m):
        goal_id = bytes(m.goal_id.uuid).hex()
        if m.feedback.task_id != f"rmader/{self.session}/{i+1}/{goal_id}":
            return
        if self.action_ids.setdefault(i,goal_id) != goal_id:
            self.on_fault(i, "second action goal for the same RMADER session and agent")
            return
        key = (i, goal_id)
        if key not in self.outcomes:
            req = FollowTimedPath.Impl.GetResultService.Request(goal_id=m.goal_id)
            self.outcomes[key] = self.result_clients[i].call_async(req)
            self.event("action_goal", vehicle=i, uuid=goal_id, task=m.feedback.task_id)
        rev = m.feedback.revision
        if rev not in self.feedback_revisions[i]:
            self.feedback_revisions[i].add(rev)
            self.event("action_feedback", vehicle=i, uuid=goal_id, revision=rev)

    def on_completed(self, i, data):
        row = json.loads(data)
        uid = row["action_uuid"]
        if (row["session_id"] != self.session or row["agent_id"] != i+1
                or row["task_id"] != f"rmader/{self.session}/{i+1}/{uid}"):
            return
        self.completed[i] = row
        self.event("execution_completed", vehicle=i, payload=row)

    def results(self):
        rows = {}
        for (i, uuid), future in self.outcomes.items():
            if future.done():
                m = future.result()
                rows[i] = {"uuid":uuid, "status":m.status, "success":m.result.success,
                           "reason":m.result.reason, "revision":m.result.revision}
        return rows

    def observe(self, key, msg):
        super().observe(key, msg)
        if self.phase != "crossing":
            return
        i, name = key
        if name == "reference" and msg.setpoints:
            speed = math.hypot(*xyz(msg.setpoints[0].twist))
            if math.isfinite(speed):
                self.reference_speed[i] = max(self.reference_speed[i], speed)
        if name == "px4_setpoint":
            speed = math.hypot(*msg.velocity)
            if math.isfinite(speed):
                self.setpoint_speed[i] = max(self.setpoint_speed[i], speed)

    def sample(self, force=False):
        n = len(self.report["truth"])
        super().sample(force)
        if self.phase == "crossing" and len(self.report["truth"]) > n:
            row = self.report["truth"][-1]
            if self.obstacle and not self.finishing:
                self.obstacle.observe(row)
            self.event("measured_pair", row=row)
            self.score.observe(row)

    def prepare(self):
        active = json.loads(self.rpc.call("getSettingsString"))
        check_settings(active)
        names = sorted(self.rpc.call("listVehicles"))
        if names != ["Drone0","Drone1"] or active["Vehicles"] != self.settings["Vehicles"]:
            raise ValueError("live AirSim vehicle configuration differs from the selected run")
        if active["ApiServerPort"] != int(os.environ["AIRSIM_RPC_PORT"]):
            raise ValueError("live AirSim API port differs")
        self.wait(lambda:all(c.service_is_ready() for c in self.stage_clients.values()) and
                  all(c.service_is_ready() for c in self.result_clients.values()) and
                  all(p.get_subscription_count() >= 1 for p in self.goals.values()),
                  "missing RMADER phase, goal or timed action interfaces",60)
        self.report["simulator_preflight"] = {"vehicles":names, "rpc_port":active["ApiServerPort"]}
        super().prepare()
        if self.obstacle:
            self.obstacle.prepare()
        elif self.rpc.call("simListSceneObjects", "RMaderCrossingCube.*"):
            raise ValueError("the baseline scene contains the moving-obstacle fixture")

    def run_ground(self):
        self.report["run_session"] = self.session
        try:
            self.prepare()
            wall_start = time.monotonic()
            first = previous = self.now_s()
            last_advance = wall_start
            while time.monotonic() - wall_start < 5.:
                rclpy.spin_once(self, timeout_sec=.05)
                now, wall = self.now_s(), time.monotonic()
                if now < previous or wall - last_advance > MAX_SAMPLE_GAP:
                    raise RuntimeError("ground observation lost the advancing simulator clock")
                if now > previous:
                    last_advance = wall
                previous = now
                for i in range(2):
                    if self.data[i, "platform"].armed or self.data[i, "mode"].flag_armed:
                        raise RuntimeError(f"drone{i} is armed during the ground observation")
                    stamp, _ = self.completion_poses[i]
                    if abs(now - stamp) > MAX_SAMPLE_GAP:
                        raise RuntimeError(f"drone{i} ground odometry is stale")
            self.report.update(status="passed", observed_sim_s=previous-first,
                               observed_wall_s=time.monotonic()-wall_start)
        except Exception as error:
            self.report.update(status="failed", failure=repr(error))
        finally:
            self.events.close()
            (self.evidence / "ground-result.json").write_text(
                json.dumps(self.report, indent=2, allow_nan=False) + "\n", encoding="utf-8")

    def trigger(self, i, name):
        future = self.stage_clients[i,name].call_async(Trigger.Request())
        self.wait(future.done, f"agent {i+1} {name} reply timed out", 8)
        response = future.result()
        self.event(name, vehicle=i, success=response.success, reason=response.message)
        return response.success

    def ready_holds(self):
        return not any(self.unresolved) and all((0,True) in self.plan_events[i] and 0 in self.requests[i] and 0 in self.receipts[i]
                   and 1 in self.feedback_revisions[i] for i in range(2))

    def complete(self, start):
        now = self.now_s()
        if now-start > self.completion_config["task_timeout"]:
            raise TimeoutError("simulation-time goal deadline passed")
        if self.score.previous is not None and now-self.score.previous > MAX_SAMPLE_GAP:
            raise RuntimeError("missing live AirSim position samples")
        rows = self.results()
        if any(row["status"] != GoalStatus.STATUS_SUCCEEDED or row["reason"] != "COMPLETED"
               or not row["success"] for row in rows.values()):
            raise RuntimeError(f"timed action ended unexpectedly: {rows}")
        poses = self.completion_poses
        if len(poses) != 2:
            self.fleet_completion.reset()
            return False
        stamps = [poses[i][0] for i in range(2)]
        if any(stamp < start or stamp > now+1.e-6 or now-stamp > MAX_SAMPLE_GAP for stamp in stamps):
            self.fleet_completion.reset()
            return False
        if any(stamp-self.previous_odom_stamps.get(i,stamp)>MAX_SAMPLE_GAP for i,stamp in enumerate(stamps)):
            self.fleet_completion.reset()
        self.previous_odom_stamps = dict(enumerate(stamps))
        held = self.fleet_completion.update({f"drone{i}":poses[i][1] for i in range(2)}, min(stamps))
        since = self.fleet_completion.within_since
        self.report["odom_hold_s"] = min(stamps)-since if since is not None else 0.
        if any(self.unresolved) or len(rows) != 2 or not held or not self.score.summary()["complete"]:
            return False
        for i in range(2):
            rev = rows[i]["revision"]-1
            done = self.completed.get(i, {})
            if (done.get("action_uuid") != rows[i]["uuid"] or done.get("revision") != rev
                    or done.get("reason") != "COMPLETED"):
                return False
            if not (rev in self.moving_plans[i] and rev in self.requests[i] and rev in self.receipts[i]
                    and rev+1 in self.feedback_revisions[i] and (rev,False) in self.plan_events[i]):
                return False
        return True

    def cross(self):
        self.phase_set("planner_activation")
        for i in range(2):
            self.active.append(i)
            if not self.trigger(i,"activate"):
                raise RuntimeError(f"agent {i+1} rejected activation")
        self.wait(self.ready_holds, "two executed hover holds missing", 20, track=True)
        self.phase_set("crossing")
        start = self.now_s()
        if self.obstacle:
            self.obstacle.start(start)
        self.fleet_completion.reset()
        for i, target in enumerate(TARGETS):
            goal = PoseStamped()
            goal.header.frame_id = "world"
            goal.header.stamp = self.get_clock().now().to_msg()
            goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = target
            goal.pose.orientation.w = 1.
            self.goals[i].publish(goal)
            self.event("term_goal", vehicle=i, position=target)
        self.wait(lambda:self.complete(start), "crossing wall-time deadline passed", 130, track=True)
        self.report["crossing_duration_sim_s"] = self.now_s()-start
        if self.obstacle:
            self.obstacle.verify()
        if min(self.reference_speed + self.setpoint_speed) <= .01:
            raise RuntimeError("no moving AS2 or PX4 command observed for both drones")

    def deactivate_planners(self):
        self.finishing = True
        refused = []
        for i in self.active:
            try:
                deadline = time.monotonic()+4.
                while not self.trigger(i,"deactivate"):
                    if time.monotonic() >= deadline:
                        raise TimeoutError(f"agent {i+1} refused to quiesce")
                    retry = time.monotonic()+.35
                    self.wait(lambda:time.monotonic() >= retry, "wait between deactivation retries", 1.)
            except Exception as error:
                refused.append(f"agent {i+1}: {error}")
        if refused:
            self.report["deactivation_errors"] = refused

    def call(self, kind, i, suffix, req):
        response = super().call(kind,i,suffix,req)
        if suffix == "follow_timed_path/_behavior/stop":
            self.report["stop_confirmed"].append(i)
        return response

    def run_once(self):
        try:
            self.prepare()
            self.report["contact_before"] = self.collision_checkpoint()
            self.launch_pair()
            self.hover()
            self.cross()
            self.report["status"] = "passed"
        except Exception as error:
            self.report["failure"] = {"phase":self.phase,"reason":repr(error),"trace":traceback.format_exc()}
        finally:
            try:
                if "contact_before" in self.report:
                    after = self.collision_checkpoint()
                    self.report["contact_before_landing"] = after
                    if any(a["time_stamp"] != b["time_stamp"] for a,b in zip(self.report["contact_before"],after)):
                        raise RuntimeError("new AirSim contact before landing")
            except Exception as error:
                self.report.update(status="failed", collision_error=repr(error))
            try:
                self.cleanup()
                if sorted(self.report["arm_attempts"]) != sorted(self.report["stop_confirmed"]):
                    raise RuntimeError("missing acknowledged workstation stop")
                if self.report.get("deactivation_errors"):
                    raise RuntimeError(str(self.report["deactivation_errors"]))
            except Exception as error:
                self.report.update(status="failed", cleanup_error=repr(error))
            try:
                self.report["actions"] = self.results()
            except Exception as error:
                self.report.update(status="failed", action_result_error=repr(error))
            self.report.update(score=self.score.summary(), sessions=self.sessions,
                               run_session=self.session, adapter_completions=self.completed,
                               unresolved_revisions=[sorted(revs) for revs in self.unresolved],
                               moving_reference_max_speed_m_s=self.reference_speed,
                               px4_setpoint_max_speed_m_s=self.setpoint_speed)
            self.events.close()
            tmp = self.evidence / "pair-result.tmp"
            tmp.write_text(json.dumps(self.report, indent=2, allow_nan=False)+"\n")
            tmp.replace(self.evidence / "pair-result.json")
            print("RMADER_PAIR_RESULT",self.report["status"],self.report.get("failure",""),flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task-config", type=Path, required=True)
    parser.add_argument("--settings", type=Path, required=True)
    parser.add_argument("--session", help="The orchestrator's shared execution_session")
    parser.add_argument("--check-task-config", action="store_true")
    parser.add_argument("--crossing-obstacle", action="store_true")
    parser.add_argument("--ground-only", action="store_true")
    parser.add_argument("--evidence", type=Path, default=Path("/evidence"))
    args = parser.parse_args()
    config = load_completion(args.task_config)
    if config["position_tolerance"] > .25 or config["hold_duration"] < 1. or config["task_timeout"] > 90.:
        parser.error("completion settings exceed the declared tolerance, hold or timeout limits")
    settings = json.loads(args.settings.read_text(encoding="utf-8-sig"))
    check_settings(settings)
    if args.check_task_config:
        print(json.dumps(config))
        return 0
    if not args.session:
        parser.error("--session is required for a live simulation")
    rclpy.init(args=[])
    station = Station(config,settings,args.evidence,args.session,args.crossing_obstacle)
    try:
        if args.ground_only:
            station.run_ground()
        else:
            station.run_once()
        return int(station.report["status"] != "passed")
    finally:
        station.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
