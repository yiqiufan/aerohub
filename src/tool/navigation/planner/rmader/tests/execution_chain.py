"""Real planner -> real adapter -> real AS2 behavior, isolated DDS simulation."""
import argparse
from collections import defaultdict
import hashlib
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from as2_msgs.msg import PlatformInfo, PlatformStatus
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import serialize_message
from rmader_msgs.msg import DynTraj, ExecutionReceipt, ExecutionRequest
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage


def run(support, out):
    sys.path.insert(0, str(support))
    from ros_smoke import Test
    sys.path.insert(0, str(Path(get_package_prefix("rmader_as2_adapter"))/"lib/rmader_as2_adapter"))
    from curve import pva

    root_ns = "/agent_1/"
    offset = (14., 2., 0.)
    session = "native-as2-ground"
    out.mkdir(exist_ok=True, parents=True)
    events = []
    claims = tempfile.TemporaryDirectory(dir=out)
    started = time.monotonic()
    evidence = dict(passed=False, session=session, start_world_m=[14.,2.,1.], goal_world_m=[16.,2.,1.],
                    clock_rate=.8, adapter_lead_s=.20, test_doubles=["ground pose tracking published references", "FLYING", "controller mode service"],
                    receipt_delivery="first motion APPLIED held until receipt of identical native request retransmission")

    def record(kind, rev, **data):
        events.append(dict(wall_elapsed_s=round(time.monotonic()-started, 6), kind=kind, revision=rev, **data))

    def hash_msg(m):
        return hashlib.sha256(serialize_message(m)).hexdigest()

    class Ground(Test):
        def __init__(self):
            super().__init__()
            self.local, self.velocity = [0., 0., 1.], [0., 0., 0.]
            self.clock_pub = self.create_publisher(Clock, "/clock", 10)
            self.clock_ns = 100_000_000_000
            self.local_stamp = 100.
            self.states = self.create_publisher(Odometry, root_ns+"state", 10)
            self.goals = self.create_publisher(PoseStamped, root_ns+"term_goal", 10)
            self.activate = self.create_client(Trigger, root_ns+"activate")
            self.forward = self.create_publisher(ExecutionReceipt, root_ns+"execution_receipt", 10)
            self.create_subscription(ExecutionReceipt, "/ground/as2_receipt", self.received, 10)
            self.create_subscription(ExecutionRequest, root_ns+"execution_request", self.request, 10)
            self.create_subscription(DynTraj, root_ns+"trajs", self.plan, 100)
            qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.static = self.create_publisher(TFMessage, "/drone0/tf_static", qos)
            self.completed, self.faults = [], []
            self.create_subscription(String, root_ns+"execution_completed", lambda m: self.completed.append(json.loads(m.data)), qos)
            self.create_subscription(String, root_ns+"execution_fault", lambda m: self.faults.append(m.data), qos)
            self.requests, self.candidates, self.committed = defaultdict(list), {}, {}
            self.applied = {}
            self.rejected = set()
            self.released = set()
            self.held = None
            self.refs = []

        def pose(self):
            previous = self.clock_ns
            self.clock_ns = 100_000_000_000 + int((time.monotonic()-started)*.8e9)
            clk = Clock()
            clk.clock.sec, clk.clock.nanosec = divmod(self.clock_ns, 10**9)
            self.clock_pub.publish(clk)
            pose = PoseStamped()
            pose.header.stamp.sec, pose.header.stamp.nanosec = divmod(previous, 10**9)
            pose.header.frame_id = "drone0/odom"
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = self.local
            pose.pose.orientation.w = 1.
            self.pub.publish(pose)
            info = PlatformInfo()
            info.status.state = PlatformStatus.FLYING
            self.info.publish(info)
            od = Odometry()
            od.header.stamp, od.header.frame_id, od.child_frame_id = pose.header.stamp, "world", "drone0/base_link"
            p, v = od.pose.pose.position, od.twist.twist.linear
            p.x, p.y, p.z = [a+b for a,b in zip(self.local, offset)]
            od.pose.pose.orientation.w = 1.
            v.x, v.y, v.z = self.velocity
            self.states.publish(od)

        def reference(self, m):
            p = m.pose.position
            self.local = [p.x,p.y,p.z]
            self.velocity = [0.,0.,0.]

        def trajectory_reference(self, m):
            t = m.header.stamp.sec + m.header.stamp.nanosec*1e-9
            p = m.setpoints[0]
            self.local = [p.position.x, p.position.y, p.position.z]
            self.velocity = [p.twist.x, p.twist.y, p.twist.z]
            self.refs.append((t, [*(a+b for a,b in zip(self.local, offset)), *self.velocity,
                                  p.acceleration.x,p.acceleration.y,p.acceleration.z]))

        def request(self, m):
            revision = m.trajectory.traj_id
            assert m.session_id == session and m.trajectory.id == 1
            self.requests[revision].append(hash_msg(m))
            assert len(set(self.requests[revision])) == 1, "retransmission changed request"
            record("native_request", revision, pwp_sha256=hash_msg(m.trajectory.pwp),
                   request_sha256=self.requests[revision][-1], is_final=m.is_final)
            if self.held == revision and revision in self.applied and revision not in self.released:
                if len(self.requests[revision]) >= 2:
                    assert revision not in self.committed, "premature commitment before forwarding APPLIED"
                    self.relay(self.applied[revision])

        def received(self, m):
            assert m.agent_id == 1 and m.session_id == session
            record("as2_receipt", m.revision, status=m.status, reason=m.reason)
            if m.status == ExecutionReceipt.UNKNOWN:
                self.forward.publish(m)
                return
            if m.status == ExecutionReceipt.REJECTED:
                assert m.revision > 0, "bootstrap rejected; session cannot continue"
                self.rejected.add(m.revision)
                self.forward.publish(m)
                return
            self.applied[m.revision] = m
            if m.revision > 0 and self.held is None:
                self.held = m.revision
            if m.revision == self.held and len(self.requests[m.revision]) < 2:
                return
            if m.revision not in self.released:
                self.relay(m)

        def relay(self, m):
            assert m.revision not in self.committed
            self.released.add(m.revision)
            record("forwarded_identical_receipt", m.revision, receipt_sha256=hash_msg(m))
            self.forward.publish(m)

        def plan(self, m):
            target = self.committed if m.is_committed else self.candidates
            if m.traj_id in target:
                return
            target[m.traj_id] = m
            record("native_commit" if m.is_committed else "native_candidate", m.traj_id,
                   source_ros_s=m.time_created, pwp_sha256=hash_msg(m.pwp))
            if m.is_committed:
                assert m.traj_id not in self.rejected, "native committed rejected revision"
                if m.traj_id in self.requests:
                    assert m.traj_id in self.released, "native commit before APPLIED"
                elif m.traj_id > 0:
                    assert any(previous.traj_id != m.traj_id and previous.pwp == m.pwp
                               for previous in self.committed.values()), "withdrawal changed the confirmed path"
                if m.traj_id in self.candidates and m.traj_id in self.released:
                    assert self.candidates[m.traj_id].pwp == m.pwp

        def until(self, predicate, label, timeout=15.):
            deadline = time.monotonic()+timeout
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=.01)
                if self.faults:
                    raise RuntimeError(str(self.faults))
                if predicate():
                    return
            raise TimeoutError(label)

    rclpy.init()
    g = Ground()
    children, logs = [], []
    common = ["--ros-args", "-p", "use_sim_time:=true"]
    native = Path(get_package_prefix("rmader_node"))/"lib/rmader_node/planner"
    adapter = Path(get_package_prefix("rmader_as2_adapter"))/"lib/rmader_as2_adapter/online_adapter"
    behavior = Path(get_package_prefix("uav_follow_path_execution"))/"lib/uav_follow_path_execution/follow_path_extended_node"
    config = Path(get_package_share_directory("as2_behaviors_motion"))/"follow_path_behavior/config/config_default.yaml"
    processes = [
        ("behavior", behavior, [*common, "--params-file", str(config), "-r", "__ns:=/drone0", "-p",
         "plugin_name:=follow_path_plugin_position", "-p", "follow_path_speed:=1.0", "-p", "follow_path_threshold:=0.2"]),
        ("adapter", adapter, [*common, "-r", "__ns:=/agent_1", "-p", f"execution_session:={session}", "-p",
            f"execution_state_dir:={claims.name}", "-p", "lead_seconds:=0.20", "-r", "execution_receipt:=/ground/as2_receipt"]),
        ("planner", native, [*common, "-r", "__ns:=/agent_1", "-p", f"execution_session:={session}"])]
    evidence["executables_sha256"] = {name: hashlib.sha256(exe.read_bytes()).hexdigest() for name,exe,_ in processes}
    try:
        for name, exe, args in processes:
            logs.append((out/(name+".log")).open("wb"))
            children.append(subprocess.Popen([str(exe), *args], stdout=logs[-1], stderr=logs[-1]))
        edge = TransformStamped()
        edge.header.frame_id, edge.child_frame_id = "world", "drone0/odom"
        tr = edge.transform.translation
        tr.x,tr.y,tr.z = offset
        edge.transform.rotation.w = 1.
        g.static.publish(TFMessage(transforms=[edge]))
        g.until(lambda: g.activate.service_is_ready() and g.action.server_is_ready() and
                g.forward.get_subscription_count() == 1 and g.static.get_subscription_count() >= 1, "DDS discovery")
        g.spin(.45)
        ready = g.wait(g.activate.call_async(Trigger.Request()))
        assert ready.success, ready.message
        g.until(lambda: 0 in g.committed, "native bootstrap commit")
        goal = PoseStamped()
        goal.header.frame_id = "world"
        goal.header.stamp.sec, goal.header.stamp.nanosec = divmod(g.clock_ns-50_000_000, 10**9)
        goal.pose.position.x,goal.pose.position.y,goal.pose.position.z = evidence["goal_world_m"]
        goal.pose.orientation.w = 1.
        g.goals.publish(goal)
        g.until(lambda: bool(g.completed), "AS2 COMPLETED", 25.)
        g.spin(.15)
        completion = g.completed[0]
        rev = completion["revision"]
        assert completion["reason"] == "COMPLETED" and rev in g.committed and g.held is not None
        assert len(g.requests[g.held]) >= 2
        curve = g.committed[rev].pwp
        row = dict(knots=list(curve.times), coefficients=[[(c.a,c.b,c.c,c.d) for c in axis]
                   for axis in (curve.coeff_x,curve.coeff_y,curve.coeff_z)])
        moving = [(pv,pva(row,t)) for t,pv in g.refs if row["knots"][0] < t < row["knots"][-1]
                  and math.hypot(*pv[3:6]) > .05 and t >= g.committed[rev].time_created]
        assert moving
        errors = [max(math.dist(p[i:i+3], q[i:i+3]) for p,q in moving) for i in (0,3,6)]
        assert max(errors) < 1.e-4, errors
        final = [a+b for a,b in zip(g.local, offset)]
        assert math.dist(final, evidence["goal_world_m"]) <= .25
        evidence.update(passed=True, motion_revision_withheld=g.held, completed=completion, final_world_m=final,
                        moving_reference_count=len(moving), maximum_reference_error_pva=errors)
    except BaseException as exc:
        evidence["error"] = repr(exc)
        raise
    finally:
        for proc in children:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
        for proc in children:
            try:
                proc.wait(4)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        for log in logs:
            log.close()
        evidence["events"] = events
        (out/"result.json").write_text(json.dumps(evidence, indent=2)+"\n")
        print(json.dumps({k:v for k,v in evidence.items() if k != "events"}))
        g.destroy_node()
        rclpy.try_shutdown()
        claims.cleanup()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("as2_test_support", type=Path)
    p.add_argument("output", type=Path)
    a = p.parse_args()
    run(a.as2_test_support, a.output)
