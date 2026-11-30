#!/usr/bin/env python3
"""Gate immutable RMADER proposals on the installed FollowTimedPath behavior."""
import hashlib
import json
import math
import os
from pathlib import Path
import time
import uuid

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import serialize_message
from rclpy.time import Time
from rmader_msgs.msg import ExecutionReceipt, ExecutionRequest
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException
from uav_planner_interfaces.action import FollowTimedPath
from uav_planner_interfaces.action._follow_timed_path import FollowTimedPath_SendGoal
from uav_planner_interfaces.msg import TimedTrajectoryPoint
from unique_identifier_msgs.msg import UUID

from curve import samples, transformed


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def stamp(seconds_value, target):
    target.sec, target.nanosec = divmod(round(seconds_value * 1e9), 10**9)


class Adapter(Node):
    def __init__(self, **kwargs):
        super().__init__("online_adapter", **kwargs)
        self.agent = self.declare_parameter("agent_id", 1).value
        self.vehicle = self.declare_parameter("vehicle", "drone0").value
        self.session = self.declare_parameter("execution_session", "").value
        directory = self.declare_parameter("execution_state_dir", "").value
        self.lead = self.declare_parameter("lead_seconds", 0.06).value
        self.ack_timeout = self.declare_parameter("ack_timeout_seconds", 0.30).value
        speed = self.declare_parameter("max_speed", 10.).value
        if (not self.session or not directory or not self.vehicle or self.agent < 1
                or not all(math.isfinite(x) and x > 0 for x in (self.lead, self.ack_timeout, speed))):
            raise ValueError("invalid adapter configuration; explicit session and state directory required")
        self.speed = speed
        self.frame = self.vehicle + "/odom"
        self.goal_id = UUID(uuid=list(uuid.uuid4().bytes))
        self.task = f"rmader/{self.session}/{self.agent}/{bytes(self.goal_id.uuid).hex()}"
        self.action_name = f"/{self.vehicle}/follow_timed_path"
        self.action = ActionClient(self, FollowTimedPath, self.action_name)
        self.result_client = self.create_client(FollowTimedPath.Impl.GetResultService, self.action_name+"/_action/get_result")
        self.modify = self.create_client(FollowTimedPath_SendGoal, self.action_name+"/_behavior/modify")
        self.receipts = self.create_publisher(ExecutionReceipt, "execution_receipt", 10)
        latched = QoSProfile(depth=16, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.faults = self.create_publisher(String, "execution_fault", latched)
        self.completions = self.create_publisher(String, "execution_completed", latched)
        self.tf = Buffer()
        for topic in ("/tf_static", f"/{self.vehicle}/tf_static"):
            self.create_subscription(TFMessage, topic, self.static_tf, latched)
        self.create_subscription(ExecutionRequest, "execution_request", self.request, 10)
        # Raw feedback also arrives when the initial SendGoal reply is lost.
        self.create_subscription(FollowTimedPath.Impl.FeedbackMessage,
                                 self.action_name+"/_action/feedback", self.feedback, 10)
        self.records = {}
        self.pending = None
        self.last_revision = -1
        self.started = False
        self.terminal = False
        self.result_future = None
        self.dispatched = 0
        # Acquire before sending anything. A second process in the same run
        # cannot distinguish lost responses from unattempted requests.
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        key = hashlib.sha256(f"{self.session}\0{self.agent}".encode()).hexdigest()
        self.restarted = False
        try:
            with (directory/key).open("x") as claim:
                claim.write(self.task+"\n")
                claim.flush()
                os.fsync(claim.fileno())
            fd = os.open(directory, os.O_RDONLY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)
        except FileExistsError:
            self.restarted = True
            self.fault("same session/agent already claimed; reconcile previous executor")
        self.create_timer(.025, self.poll, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def static_tf(self, message):
        for edge in message.transforms:
            self.tf.set_transform_static(edge, self.vehicle)

    def fault(self, reason):
        self.get_logger().error(reason)
        self.faults.publish(String(data=reason))

    def publish(self, revision, status, reason):
        self.receipts.publish(ExecutionReceipt(session_id=self.session, agent_id=self.agent,
                              revision=revision, status=status, reason=reason))

    def conclude(self, rev, status, reason):
        rec = self.records[rev]
        if rec["status"] in (ExecutionReceipt.APPLIED, ExecutionReceipt.REJECTED):
            return
        rec.update(status=status, reason=reason)
        if status != ExecutionReceipt.UNKNOWN:
            self.pending = None
            rec.pop("request", None)
        if status == ExecutionReceipt.APPLIED:
            self.started = True
            if rev == 0 and self.result_future is None:
                query = FollowTimedPath.Impl.GetResultService.Request(goal_id=self.goal_id)
                self.result_future = self.result_client.call_async(query)
                self.result_future.add_done_callback(self.finished)
        self.publish(rev, status, reason)

    def request(self, msg):
        tr = msg.trajectory
        if msg.session_id != self.session or tr.id != self.agent or tr.traj_id < 0:
            return
        rev = tr.traj_id
        if self.restarted:
            self.publish(rev, ExecutionReceipt.UNKNOWN, "existing session claim")
            return
        digest = hashlib.sha256(serialize_message(msg)).digest()
        if rev in self.records:
            rec = self.records[rev]
            if rec["digest"] != digest:
                self.publish(rev, ExecutionReceipt.UNKNOWN, "revision payload changed")
            elif rec["status"]:
                self.publish(rev, rec["status"], rec["reason"])
            return
        if self.pending is not None or rev < self.last_revision:
            self.publish(rev, ExecutionReceipt.UNKNOWN, "overlapping or older request")
            return
        self.records[rev] = {"digest": digest, "status": 0, "reason": "", "sent": None,
                             "request": msg}
        self.pending = rev
        self.last_revision = rev
        if self.terminal or ((rev != 0) != self.started):
            self.conclude(rev, ExecutionReceipt.REJECTED, "action sequence unavailable")
            return
        self.poll()

    def poll(self):
        rev = self.pending
        if rev is None:
            return
        rec = self.records[rev]
        if rec["sent"] is not None:
            if not rec["status"] and time.monotonic()-rec["sent"] >= self.ack_timeout:
                self.conclude(rev, ExecutionReceipt.UNKNOWN, "awaiting matching executor evidence")
            return
        msg, now = rec["request"], self.get_clock().now().nanoseconds / 1e9
        tr = msg.trajectory
        cut = now + self.lead
        if rev and cut > seconds(msg.splice_time):
            self.conclude(rev, ExecutionReceipt.REJECTED, "splice expired before dispatch")
            return
        if not self.action.server_is_ready() or (rev and not self.modify.service_is_ready()):
            return
        if tr.header.frame_id != "world" or not tr.is_agent or tr.is_committed or (not rev and msg.is_final):
            self.conclude(rev, ExecutionReceipt.REJECTED, "invalid RMADER proposal")
            return
        try:
            tf = self.tf.lookup_transform(self.frame, "world", Time()).transform
        except TransformException:
            return
        try:
            goal = FollowTimedPath.Goal()
            p = goal.path
            p.interface_version, p.task_id, p.vehicle_id = 1, self.task, self.vehicle
            p.revision, p.valid_fields, p.max_speed, p.frame_id = rev+1, 3, self.speed, self.frame
            stamp(tr.time_created, p.generated_at)
            stamp(cut, p.valid_from)
            points = samples(tr.pwp, cut, rev == 0)
            if msg.is_final:
                p.is_final = True
                points.pop()  # Final actions complete at the native last knot.
            for t, values in points:
                point = TimedTrajectoryPoint()
                stamp(t-cut, point.time_from_start)
                position, velocity, acceleration = transformed(values, tf)
                point.position.x, point.position.y, point.position.z = position
                point.velocity.x, point.velocity.y, point.velocity.z = velocity
                point.acceleration.x, point.acceleration.y, point.acceleration.z = acceleration
                p.points.append(point)
        except (ValueError, OverflowError, AssertionError) as exc:
            self.conclude(rev, ExecutionReceipt.REJECTED, "pre-dispatch: "+str(exc))
            return
        rec["sent"] = time.monotonic()
        del rec["request"]
        self.dispatched += 1
        try:
            if rev == 0:
                future = self.action.send_goal_async(goal, goal_uuid=self.goal_id)
            else:
                future = self.modify.call_async(FollowTimedPath_SendGoal.Request(goal_id=self.goal_id, goal=goal))
            future.add_done_callback(lambda done: self.response(rev, done))
        except Exception as exc:
            self.conclude(rev, ExecutionReceipt.UNKNOWN, "dispatch outcome unknown: "+str(exc))

    def response(self, rev, future):
        try:
            answer = future.result()
            accepted = answer.accepted
        except Exception as exc:
            self.conclude(rev, ExecutionReceipt.UNKNOWN, "reply unavailable: "+str(exc))
            return
        status = ExecutionReceipt.APPLIED if accepted else ExecutionReceipt.REJECTED
        self.conclude(rev, status, "FollowTimedPath accepted" if accepted else "FollowTimedPath rejected")

    def feedback(self, message):
        rev = message.feedback.revision-1
        if (bytes(message.goal_id.uuid) == bytes(self.goal_id.uuid)
                and message.feedback.task_id == self.task and rev == self.pending
                and self.records[rev]["sent"] is not None):
            self.conclude(rev, ExecutionReceipt.APPLIED, "matching action feedback")

    def finished(self, future):
        self.terminal = True
        try:
            response = future.result()
            result = response.result
            if response.status == GoalStatus.STATUS_SUCCEEDED and result.success and result.reason == "COMPLETED":
                data = dict(session_id=self.session, agent_id=self.agent, revision=result.revision-1,
                            task_id=self.task, action_uuid=bytes(self.goal_id.uuid).hex(), reason=result.reason)
                self.completions.publish(String(data=json.dumps(data)))
            else:
                self.fault(f"FollowTimedPath terminal revision {result.revision}: {result.reason}")
            if self.pending == result.revision-1 and self.records[self.pending]["sent"] is not None:
                self.conclude(self.pending, ExecutionReceipt.APPLIED, "matching action terminal revision")
        except Exception as exc:
            self.fault("FollowTimedPath result unavailable: "+str(exc))


def main():
    rclpy.init()
    adapter = Adapter()
    try:
        rclpy.spin(adapter)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        adapter.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
