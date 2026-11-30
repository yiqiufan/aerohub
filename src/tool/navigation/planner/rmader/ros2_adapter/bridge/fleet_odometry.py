#!/usr/bin/env python3
"""Translate one simulated vehicle's odometry into the common zero-yaw Blocks frame."""
from collections import deque
import math

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from tf2_msgs.msg import TFMessage


def main():
    rclpy.init()
    node = rclpy.create_node("fleet_odometry")
    vehicle = node.declare_parameter("vehicle", "drone0").value
    origin = node.declare_parameter("origin_enu", [0., 0., 0.]).value
    if not vehicle or len(origin) != 3 or not all(map(math.isfinite, origin)):
        raise ValueError("vehicle and a finite ENU origin are required")
    frame = vehicle + "/odom"
    transform = TransformStamped()
    transform.header.frame_id = "world"
    transform.child_frame_id = frame
    t = transform.transform.translation
    t.x, t.y, t.z = origin
    transform.transform.rotation.w = 1.
    static = node.create_publisher(TFMessage, "/rmader_scene/tf_static",
                                   QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    state = node.create_publisher(Odometry, "state", qos_profile_sensor_data)
    execution_pose = node.create_publisher(PoseStamped, f"/{vehicle}/rmader_execution_pose", qos_profile_sensor_data)
    queue = deque(maxlen=128)

    def odometry(msg):
        if msg.header.frame_id != frame or msg.child_frame_id != vehicle+"/base_link":
            return
        p = msg.pose.pose.position
        if not all(map(math.isfinite, (p.x, p.y, p.z))):
            return
        p.x += origin[0]
        p.y += origin[1]
        p.z += origin[2]
        msg.header.frame_id = "world"
        state.publish(msg)

    def enqueue(msg):
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        if not queue or stamp > queue[-1][0]:
            queue.append((stamp,msg))

    def deliver():
        now = node.get_clock().now().nanoseconds
        latest = None
        while queue and queue[0][0] <= now-80_000_000:
            latest = queue.popleft()
        if latest and now-latest[0] < 500_000_000:
            execution_pose.publish(latest[1])

    node.create_subscription(Odometry, f"/{vehicle}/sensor_measurements/odom", odometry, qos_profile_sensor_data)
    node.create_subscription(PoseStamped, f"/{vehicle}/self_localization/pose", enqueue, qos_profile_sensor_data)
    node.create_timer(.01, deliver)
    static.publish(TFMessage(transforms=[transform]))
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
