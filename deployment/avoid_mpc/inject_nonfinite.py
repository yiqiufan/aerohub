"""Verification-only replacement IMU after the owned real sensor group is stopped.

Run in the workstation test role, never as an algorithm dependency. Domain and
/evidence must identify one owned sensor-loss test. No AirSim movement APIs.
"""
import json
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String


def main():
    rclpy.init();node=Node('avoid_nonfinite_verification',parameter_overrides=[Parameter('use_sim_time',value=True)])
    out=Path('/evidence');events=[];detected=False
    def status(message):
        nonlocal detected
        if 'non-finite dynamics input' in message.data:
            detected=True;events.append({'event':'native_rejected','wall':time.monotonic(),'ros':node.get_clock().now().nanoseconds/1e9,'status':message.data})
    node.create_subscription(String,'/drone0/avoid_mpc/status',status,10)
    publisher=node.create_publisher(Imu,'/drone0/sensor_measurements/imu/data',qos_profile_sensor_data)
    deadline=time.monotonic()+90
    while not(out/'injected-sensors').exists():
        if time.monotonic()>deadline:raise TimeoutError('owned sensor stop marker absent')
        rclpy.spin_once(node,timeout_sec=.005)
    if publisher.get_subscription_count()<1:raise RuntimeError('real algorithm IMU consumer absent')
    deadline=time.monotonic()+.15;count=0
    while time.monotonic()<deadline and not detected:
        msg=Imu();msg.header.stamp=node.get_clock().now().to_msg();msg.header.frame_id='drone0/imu'
        msg.orientation.w=1.;msg.linear_acceleration.x=float('nan');msg.linear_acceleration.z=9.81
        publisher.publish(msg);count+=1;rclpy.spin_once(node,timeout_sec=.005)
    end=time.monotonic()+2
    while not detected and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
    report={'injected_messages':count,'native_nonfinite_rejection_observed':detected,'events':events,
            'fault_order':'real sensor group SIGSTOP confirmed, then explicit nonfinite IMU; stale protection follows independently'}
    (out/'nonfinite-injection.json').write_text(json.dumps(report,indent=2)+'\n')
    node.destroy_node();rclpy.try_shutdown()
    if not detected:raise RuntimeError('No evidence of native nonfinite-input rejection')


if __name__=='__main__':main()
