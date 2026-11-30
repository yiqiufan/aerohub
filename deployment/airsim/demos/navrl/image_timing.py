"""Read-only publisher-container image/clock arrival probe, supplied on stdin."""
import json
import time
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
rclpy.init();node=rclpy.create_node('navrl_source_image_probe')
node.set_parameters([Parameter('use_sim_time',value=True)])
def sample(msg):
    now=node.get_clock().now().nanoseconds;stamp=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
    print(json.dumps({'wall':time.monotonic(),'ros_ns':now,'image_ns':stamp,'age_ms':(now-stamp)/1e6}),flush=True)
node.create_subscription(Image,'/drone0/sensor_measurements/FrontCamera/depth_planar/image',sample,qos_profile_sensor_data)
end=time.monotonic()+25
try:
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
finally:node.destroy_node();rclpy.try_shutdown()
