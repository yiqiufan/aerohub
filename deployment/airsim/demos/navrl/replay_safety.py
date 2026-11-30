"""Replay one captured checked-safety request in an isolated ROS domain, no motion."""
import argparse
import json
from pathlib import Path
import rclpy
from geometry_msgs.msg import Vector3,Point
from navigation_runner.srv import GetSafeActionChecked
parser=argparse.ArgumentParser();parser.add_argument('input',type=Path);args=parser.parse_args()
record=json.loads(args.input.read_text());rclpy.init();node=rclpy.create_node('navrl_safety_replay')
def v(row,kind=Vector3):return kind(x=float(row[0]),y=float(row[1]),z=float(row[2]))
try:
    client=node.create_client(GetSafeActionChecked,'safe_action/get_checked_action')
    assert client.wait_for_service(timeout_sec=10)
    request=GetSafeActionChecked.Request();request.agent_position=v(record['position'],Point);request.agent_velocity=v(record['velocity'])
    request.agent_size=float(record['radius']);request.max_velocity=float(record['max_speed']);request.rl_velocity=v(record['preferred'])
    request.laser_range=4.;request.laser_res=10.;request.laser_points=[float(x) for p in record['raypoints'] for x in p]
    request.obs_position=[v(p[:3]) for p in record['obstacles']];request.obs_velocity=[v(p[3:6]) for p in record['obstacles']];request.obs_size=[v(p[6:]) for p in record['obstacles']]
    future=client.call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=3);response=future.result()
    print(json.dumps({'success':response.success,'code':response.error_code,'message':response.message,
                      'velocity':[response.safe_action.x,response.safe_action.y,response.safe_action.z]},indent=2))
finally:node.destroy_node();rclpy.try_shutdown()
