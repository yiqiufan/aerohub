#!/usr/bin/env python3
"""Native safety on saved physical observations with acknowledged speed caps.
Offline local certificates, including saved rejection geometry; no motion.
"""
import json,math,struct
from pathlib import Path
import rclpy
from geometry_msgs.msg import Point,Vector3
from navigation_runner.srv import GetSafeActionChecked

def vec(v,cls=Vector3):
 x=cls();x.x,x.y,x.z=map(float,v);return x
rows=[json.loads(x) for x in Path('/input/calculation.jsonl').read_text().splitlines()]
samples=[x['policy_sample'] for x in rows if x.get('policy_sample') and 'raypoints' in x['policy_sample']]
samples=samples[::max(1,len(samples)//16)][:16]
assert samples
regression=Path('/regression/safety-reject.json')
if regression.exists():
    failed=json.loads(regression.read_text())
    samples.append(dict(failed,robot_radius=failed['radius']))
rclpy.init();node=rclpy.create_node('session_speed_safety_probe')
client=node.create_client(GetSafeActionChecked,'safe_action/get_checked_action')
assert client.wait_for_service(timeout_sec=15)
answers=[]
try:
 for requested in (.5,.65,.8,1.):
  cap=min(requested,struct.unpack('f',struct.pack('f',requested))[0])
  for sample in samples:
   req=GetSafeActionChecked.Request();req.agent_position=vec(sample['position'],Point);req.agent_velocity=vec(sample['velocity'])
   req.agent_size=float(sample['robot_radius']);req.max_velocity=cap;req.rl_velocity=vec(sample['preferred'])
   req.laser_points=[float(v) for point in sample['raypoints'] for v in point];req.laser_range=4.;req.laser_res=10.
   req.obs_position=[vec(o[:3]) for o in sample['obstacles']];req.obs_velocity=[vec(o[3:6]) for o in sample['obstacles']];req.obs_size=[vec(o[6:9]) for o in sample['obstacles']]
   f=client.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=3);assert f.done()
   response=f.result();assert response.success,response.message
   velocity=[response.safe_action.x,response.safe_action.y,response.safe_action.z]
   assert all(abs(v)<=cap for v in velocity),(cap,velocity)
   answers.append(dict(requested=requested,cap=cap,velocity=velocity))
 print(json.dumps(dict(scope=__doc__,cases=answers)))
finally:node.destroy_node();rclpy.try_shutdown()
