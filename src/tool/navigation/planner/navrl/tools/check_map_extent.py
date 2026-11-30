#!/usr/bin/env python3
"""Actual legacy ray service on an empty/unknown map; bounds diagnostic, not flight."""
import json,math
import rclpy
from map_manager.srv import RayCast
rclpy.init();node=rclpy.create_node('navrl_extent_probe')
try:
 client=node.create_client(RayCast,'occupancy_map/raycast');assert client.wait_for_service(timeout_sec=10)
 request=RayCast.Request();request.position.y=8.2;request.position.z=2.;request.start_angle=math.pi/2
 request.range=4.;request.hres=10.;request.vfov_min=-10.;request.vfov_max=20.;request.vbeams=4
 future=client.call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=3);response=future.result();assert response is not None
 point=response.points[3:6];distance=math.dist([0.,8.2,2.],point)
 print(json.dumps(dict(scope='empty unknown grid and legacy ray semantics only; no fresh sensor or navigation acceptance',origin=[0.,8.2,2.],forward_hit=list(point),forward_distance_m=distance),indent=2))
finally:node.destroy_node();rclpy.try_shutdown()
