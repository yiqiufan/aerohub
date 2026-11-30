#!/usr/bin/env python3
"""Actual DDS + HTTP + CUDA contract test using generated InferNavrl types."""
import copy
import json
import threading
import rclpy
from rclpy.executors import MultiThreadedExecutor
from uav_inference_interfaces.srv import InferNavrl
from uav_inference.navrl_node import NavrlNode

rclpy.init()
node = NavrlNode()
client_node = rclpy.create_node('navrl_inference_contract_client')
executor = MultiThreadedExecutor(num_threads=4)
executor.add_node(node); executor.add_node(client_node)
thread = threading.Thread(target=executor.spin)
thread.start()
results = []
try:
    client = client_node.create_client(InferNavrl, 'inference/navrl/infer')
    assert client.wait_for_service(timeout_sec=10)
    for label, expected in [('valid',''),('stale','INVALID_INPUT'),('future','INVALID_INPUT'),
                            ('missing_stamp','INVALID_INPUT'),('skew','INVALID_INPUT'),
                            ('frame_mismatch','INVALID_INPUT'),('zero_direction','INVALID_INPUT'),
                            ('invalid_lidar','INVALID_INPUT'),('valid_again','')]:
        req = InferNavrl.Request()
        req.request_id = label
        stamp = client_node.get_clock().now().to_msg()
        for h in [req.state_header, req.lidar_header, req.obstacles_header]:
            h.frame_id = 'odom'; h.stamp = copy.deepcopy(stamp)
        req.state = [1.,0.,0.,3.,0.,.2,-.1,0.]
        req.lidar = [0.]*144
        req.dynamic_obstacle = [0.]*50
        req.direction = [1.,0.,0.]
        if label == 'stale':
            for h in [req.state_header,req.lidar_header,req.obstacles_header]:h.stamp.sec -= 2
        if label == 'future':req.state_header.stamp.sec += 2
        if label == 'missing_stamp':req.lidar_header.stamp.sec = 0;req.lidar_header.stamp.nanosec = 0
        if label == 'skew':
            t = req.obstacles_header.stamp.sec*1000000000+req.obstacles_header.stamp.nanosec-100000000
            req.obstacles_header.stamp.sec, req.obstacles_header.stamp.nanosec = divmod(t,1000000000)
        if label == 'frame_mismatch':req.obstacles_header.frame_id = 'map'
        if label == 'zero_direction':req.direction = [0.,0.,0.]
        if label == 'invalid_lidar':req.lidar = [5.]*144
        future = client.call_async(req)
        event = threading.Event(); future.add_done_callback(lambda _:event.set())
        assert event.wait(10), label+': DDS response timeout'
        response = future.result()
        assert response.success == (expected == ''), (label,response.error_code,response.message)
        assert response.error_code == expected, (label,response.error_code)
        assert response.request_id == label
        for field in ['state_header','lidar_header','obstacles_header']:
            assert getattr(response,field) == getattr(req,field), field+': source header lost'
        if response.success:
            assert response.device == 'cuda'
            assert response.model_version.startswith('sha256:51fa3dbd')
        results.append(dict(case=label,success=response.success,error_code=response.error_code,
                            device=response.device,velocity_world=list(map(float,response.velocity_world))))
    print(json.dumps(dict(scope='actual DDS/HTTP/CUDA with synthetic encoded tensors; no real sensors or motion',cases=results),indent=2))
finally:
    executor.shutdown()
    thread.join(timeout=5)
    client_node.destroy_node();node.destroy_node()
    rclpy.shutdown()
