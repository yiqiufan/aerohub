"""Read-only NavRL inference function; no navigation or motion publication."""
import math
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from uav_inference_interfaces.srv import InferNavrl

from .model_client import ModelClient, WorkerError
from .navrl_contract import request_payload, validate_result


class NavrlNode(Node):
    def __init__(self):
        super().__init__('navrl_inference')
        endpoint = self.declare_parameter('endpoint', 'http://127.0.0.1:18081').value
        timeout = self.declare_parameter('timeout_s', 0.2).value
        self.action_limit = self.declare_parameter('action_limit_mps',1.0).value
        if not math.isfinite(self.action_limit) or not 0<self.action_limit<=2.:
            raise ValueError('action_limit_mps must be in (0,2]')
        self.max_age = self.declare_parameter('max_input_age_s', 0.5).value
        self.max_skew = self.declare_parameter('max_input_skew_s', 0.05).value
        if any(not math.isfinite(v) for v in (timeout,self.max_age,self.max_skew)) or min(timeout,self.max_age) <= 0 or self.max_skew < 0:
            raise ValueError('timeout/age positive and skew nonnegative finite seconds required')
        self.client = ModelClient(endpoint, timeout)
        self.slot = threading.Lock()
        self.group = ReentrantCallbackGroup()
        self.clock_lock = threading.Lock()
        self.clock_state = (self.get_clock().now().nanoseconds, time.monotonic(), 0)
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.clock_timer = self.create_timer(0.05, self.observe_clock, clock=self.wall_clock)
        self.service = self.create_service(InferNavrl, 'inference/navrl/infer', self.infer, callback_group=self.group)

    def observe_clock(self):
        with self.clock_lock:
            now = self.get_clock().now().nanoseconds
            previous, progressed, generation = self.clock_state
            if now != previous:
                self.clock_state = (now, time.monotonic(), generation + int(now < previous))

    def check_clock(self):
        self.observe_clock()
        _, progressed, generation = self.clock_state
        if self.get_parameter('use_sim_time').value and time.monotonic()-progressed > self.max_age:
            raise ValueError('simulation clock stopped advancing')
        return generation

    def infer(self, request, response):
        response.request_id = request.request_id
        response.state_header = request.state_header
        response.lidar_header = request.lidar_header
        response.obstacles_header = request.obstacles_header
        if not self.slot.acquire(blocking=False):
            response.error_code, response.message = 'BUSY', 'another adapter request is active'
            return response
        try:
            generation = self.check_clock()
            started = self.get_clock().now().nanoseconds
            payload = request_payload(request, started, self.max_age, self.max_skew)
            result = self.client.request('/infer', payload)
            try:
                validate_result(result, request.request_id, self.action_limit)
            except (KeyError, TypeError, ValueError, OverflowError) as error:
                raise WorkerError('INVALID_RESULT', str(error)) from error
            now = self.get_clock().now().nanoseconds
            try:
                if self.check_clock() != generation:
                    raise ValueError('ROS clock epoch changed during inference')
                if now < started:
                    raise ValueError('ROS clock rolled back during inference')
                request_payload(request, now, self.max_age, self.max_skew)
            except ValueError as error:
                raise WorkerError('STALE_RESULT', str(error)) from error
            response.normalized_action = result['normalized_action']
            response.velocity_world = result['velocity_world']
            response.model_version, response.device = result['model_version'], result['device']
            response.success = True
        except ValueError as error:
            response.error_code, response.message = 'INVALID_INPUT', str(error)
        except WorkerError as error:
            response.error_code, response.message = error.code, str(error)
        finally:
            self.slot.release()
        return response


def main(args=None):
    rclpy.init(args=args)
    node = NavrlNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
