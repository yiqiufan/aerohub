"""Read-only DDS check for the two onboard containers. No activation or flight requests."""
import json
import time
import rclpy
from rclpy.action import ActionClient
from uav_planner_interfaces.action import FollowTimedPath


def main():
    rclpy.init()
    node = rclpy.create_node("rmader_pair_graph_check")
    clients = [ActionClient(node, FollowTimedPath, f"/drone{i}/follow_timed_path") for i in range(2)]
    deadline = time.monotonic()+45
    try:
        while True:
            nodes = set(node.get_node_names_and_namespaces())
            checks = {}
            for i, client in enumerate(clients):
                ns = f"/agent_{i+1}"
                peer = f"/agent_{2-i}"
                receivers = node.get_subscriptions_info_by_topic(ns+"/trajs")
                checks[ns] = {
                    "planner":("planner",ns) in nodes,
                    "adapter":("online_adapter",ns) in nodes,
                    "odometry":("fleet_odometry",ns) in nodes,
                    "peer_subscribed":any(e.node_name=="planner" and e.node_namespace==peer for e in receivers),
                    "execution_server":client.server_is_ready(),
                }
            passed = all(all(values.values()) for values in checks.values())
            if passed or time.monotonic() >= deadline:
                print(json.dumps({"passed":passed,"endpoints":checks}, indent=2))
                return 0 if passed else 1
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
