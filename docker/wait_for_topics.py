"""Wait for real ROS messages, rather than only checking the discovery graph."""

import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=30)
    parser.add_argument('topics', nargs='+')
    args = parser.parse_args()
    rclpy.init()
    node = Node('auto_mcp_readiness')
    pending = set(args.topics)
    subscribed = set()
    subscriptions = []
    deadline = time.monotonic() + args.timeout
    try:
        while pending and time.monotonic() < deadline:
            for name, types in node.get_topic_names_and_types():
                if name in pending and name not in subscribed:
                    subscriptions.append(node.create_subscription(
                        get_message(types[0]), name,
                        lambda msg, topic=name: pending.discard(topic),
                        qos_profile_sensor_data,
                    ))
                    subscribed.add(name)
            rclpy.spin_once(node, timeout_sec=0.1)
        if pending:
            raise SystemExit(f'No messages received on: {sorted(pending)}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
