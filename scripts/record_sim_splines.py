"""Explicitly select the published spline type when DDS sees two topic types."""
import os
import sys
import json
import time
from pathlib import Path
if __name__ == "__main__":
    if os.environ.get('ROS_DOMAIN_ID') != '216' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('requires isolated sim')
    import rclpy
    from scan_planner_msgs.msg import Bspline
    from rosidl_runtime_py.convert import message_to_ordereddict
    rclpy.init()
    node = rclpy.create_node('research_spline_archive')
    folder = Path(sys.argv[1])
    with (folder/'splines.jsonl').open('x', buffering=1) as out:
        def capture(msg):
            print(json.dumps([time.time_ns(),message_to_ordereddict(msg)]),file=out)
        node.create_subscription(Bspline, '/planning/bspline', capture, 100)
        while rclpy.ok() and not (folder/'finished').exists():
            rclpy.spin_once(node,timeout_sec=.5)
    node.destroy_node()
    rclpy.shutdown()
