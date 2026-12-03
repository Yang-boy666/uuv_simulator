#!/usr/bin/env python3
"""Finite smoke check of the existing UUV fusion stack with the new frontend."""
import argparse
import json
import os
import subprocess
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from capture_all import stop


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    root = Path(__file__).resolve().parent
    with (args.output / "launch.log").open("w") as log:
        proc = subprocess.Popen(
            [
                "ros2",
                "launch",
                str(root / "live.launch.py"),
                "gui:=false",
                "profile:=low_light",
                "method:=adaptive",
                "enabled:=false",
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        rclpy.init()
        node = Node("live_stack_audit")
        counts = {}
        subs = []

        def count(topic):
            counts[topic] = counts.get(topic, 0) + 1

        for topic, cls in [
            ("/camera/left/image_enhanced", Image),
            ("/camera/right/image_enhanced", Image),
            ("/okvis_odometry", Odometry),
            ("/svin/aligned_odom", Odometry),
            ("/navigation/odom", Odometry),
        ]:
            subs.append(
                node.create_subscription(
                    cls, topic, lambda m, t=topic: count(t), qos_profile_sensor_data
                )
            )
        try:
            until = time.monotonic() + 30
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=0.1)
            report = {
                "topic_message_counts": counts,
                "autonomy_enabled": False,
                "scope": "integration smoke test, not navigation accuracy or task completion",
            }
            (args.output / "smoke.json").write_text(json.dumps(report, indent=2))
            print(report)
            assert all(
                counts.get(t, 0) > 10
                for t in [
                    "/camera/left/image_enhanced",
                    "/camera/right/image_enhanced",
                    "/okvis_odometry",
                    "/navigation/odom",
                ]
            )
        finally:
            stop(proc)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
