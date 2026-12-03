#!/usr/bin/env python3
"""Exercise the actual paired ROS node at 10 Hz and audit output headers."""
import argparse
import json
import os
import sqlite3
import subprocess
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from capture_all import stop


def stamp(m):
    return m.header.stamp.sec * 10 ** 9 + m.header.stamp.nanosec


def main():
    p = argparse.ArgumentParser()
    p.add_argument("dataset", type=Path)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--pairs", type=int, default=100)
    p.add_argument("--method", default="adaptive", choices=["adaptive", "blue_gate"])
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=False)
    db = sqlite3.connect(next((a.dataset / "bag").glob("*.db3")))
    topics = dict(db.execute("SELECT id,name FROM topics"))
    pending = {}
    pairs = []
    for tid, t, data in db.execute(
        "SELECT topic_id,timestamp,data FROM messages ORDER BY timestamp,id"
    ):
        if "/image_raw" not in topics[tid]:
            continue
        m = deserialize_message(data, Image)
        side = "left" if "/left/" in topics[tid] else "right"
        pending.setdefault(stamp(m), {})[side] = m
        if len(pending[stamp(m)]) == 2:
            pairs.append(pending.pop(stamp(m)))
        if len(pairs) >= a.pairs:
            break
    with (a.output / "node.log").open("w") as log:
        process = subprocess.Popen(
            [
                "/usr/bin/python3",
                str(Path(__file__).with_name("paired_enhancement_node.py")),
                "--method",
                a.method,
                "--log",
                str(a.output / "timing.csv"),
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        rclpy.init()
        node = Node("frontend_header_audit")
        outputs = {"left": {}, "right": {}}
        pubs = {
            s: node.create_publisher(Image, f"/camera/{s}/image_raw", 10)
            for s in outputs
        }
        subs = [
            node.create_subscription(
                Image,
                f"/camera/{s}/image_enhanced",
                lambda m, side=s: outputs[side].update({stamp(m): m.header.frame_id}),
                100,
            )
            for s in outputs
        ]

        def spin_until(t):
            while time.monotonic() < t:
                rclpy.spin_once(node, timeout_sec=0.005)

        try:
            deadline = time.monotonic() + 25
            while (
                min(pub.get_subscription_count() for pub in pubs.values()) < 1
                and time.monotonic() < deadline
            ):
                spin_until(time.monotonic() + 0.1)
            assert (
                min(pub.get_subscription_count() for pub in pubs.values()) > 0
            ), "Node did not become ready"
            begin = time.monotonic()
            for i, pair in enumerate(pairs):
                spin_until(begin + i * 0.1)
                for side, m in pair.items():
                    pubs[side].publish(m)
            spin_until(time.monotonic() + 3)
            expected = {
                s: {stamp(pair[s]): pair[s].header.frame_id for pair in pairs}
                for s in outputs
            }
            assert (
                outputs["left"].keys() == outputs["right"].keys()
            ), "Asymmetric stereo publication"
            assert all(
                expected[s].get(t) == frame
                for s in outputs
                for t, frame in outputs[s].items()
            ), "Altered timestamp/frame ID"
            report = {
                "sent_pairs": len(pairs),
                "received_pairs": len(outputs["left"]),
                "headers_preserved": True,
                "same_stereo_stamps": True,
                "input_rate_hz": 10.0,
            }
            (a.output / "smoke.json").write_text(json.dumps(report, indent=2))
            print(report)
            assert len(outputs["left"]) >= 0.95 * len(
                pairs
            ), "Below 95% online throughput; inspect timings"
        finally:
            stop(process)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
