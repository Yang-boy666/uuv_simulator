#!/usr/bin/env python3
"""Timestamp-ordered replay. Ground truth is deliberately never published."""
import argparse
from array import array
import csv
import json
import sqlite3
import time
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistWithCovarianceStamped
from okvis_ros.msg import SvinHealth


class Replay(Node):
    def __init__(self, args):
        super().__init__("controlled_replay")
        self.args = args
        self.streams = []
        self.counts = {}
        qos = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE)
        self.types = {
            "/camera/left/image_raw": Image,
            "/camera/right/image_raw": Image,
            "/imu/data_raw": Imu,
            "/dvl/velocity": TwistWithCovarianceStamped,
            "/depth/odom": Odometry,
        }
        self.pubs = {
            t: self.create_publisher(cls, t, qos) for t, cls in self.types.items()
        }
        self.clock = self.create_publisher(Clock, "/clock", qos)
        for topic, name in [
            ("/okvis_odometry", "vio"),
            ("/navigation/odom", "fusion"),
            ("/svin/aligned_odom", "aligned"),
        ]:
            file = (args.output / (name + ".csv")).open("x", newline="")
            self.streams.append(file)
            writer = csv.writer(file)
            writer.writerow(["t", "x", "y", "z", "qx", "qy", "qz", "qw"])
            self.create_subscription(
                Odometry, topic, lambda m, w=writer, n=name: self.odom(m, w, n), qos
            )
        file = (args.output / "health.csv").open("x", newline="")
        self.streams.append(file)
        self.health = csv.writer(file)
        self.health.writerow(
            ["t", "tracking_ok", "published_landmarks", "new_keypoints"]
        )
        self.create_subscription(SvinHealth, "/svin_health", self.health_cb, qos)

    def odom(self, m, w, name):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        w.writerow(
            [
                m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                p.x,
                p.y,
                p.z,
                q.x,
                q.y,
                q.z,
                q.w,
            ]
        )
        self.counts[name] = self.counts.get(name, 0) + 1

    def health_cb(self, m):
        self.health.writerow(
            [
                m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                int(m.is_tracking_ok),
                m.num_tracked_kps,
                m.new_kps,
            ]
        )

    def spin_until(self, deadline):
        while time.monotonic() < deadline:
            rclpy.spin_once(
                self, timeout_sec=min(0.005, max(0, deadline - time.monotonic()))
            )

    def run(self):
        db = sqlite3.connect(
            f'file:{next((self.args.dataset/"bag").glob("*.db3"))}?mode=ro', uri=True
        )
        images = sqlite3.connect(
            f"file:{self.args.dataset}/prepared/images.db3?mode=ro", uri=True
        )
        topics = dict(db.execute("SELECT id,name FROM topics"))
        pairs = {
            t
            for t, in images.execute(
                "SELECT timestamp FROM images WHERE method='adaptive' AND side='left'"
            )
        }
        # Same complete stereo timestamps for every method, including raw.
        rows = db.execute(
            'SELECT topic_id,timestamp,data FROM messages ORDER BY timestamp,CASE WHEN topic_id=(SELECT id FROM topics WHERE name="/imu/data_raw") THEN 0 ELSE 1 END,id'
        )
        t0 = db.execute("SELECT MIN(timestamp) FROM messages").fetchone()[0]
        self.spin_until(time.monotonic() + 3.0)
        if min(self.pubs[t].get_subscription_count() for t in list(self.types)[:3]) < 1:
            raise RuntimeError("Stereo/IMU subscribers not ready")
        begin = time.monotonic()
        previous = {}
        skipped = {}
        published = {}
        max_lag = 0.0
        for tid, stamp, data in rows:
            topic = topics[tid]
            if topic not in self.types:
                continue
            if stamp <= previous.get(topic, -1):
                skipped[topic] = skipped.get(topic, 0) + 1
                continue
            previous[topic] = stamp
            cls = self.types[topic]
            if cls is Image and stamp not in pairs:
                continue
            message = deserialize_message(data, cls)
            if cls is Image and self.args.method != "raw":
                side = "left" if "/left/" in topic else "right"
                blob = images.execute(
                    "SELECT png FROM images WHERE method=? AND timestamp=? AND side=?",
                    (self.args.method, stamp, side),
                ).fetchone()[0]
                im = cv2.imdecode(np.frombuffer(blob, np.uint8), cv2.IMREAD_COLOR)[
                    :, :, ::-1
                ].copy()
                message.encoding = "rgb8"
                message.step = message.width * 3
                message.data = array("B", im.tobytes())
            deadline = begin + (stamp - t0) * 1e-9 / self.args.rate
            self.spin_until(deadline)
            max_lag = max(max_lag, time.monotonic() - deadline)
            clock = Clock()
            clock.clock.sec = stamp // 10 ** 9
            clock.clock.nanosec = stamp % 10 ** 9
            self.clock.publish(clock)
            self.pubs[topic].publish(message)
            published[topic] = published.get(topic, 0) + 1
            rclpy.spin_once(self, timeout_sec=0.0)
        self.spin_until(time.monotonic() + 3.0)
        for file in self.streams:
            file.flush()
            file.close()
        (self.args.output / "replay.json").write_text(
            json.dumps(
                {
                    "method": self.args.method,
                    "rate": self.args.rate,
                    "published": published,
                    "output_counts": self.counts,
                    "nonmonotonic_skipped": skipped,
                    "max_schedule_lag_seconds": max_lag,
                    "complete_pairs": len(pairs),
                    "truth_published": False,
                },
                indent=2,
            )
        )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--dataset", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument(
        "--method",
        choices=["raw", "clahe", "mobileie", "adaptive", "gamma_clahe"],
        required=True,
    )
    p.add_argument("--rate", type=float, default=0.6)
    a = p.parse_args()
    rclpy.init()
    node = Replay(a)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
