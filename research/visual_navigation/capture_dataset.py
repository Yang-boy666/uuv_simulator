#!/usr/bin/env python3
"""Record all estimator inputs and truth. Truth drives only the motion fixture.

The motion fixture is NOT a navigation/control result. All methods replay the
same captured observations; truth is never published to the estimator.
"""
import argparse
import json
import math
import time
from pathlib import Path
import numpy as np
import rclpy
import rosbag2_py
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Image, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistWithCovarianceStamped
from std_msgs.msg import Float64, Bool

TOPICS = {
    "/camera/left/image_raw": Image,
    "/camera/right/image_raw": Image,
    "/imu/data_raw": Imu,
    "/ground_truth/odom": Odometry,
    "/dvl/velocity": TwistWithCovarianceStamped,
    "/depth/odom": Odometry,
}
TYPES = {
    Image: "sensor_msgs/msg/Image",
    Imu: "sensor_msgs/msg/Imu",
    Odometry: "nav_msgs/msg/Odometry",
    TwistWithCovarianceStamped: "geometry_msgs/msg/TwistWithCovarianceStamped",
}


class Capture(Node):
    def __init__(self, args):
        super().__init__(
            "underwater_dataset_capture",
            automatically_declare_parameters_from_overrides=True,
        )
        self.args = args
        self.start = None
        self.latest = None
        self.counts = {}
        self.last = {}
        self.nonmonotonic = {}
        self.done = False
        self.writer = rosbag2_py.SequentialWriter()
        self.writer.open(
            rosbag2_py.StorageOptions(
                uri=str(args.output / "bag"), storage_id="sqlite3"
            ),
            rosbag2_py.ConverterOptions("", ""),
        )
        qos = QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic, cls in TOPICS.items():
            self.writer.create_topic(
                rosbag2_py.TopicMetadata(
                    name=topic, type=TYPES[cls], serialization_format="cdr"
                )
            )
            topic_qos = (
                QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
                if cls is Image
                else qos
            )
            self.create_subscription(
                cls, topic, lambda msg, t=topic: self.record(t, msg), topic_qos
            )
        self.pubs = [
            self.create_publisher(Float64, f"/pipeline_uuv/cmd_thruster{i}", 10)
            for i in range(1, 7)
        ]
        self.allocate = np.linalg.pinv(
            np.array(
                [
                    [0.7071068] * 4 + [0, 0],
                    [0.7071068, -0.7071068, -0.7071068, 0.7071068, 0, 0],
                    [0, 0, 0, 0, 1, -1],
                    [0.1665, -0.1665, 0.175, -0.175, 0, 0],
                ]
            )
        )
        self.create_timer(0.05, self.control)
        self.wall_start = time.monotonic()

    def record(self, topic, msg):
        stamp = msg.header.stamp.sec * 10 ** 9 + msg.header.stamp.nanosec
        if stamp <= 0:
            return
        if topic == "/ground_truth/odom":
            self.latest = msg
        # Start only when both stereo images and the IMU are available.
        self.counts[topic] = self.counts.get(topic, 0) + 1
        if self.start is None and all(t in self.counts for t in list(TOPICS)[:4]):
            self.start = stamp * 1e-9
        if self.start is None:
            return
        if stamp <= self.last.get(topic, -1):
            self.nonmonotonic[topic] = self.nonmonotonic.get(topic, 0) + 1
        self.last[topic] = stamp
        self.writer.write(topic, serialize_message(msg), stamp)
        if stamp * 1e-9 - self.start >= self.args.duration:
            self.done = True

    def control(self):
        if self.latest is None or self.start is None:
            return
        m = self.latest
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        t = self.get_clock().now().nanoseconds * 1e-9 - self.start
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        # Smooth acceleration with enough visual/inertial excitation; stop before bend.
        elapsed = max(0.0, t - 5.0)
        displacement = 0.09 * (elapsed - 2 * (1 - math.exp(-elapsed / 2)))
        target = np.array(
            [
                -8.5 + min(3.6, displacement),
                -4.90,
                -4.0 + 0.035 * math.sin(0.35 * elapsed),
            ]
        )
        pos = np.array([p.x, p.y, p.z])
        vel = np.zeros(3)
        now = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if hasattr(self, "previous") and now > self.previous[0]:
            vel = (pos - self.previous[1]) / (now - self.previous[0])
        self.previous = (now, pos)
        world = np.clip(8 * (target - pos) - 5 * vel, [-4, -3, -7], [4, 3, 7])
        c, s = math.cos(yaw), math.sin(yaw)
        command = np.array(
            [
                c * world[0] + s * world[1],
                -s * world[0] + c * world[1],
                world[2] - 4.5,
                np.clip(-3 * yaw, -1, 1),
            ]
        )
        self.send(self.allocate @ command)

    def send(self, values):
        for pub, value in zip(self.pubs, values):
            pub.publish(Float64(data=float(value)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--duration", type=float, default=50.0)
    args, ros = parser.parse_known_args()
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init(args=ros)
    node = Capture(args)
    try:
        while not node.done and time.monotonic() - node.wall_start < 240:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.send(np.zeros(6))
        metadata = {
            "completed": node.done,
            "duration_requested": args.duration,
            "start": node.start,
            "counts_received": node.counts,
            "nonmonotonic": node.nonmonotonic,
            "truth_usage": "motion fixture and evaluation only; not a closed-loop navigation experiment",
        }
        (args.output / "capture.json").write_text(json.dumps(metadata, indent=2))
        del node.writer
        node.destroy_node()
        rclpy.shutdown()
    if not metadata["completed"]:
        raise SystemExit("Capture did not complete; inspect logs.")


if __name__ == "__main__":
    main()
