#!/usr/bin/env python3
"""Bounded online stereo frontend. Preserves both headers and one joint choice."""
import argparse
from array import array
import copy
import csv
import queue
import threading
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from frontend import Frontend, rgb
from blue_gate import choose_pair


class PairedEnhancement(Node):
    def __init__(self, args):
        super().__init__(
            "paired_enhancement", automatically_declare_parameters_from_overrides=True
        )
        self.args = args
        self.front = Frontend(mobileie=args.method in ("mobileie", "adaptive", "blue_gate"))
        # Build OpenCV's Lab lookup tables before announcing input readiness.
        self.front.contrast([np.zeros((400, 640, 3), np.uint8)] * 2)
        self.pending = {}
        self.last_stamp = -1
        self.jobs = queue.Queue(maxsize=1)
        self.stop = threading.Event()
        self.dropped = 0
        self.unpaired = 0
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pubs = {
            s: self.create_publisher(Image, f"/camera/{s}/image_enhanced", qos)
            for s in ("left", "right")
        }
        self.subs = [
            self.create_subscription(
                Image,
                f"/camera/{s}/image_raw",
                lambda m, side=s: self.receive(side, m),
                qos,
            )
            for s in ("left", "right")
        ]
        self.log = None
        if args.log:
            args.log.parent.mkdir(parents=True, exist_ok=True)
            self.log = args.log.open("x", newline="")
            self.csv = csv.writer(self.log)
            self.csv.writerow(
                [
                    "timestamp_ns",
                    "method",
                    "selected",
                    "compute_ms",
                    "processing_and_publish_ms",
                    "queue_ms",
                    "total_dropped_pairs",
                    "unpaired_frames",
                ]
            )
        self.worker = threading.Thread(target=self.process, daemon=True)
        self.worker.start()
        self.get_logger().info(
            f"Paired frontend ready: {args.method}; exact stereo stamps; bounded pending queue"
        )

    def receive(self, side, m):
        stamp = m.header.stamp.sec * 10 ** 9 + m.header.stamp.nanosec
        if stamp <= self.last_stamp:
            return
        self.pending.setdefault(stamp, {})[side] = m
        if len(self.pending[stamp]) == 2:
            pair = self.pending.pop(stamp)
            self.last_stamp = stamp
            if self.jobs.full():
                try:
                    self.jobs.get_nowait()
                    self.dropped += 1
                except queue.Empty:
                    pass
            self.jobs.put_nowait((stamp, pair, time.perf_counter()))
        for key in list(self.pending):
            if key < stamp - 200_000_000 or len(self.pending) > 10:
                self.unpaired += len(self.pending.pop(key))

    def process(self):
        processed = 0
        while not self.stop.is_set():
            try:
                stamp, pair, arrival = self.jobs.get(timeout=0.1)
            except queue.Empty:
                continue
            start = time.perf_counter()
            images = [rgb(pair[s]) for s in ("left", "right")]
            selected = self.args.method
            if selected == "raw":
                output = images
            elif selected == "clahe":
                output = self.front.contrast(images)
            elif selected == "gamma_clahe":
                output = self.front.contrast(images, True)
            elif selected == "mobileie":
                output = self.front.learned(images)
            elif selected == "blue_gate":
                selected, _ = choose_pair(*images)
                output = images if selected == "raw" else self.front.learned(images)
            else:
                output, selected = self.front.process_adaptive(images)
            elapsed = (time.perf_counter() - start) * 1000
            for side, im in zip(("left", "right"), output):
                m = Image()
                m.header = copy.deepcopy(pair[side].header)
                m.height, m.width = im.shape[:2]
                m.encoding = "rgb8"
                m.step = m.width * 3
                m.is_bigendian = 0
                m.data = array("B", im.tobytes())
                self.pubs[side].publish(m)
            total = (time.perf_counter() - start) * 1000
            if self.log:
                self.csv.writerow(
                    [
                        stamp,
                        self.args.method,
                        selected,
                        elapsed,
                        total,
                        (start - arrival) * 1000,
                        self.dropped,
                        self.unpaired,
                    ]
                )
                self.log.flush()
            processed += 1
            if processed % 100 == 0:
                self.get_logger().info(
                    f"{processed} pairs; last compute {elapsed:.1f} ms; dropped {self.dropped}; selected {selected}"
                )


def main():
    p = argparse.ArgumentParser()
    p.add_argument(
        "--method",
        choices=["raw", "clahe", "gamma_clahe", "mobileie", "adaptive", "blue_gate"],
        default="adaptive",
    )
    p.add_argument("--log", type=Path)
    args, ros = p.parse_known_args()
    rclpy.init(args=ros)
    node = PairedEnhancement(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop.set()
        node.worker.join(timeout=5)
        if node.log:
            node.log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
