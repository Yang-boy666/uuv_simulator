#!/usr/bin/env python3
"""轨迹记录器：订阅真值/原始VIO/适配VIO/融合里程计，写 TUM 轨迹文件。

用于 M0 可复算实验记录：同时保存四个层级的轨迹，便于离线做 F0—F4 消融与
增强对照，避免只看最终融合结果却无法分析误差来源。
"""
from __future__ import annotations

import os
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def _tum_line(message: Odometry) -> str:
    t = message.header.stamp.sec + 1.0e-9 * message.header.stamp.nanosec
    p = message.pose.pose.position
    q = message.pose.pose.orientation
    return f"{t:.9f} {p.x:.6f} {p.y:.6f} {p.z:.6f} {q.x:.9f} {q.y:.9f} {q.z:.9f} {q.w:.9f}"


class TrajectoryRecorder(Node):
    def __init__(self) -> None:
        super().__init__("trajectory_recorder")
        self.declare_parameter("output_dir", "/tmp/thesis_runs/default")
        self.declare_parameter("truth_topic", "/ground_truth/odom")
        self.declare_parameter("vio_topic", "/okvis_odometry")
        self.declare_parameter("adapted_topic", "/svin/aligned_odom")
        self.declare_parameter("fusion_topic", "/navigation/odom")

        out_dir = Path(str(self.get_parameter("output_dir").value))
        out_dir.mkdir(parents=True, exist_ok=True)
        self._files = {
            "truth": (out_dir / "truth.tum").open("w", encoding="utf-8"),
            "vio_raw": (out_dir / "vio_raw.tum").open("w", encoding="utf-8"),
            "vio_adapted": (out_dir / "vio_adapted.tum").open("w", encoding="utf-8"),
            "fusion": (out_dir / "fusion.tum").open("w", encoding="utf-8"),
        }
        for f in self._files.values():
            f.write("# timestamp tx ty tz qx qy qz qw\n")

        self._subs = {
            "truth": self.create_subscription(
                Odometry, str(self.get_parameter("truth_topic").value),
                self._make_cb("truth"), 50),
            "vio_raw": self.create_subscription(
                Odometry, str(self.get_parameter("vio_topic").value),
                self._make_cb("vio_raw"), 50),
            "vio_adapted": self.create_subscription(
                Odometry, str(self.get_parameter("adapted_topic").value),
                self._make_cb("vio_adapted"), 50),
            "fusion": self.create_subscription(
                Odometry, str(self.get_parameter("fusion_topic").value),
                self._make_cb("fusion"), 50),
        }
        self.get_logger().info(f"Trajectory recorder writing to {out_dir}")

    def _make_cb(self, key: str):
        def cb(message: Odometry) -> None:
            self._files[key].write(_tum_line(message) + "\n")
        return cb

    def close(self) -> None:
        for f in self._files.values():
            f.flush()
            f.close()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TrajectoryRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
