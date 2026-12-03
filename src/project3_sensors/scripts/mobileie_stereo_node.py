#!/home/zhuchao/.venvs/mobileie/bin/python
"""ROS 2 online MobileIE preprocessing for the simulated stereo stream.

The original acquisition timestamp and frame_id are preserved so the enhanced
stream can replace the raw stream at the SVIn stereo synchronizer without
changing the IMU/camera timing model.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

for path in (
    "/opt/ros/humble/local/lib/python3.10/dist-packages",
    "/opt/ros/humble/lib/python3.10/site-packages",
):
    if path not in sys.path:
        sys.path.insert(0, path)

import numpy as np
import rclpy
import torch
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image

MOBILEIE_ROOT = Path("/home/zhuchao/tools/MobileIE")
sys.path.insert(0, str(MOBILEIE_ROOT))
from model.lle import MobileIELLENetS  # noqa: E402


class MobileIEStereoNode(Node):
    def __init__(self) -> None:
        super().__init__("mobileie_stereo")
        self.declare_parameter("left_input", "/camera/left/image_raw")
        self.declare_parameter("right_input", "/camera/right/image_raw")
        self.declare_parameter("left_output", "/camera/left/image_mobileie")
        self.declare_parameter("right_output", "/camera/right/image_mobileie")
        self.declare_parameter(
            "weights", str(MOBILEIE_ROOT / "pretrain" / "uieb_best_slim.pkl")
        )
        self.declare_parameter("log_interval", 100)
        # 蓝色通道饱和度门控：饱和域增强会放大噪声、降低双目几何一致性
        self.declare_parameter("enable_gate", True)
        self.declare_parameter("blue_clip_value", 250)
        self.declare_parameter("blue_clip_ratio_threshold", 0.2)

        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.model = MobileIELLENetS(channels=12).to(self.device).eval()
        state = torch.load(
            str(self.get_parameter("weights").value),
            map_location=self.device,
            weights_only=True,
        )
        self.model.load_state_dict(state, strict=True)
        output_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        self.image_publishers = {
            "left": self.create_publisher(
                Image, str(self.get_parameter("left_output").value), output_qos
            ),
            "right": self.create_publisher(
                Image, str(self.get_parameter("right_output").value), output_qos
            ),
        }
        self.create_subscription(
            Image, str(self.get_parameter("left_input").value),
            lambda message: self.process("left", message), qos_profile_sensor_data,
        )
        self.create_subscription(
            Image, str(self.get_parameter("right_input").value),
            lambda message: self.process("right", message), qos_profile_sensor_data,
        )
        self.frames = 0
        self.skipped = 0
        self.total_ms = 0.0
        self.get_logger().info(f"MobileIE stereo preprocessing ready on {self.device}")

    @staticmethod
    def rgb_array(message: Image) -> np.ndarray:
        encoding = message.encoding.lower()
        channels = 4 if encoding in {"rgba8", "bgra8"} else 3
        rows = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
        image = rows[:, : message.width * channels].reshape(
            message.height, message.width, channels
        )
        if encoding in {"rgb8", "rgba8"}:
            return np.ascontiguousarray(image[:, :, :3])
        if encoding in {"bgr8", "bgra8"}:
            return np.ascontiguousarray(image[:, :, :3][:, :, ::-1])
        raise RuntimeError(f"unsupported image encoding: {message.encoding}")

    def should_enhance(self, rgb: np.ndarray) -> bool:
        """蓝色通道饱和度门控：饱和域增强会放大噪声、降低几何一致性，直接保留原图。"""
        if not bool(self.get_parameter("enable_gate").value):
            return True
        blue = rgb[:, :, 2].astype(np.float32)
        clip_value = int(self.get_parameter("blue_clip_value").value)
        clip_ratio = float((blue >= clip_value).mean())
        threshold = float(self.get_parameter("blue_clip_ratio_threshold").value)
        return clip_ratio <= threshold

    def process(self, side: str, message: Image) -> None:
        start = time.perf_counter()
        rgb = self.rgb_array(message)
        if not self.should_enhance(rgb):
            # 饱和域：增强无效，保留原图（时间戳与 frame_id 不变）
            self.image_publishers[side].publish(message)
            self.skipped += 1
            self.frames += 1
            self.total_ms += (time.perf_counter() - start) * 1000.0
            return
        tensor = torch.from_numpy(rgb.astype(np.float32) / 255.0)
        tensor = tensor.permute(2, 0, 1).unsqueeze(0).to(self.device)
        with torch.inference_mode():
            result = self.model(tensor).clamp(0.0, 1.0)
        output_rgb = (
            result[0].permute(1, 2, 0).mul(255.0).round().byte().cpu().numpy()
        )
        output = Image()
        output.header = message.header
        output.height, output.width = output_rgb.shape[:2]
        output.encoding = "rgb8"
        output.is_bigendian = 0
        output.step = output.width * 3
        output.data = output_rgb.tobytes()
        self.image_publishers[side].publish(output)
        if self.device.type == "cuda":
            torch.cuda.synchronize(self.device)
        self.frames += 1
        self.total_ms += (time.perf_counter() - start) * 1000.0
        interval = int(self.get_parameter("log_interval").value)
        if interval > 0 and self.frames % interval == 0:
            self.get_logger().info(
                f"processed {self.frames} stereo-side frames "
                f"({self.skipped} gated), "
                f"mean latency={self.total_ms / self.frames:.2f} ms"
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MobileIEStereoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
