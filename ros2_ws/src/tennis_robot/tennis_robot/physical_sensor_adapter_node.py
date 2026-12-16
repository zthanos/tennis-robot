"""Convert raw OAK-D ROS images onto the stable physical sensor contract.

The DepthAI driver publishes RGB/depth under its private ``/oak`` namespace.
This node performs only representation conversion: RGB -> rgb8, millimetre
depth -> float metres, and the contract frame id. It does not run perception.
"""

from __future__ import annotations

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Header


class PhysicalSensorAdapterNode(Node):
    def __init__(self) -> None:
        super().__init__("physical_sensor_adapter")
        self.declare_parameter("camera_frame_id", "camera_link")
        self._frame_id = str(self.get_parameter("camera_frame_id").value)
        self._rgb_pub = self.create_publisher(
            Image, "/camera/image_raw", qos_profile_sensor_data
        )
        self._depth_pub = self.create_publisher(
            Image, "/camera/depth", qos_profile_sensor_data
        )
        self.create_subscription(
            Image, "/oak/rgb/image_raw", self._on_rgb, qos_profile_sensor_data
        )
        self.create_subscription(
            Image, "/oak/stereo/image_raw", self._on_depth, qos_profile_sensor_data
        )
        self._warned_rgb_encoding = False
        self._warned_depth_encoding = False

    def _header(self, message: Image) -> Header:
        return Header(stamp=message.header.stamp, frame_id=self._frame_id)

    def _on_rgb(self, message: Image) -> None:
        frame = self._rgb8(message)
        if frame is None:
            if not self._warned_rgb_encoding:
                self.get_logger().error(
                    f"unsupported OAK RGB encoding: {message.encoding}"
                )
                self._warned_rgb_encoding = True
            return
        output = Image(
            header=self._header(message),
            height=message.height,
            width=message.width,
            encoding="rgb8",
            is_bigendian=0,
            step=message.width * 3,
            data=frame.tobytes(),
        )
        self._rgb_pub.publish(output)

    def _on_depth(self, message: Image) -> None:
        depth = self._depth_metres(message)
        if depth is None:
            if not self._warned_depth_encoding:
                self.get_logger().error(
                    f"unsupported OAK depth encoding: {message.encoding}"
                )
                self._warned_depth_encoding = True
            return
        output = Image(
            header=self._header(message),
            height=message.height,
            width=message.width,
            encoding="32FC1",
            is_bigendian=0,
            step=message.width * 4,
            data=depth.tobytes(),
        )
        self._depth_pub.publish(output)

    @staticmethod
    def _rgb8(message: Image) -> np.ndarray | None:
        if message.encoding not in {"rgb8", "bgr8"}:
            return None
        rows = np.frombuffer(bytes(message.data), dtype=np.uint8).reshape(
            (message.height, message.step)
        )
        frame = rows[:, : message.width * 3].reshape(
            (message.height, message.width, 3)
        )
        if message.encoding == "bgr8":
            frame = frame[:, :, ::-1]
        return np.ascontiguousarray(frame)

    @staticmethod
    def _depth_metres(message: Image) -> np.ndarray | None:
        if message.encoding == "32FC1":
            dtype = np.dtype(">f4" if message.is_bigendian else "<f4")
            values_per_row = message.step // 4
            rows = np.frombuffer(bytes(message.data), dtype=dtype).reshape(
                (message.height, values_per_row)
            )
            return np.ascontiguousarray(
                rows[:, : message.width].astype(np.float32, copy=False)
            )
        if message.encoding != "16UC1":
            return None
        dtype = np.dtype(">u2" if message.is_bigendian else "<u2")
        values_per_row = message.step // 2
        rows = np.frombuffer(bytes(message.data), dtype=dtype).reshape(
            (message.height, values_per_row)
        )
        return np.ascontiguousarray(
            rows[:, : message.width].astype(np.float32) / 1000.0
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PhysicalSensorAdapterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except KeyboardInterrupt:
                pass


if __name__ == "__main__":
    main()
