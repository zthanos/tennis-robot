#!/usr/bin/env python3
"""Lightweight ROS sensor rate probe using arrivals and source timestamps."""

from __future__ import annotations

import argparse
import json
import statistics
import struct
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, LaserScan


TOPICS = {
    "scan": (LaserScan, "/scan"),
    "rgb_raw": (Image, "/oak/rgb/image_raw"),
    "depth_raw": (Image, "/oak/stereo/image_raw"),
    "rgb_contract": (Image, "/camera/image_raw"),
    "depth_contract": (Image, "/camera/depth"),
}


class RateProbe(Node):
    def __init__(self, selected: set[str]) -> None:
        super().__init__("physical_sensor_rate_probe")
        self.samples = {name: [] for name in TOPICS}
        self.stamps = {name: [] for name in TOPICS}
        self.details = {}
        self._kept_subscriptions = []
        for name, (message_type, topic) in TOPICS.items():
            if name not in selected:
                continue
            self._kept_subscriptions.append(
                self.create_subscription(
                    message_type,
                    topic,
                    lambda message, key=name: self._observe(key, message),
                    qos_profile_sensor_data,
                    raw=True,
                )
            )

    def _observe(self, name, message) -> None:
        self.samples[name].append(time.monotonic())
        # All monitored types begin with Header.stamp. Read only the CDR
        # header, avoiding full image deserialization at every frame.
        byte_order = "<" if message[1] & 1 else ">"
        seconds, nanoseconds = struct.unpack_from(byte_order + "iI", message, 4)
        self.stamps[name].append(seconds + nanoseconds / 1e9)
        if name in self.details:
            return
        decoded = deserialize_message(message, TOPICS[name][0])
        if isinstance(decoded, Image):
            self.details[name] = {
                "width": decoded.width,
                "height": decoded.height,
                "encoding": decoded.encoding,
            }
        else:
            self.details[name] = {"points": len(decoded.ranges)}


def summarize(values: list[float]) -> dict:
    deltas = [b - a for a, b in zip(values, values[1:]) if b > a]
    if not deltas:
        return {"hz": 0.0, "count": len(values), "max_gap_ms": None, "gaps": 0}
    median = statistics.median(deltas)
    return {
        "hz": round((len(values) - 1) / (values[-1] - values[0]), 3),
        "count": len(values),
        "median_period_ms": round(median * 1000, 3),
        "max_gap_ms": round(max(deltas) * 1000, 3),
        "gaps": sum(delta > max(1.5 * median, median + 0.02) for delta in deltas),
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument(
        "--topics",
        default=",".join(TOPICS),
        help="comma-separated probe names: " + ",".join(TOPICS),
    )
    args = parser.parse_args()
    selected = {name.strip() for name in args.topics.split(",") if name.strip()}
    unknown = selected.difference(TOPICS)
    if unknown:
        parser.error(f"unknown topic names: {sorted(unknown)}")
    rclpy.init()
    node = RateProbe(selected)
    deadline = time.monotonic() + args.seconds
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    result = {}
    for name in selected:
        result[name] = {
            "arrival": summarize(node.samples[name]),
            "source_stamp": summarize(node.stamps[name]),
            **node.details.get(name, {}),
        }
    print(json.dumps(result, indent=2, sort_keys=True))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
