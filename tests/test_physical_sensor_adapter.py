"""ROS-message conversion tests for the physical OAK contract adapter."""

from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from sensor_msgs.msg import Image


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/tennis_robot"))

from tennis_robot.physical_sensor_adapter_node import PhysicalSensorAdapterNode  # noqa: E402
from tennis_robot.sensor_health import (  # noqa: E402
    FrameMetadataTracker,
    with_frame_liveness,
)


def test_rgb_adapter_converts_bgr_and_ignores_row_padding() -> None:
    # Two RGB pixels plus two bytes of row padding.
    message = Image(
        height=1,
        width=2,
        encoding="bgr8",
        step=8,
        data=bytes([1, 2, 3, 4, 5, 6, 99, 99]),
    )
    converted = PhysicalSensorAdapterNode._rgb8(message)
    assert converted.tolist() == [[[3, 2, 1], [6, 5, 4]]]


def test_depth_adapter_converts_millimetres_to_float_metres() -> None:
    millimetres = np.array([[0, 250, 1250]], dtype=np.uint16)
    message = Image(
        height=1,
        width=3,
        encoding="16UC1",
        step=6,
        data=millimetres.tobytes(),
    )
    converted = PhysicalSensorAdapterNode._depth_metres(message)
    assert converted.dtype == np.float32
    assert converted.tolist() == [[0.0, 0.25, 1.25]]


def test_frame_health_reports_rate_and_explicit_disconnect_reason() -> None:
    tracker = FrameMetadataTracker()
    message = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=10, nanosec=0), frame_id="camera_link"),
        encoding="rgb8",
        width=640,
        height=480,
    )
    tracker.observe(message, monotonic_s=1.0, wall_time_s=100.0)
    metadata = tracker.observe(message, monotonic_s=1.04, wall_time_s=100.04)
    assert metadata["frame_rate_hz"] == pytest.approx(25.0)
    stale = with_frame_liveness(
        {**metadata, "data_url": "data:image/jpeg;base64,x"},
        label="OAK-D RGB",
        topic="/camera/image_raw",
        source="physical",
        now_s=104.0,
        stale_after_s=2.5,
    )
    assert stale["connected"] is False
    assert stale["source"] == "physical"
    assert stale["error"].startswith("ΔΕΝ ΣΥΝΔΕΘΗΚΕ")
    assert "data_url" not in stale
