"""UI snapshot work must remain bounded independently of sensor rates."""

import os
import sys
from types import SimpleNamespace

sys.path.insert(
    0,
    os.path.join(
        os.path.dirname(__file__), "..", "ros2_ws", "src", "tennis_robot"
    ),
)

from tennis_robot import sensor_snapshot_node as snapshot


def test_physical_rgb_preview_does_not_overlay_persisted_simulator_status(monkeypatch):
    import numpy as np

    overlays = []
    state = SimpleNamespace(
        _camera=None,
        _camera_metadata=snapshot.FrameMetadataTracker(),
        _preview_processing_due=lambda stream: True,
        _decode_color_image=lambda msg: np.zeros((1, 2, 3), dtype=np.uint8),
        _draw_recognition_overlay=lambda frame: overlays.append(True),
        _jpeg_data_url=lambda frame: "data:image/jpeg;base64,test",
    )
    message = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0), frame_id="camera_link"),
        encoding="rgb8", width=2, height=1,
    )
    monkeypatch.setattr(snapshot, "SENSOR_SOURCE", "physical")
    snapshot.SensorSnapshotNode._on_image(state, message)
    assert overlays == []
    assert state._camera["data_url"] == "data:image/jpeg;base64,test"


def test_preview_processing_is_rate_limited_per_stream(monkeypatch):
    state = SimpleNamespace(
        _last_preview_process_s={
            "image": float("-inf"),
            "depth": float("-inf"),
            "scan": float("-inf"),
        }
    )
    now = iter([10.0, 10.1, 10.2, 10.3, 10.0 + snapshot.WRITE_INTERVAL_S])
    monkeypatch.setattr(snapshot.time, "monotonic", lambda: next(now))

    assert snapshot.SensorSnapshotNode._preview_processing_due(state, "image")
    assert not snapshot.SensorSnapshotNode._preview_processing_due(state, "image")
    assert snapshot.SensorSnapshotNode._preview_processing_due(state, "depth")
    assert snapshot.SensorSnapshotNode._preview_processing_due(state, "scan")
    assert snapshot.SensorSnapshotNode._preview_processing_due(state, "image")
