"""Small source/rate/liveness helpers for sensor diagnostics payloads."""

from __future__ import annotations

import math
from collections import deque


class FrameMetadataTracker:
    def __init__(self, window_size: int = 60) -> None:
        self._intervals_s: deque[float] = deque(maxlen=window_size)
        self._last_monotonic_s: float | None = None

    def observe(self, message: object, *, monotonic_s: float, wall_time_s: float) -> dict:
        if self._last_monotonic_s is not None:
            interval_s = monotonic_s - self._last_monotonic_s
            if math.isfinite(interval_s) and 0.0 < interval_s < 10.0:
                self._intervals_s.append(interval_s)
        self._last_monotonic_s = monotonic_s
        mean_interval_s = (
            sum(self._intervals_s) / len(self._intervals_s)
            if self._intervals_s
            else None
        )
        stamp = message.header.stamp
        return {
            "last_message_at_s": float(wall_time_s),
            "source_stamp_s": float(stamp.sec) + float(stamp.nanosec) * 1e-9,
            "frame_id": str(message.header.frame_id),
            "encoding": str(message.encoding),
            "native_width": int(message.width),
            "native_height": int(message.height),
            "frame_rate_hz": None if mean_interval_s is None else 1.0 / mean_interval_s,
        }


def disconnected_sensor(*, label: str, topic: str, source: str, reason: str | None = None) -> dict:
    explanation = reason or f"δεν ελήφθη frame στο {topic}"
    return {
        "connected": False,
        "state": "disconnected",
        "source": source,
        "topic": topic,
        "error": f"ΔΕΝ ΣΥΝΔΕΘΗΚΕ — {label}: {explanation}",
    }


def with_frame_liveness(
    sensor: dict | None,
    *,
    label: str,
    topic: str,
    source: str,
    now_s: float,
    stale_after_s: float,
) -> dict:
    if sensor is None:
        return disconnected_sensor(label=label, topic=topic, source=source)
    result = dict(sensor)
    received_at_s = result.get("last_message_at_s")
    if not isinstance(received_at_s, (int, float)) or not math.isfinite(received_at_s):
        return disconnected_sensor(
            label=label, topic=topic, source=source, reason="λείπει timestamp παραλαβής"
        )
    age_s = max(0.0, now_s - float(received_at_s))
    result.update(
        {
            "connected": age_s <= stale_after_s,
            "state": "live" if age_s <= stale_after_s else "disconnected",
            "source": source,
            "topic": topic,
            "last_message_age_s": age_s,
        }
    )
    if age_s > stale_after_s:
        result.pop("data_url", None)
        result["error"] = (
            f"ΔΕΝ ΣΥΝΔΕΘΗΚΕ — {label}: τελευταίο frame πριν από {age_s:.1f}s"
        )
    return result
