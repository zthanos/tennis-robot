#!/usr/bin/env python3
"""Poll only the web/file snapshot; never add ROS image subscribers."""

import argparse
import json
from pathlib import Path
import statistics
import time
import urllib.request


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--url")
    parser.add_argument("--file", type=Path, default=Path("runtime/robot_sensors.json"))
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    samples = []
    deadline = time.monotonic() + args.seconds
    while time.monotonic() < deadline:
        started = time.monotonic()
        if args.url:
            with urllib.request.urlopen(args.url, timeout=5) as response:
                payload = json.load(response)
        else:
            payload = json.loads(args.file.read_text())
        row = {"at": time.time()}
        for key in ("front_camera", "front_depth", "front_lidar"):
            stream = payload.get(key) or {}
            row[key] = {
                field: stream.get(field) for field in (
                    "frame_rate_hz", "scan_rate_hz", "last_message_at_s",
                    "source_stamp_s", "connected", "encoding", "native_width",
                    "native_height", "sample_count", "state",
                )
            }
        samples.append(row)
        time.sleep(max(0, 1 - (time.monotonic() - started)))
    summary = {}
    for key in ("front_camera", "front_depth", "front_lidar"):
        rate_key = "scan_rate_hz" if key == "front_lidar" else "frame_rate_hz"
        rates = [row[key][rate_key] for row in samples if row[key][rate_key] is not None]
        summary[key] = {
            "samples": len(rates),
            "hz_min": min(rates) if rates else None,
            "hz_mean": statistics.mean(rates) if rates else None,
            "hz_max": max(rates) if rates else None,
            "stale_samples": sum(
                not row[key]["connected"]
                or row["at"] - (row[key]["last_message_at_s"] or 0) > 2.5
                for row in samples
            ),
        }
    if args.output:
        args.output.write_text(json.dumps({"summary": summary, "samples": samples}, indent=2))
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
