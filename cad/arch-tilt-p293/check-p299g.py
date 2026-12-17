#!/usr/bin/env python3
"""Dependency-free envelope/orientation checks for P2-99g STL exports."""

from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
components_path = ROOT / "check-stl-components.py"
spec = importlib.util.spec_from_file_location("stl_components", components_path)
if spec is None or spec.loader is None:
    raise RuntimeError(f"cannot load {components_path}")
components = importlib.util.module_from_spec(spec)
spec.loader.exec_module(components)


def bounds(path: Path) -> tuple[list[float], list[float]]:
    vertices = [v for tri in components.triangles(path) for v in tri]
    return ([min(v[i] for v in vertices) for i in range(3)],
            [max(v[i] for v in vertices) for i in range(3)])


def check(path: Path, expected_xy: float, expected_z: float) -> None:
    lo, hi = bounds(path)
    size = [hi[i]-lo[i] for i in range(3)]
    assert abs(lo[2]) <= 0.02, (path, lo)
    assert abs(size[0]-expected_xy) <= 0.05, (path, size)
    assert abs(size[1]-expected_xy) <= 0.05, (path, size)
    assert abs(size[2]-expected_z) <= 0.02, (path, size)
    assert size[0] <= 256 and size[1] <= 256
    margin = (256-max(size[0],size[1]))/2
    print(f"P299G_ENVELOPE PASS {path.name}: "
          f"{size[0]:.3f}x{size[1]:.3f}x{size[2]:.3f} mm, "
          f"centered bed margin {margin:.3f} mm/side")


def main() -> int:
    if len(sys.argv) != 3:
        raise SystemExit("usage: check-p299g.py COUPON.stl SENSOR_BEAM.stl")
    check(Path(sys.argv[1]), (50+24)/math.sqrt(2), 20)
    check(Path(sys.argv[2]), (276+24)/math.sqrt(2), 20)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

