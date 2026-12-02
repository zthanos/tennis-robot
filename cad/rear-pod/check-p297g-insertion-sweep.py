#!/usr/bin/env python3
"""Exact straight-line insertion gate for the two P2-97g trays.

Each moving STL is the analytic Minkowski sum of conservative occupied boxes
with the complete X insertion segment.  Intersecting that solid with the
fixed CAD therefore covers every intermediate pose, not sampled poses only.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import manifold3d as m3d
import numpy as np
import trimesh


def as_manifold(path: Path) -> m3d.Manifold:
    mesh = trimesh.load(path, force="mesh")
    if not isinstance(mesh, trimesh.Trimesh) or not len(mesh.faces):
        raise ValueError(f"empty or invalid mesh: {path}")
    return m3d.Manifold(
        m3d.Mesh(
            vert_properties=np.asarray(mesh.vertices, dtype=np.float32),
            tri_verts=np.asarray(mesh.faces, dtype=np.uint32),
        )
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--lower-obstacles", type=Path, required=True)
    parser.add_argument("--lower-sweep", type=Path, required=True)
    parser.add_argument("--upper-obstacles", type=Path, required=True)
    parser.add_argument("--upper-sweep", type=Path, required=True)
    parser.add_argument("--max-volume", type=float, default=1e-6)
    args = parser.parse_args()

    failed = False
    for name, obstacle_path, sweep_path in (
        ("lower", args.lower_obstacles, args.lower_sweep),
        ("upper", args.upper_obstacles, args.upper_sweep),
    ):
        obstacles = as_manifold(obstacle_path)
        sweep = as_manifold(sweep_path)
        intersection = obstacles ^ sweep
        volume = abs(intersection.volume())
        print(
            f"P297G_CONTINUOUS_SWEEP {name}: {volume:.9f} mm3 "
            f"(limit {args.max_volume:.9f})"
        )
        if volume > args.max_volume:
            print(f"  intersection bbox: {intersection.bounding_box()}")
            raw = intersection.to_mesh()
            debug_mesh = trimesh.Trimesh(
                vertices=np.asarray(raw.vert_properties[:, :3]),
                faces=np.asarray(raw.tri_verts),
                process=False,
            )
            pieces = sorted(debug_mesh.split(only_watertight=False), key=lambda p: abs(p.volume), reverse=True)
            for piece in pieces[:12]:
                print(
                    f"  component {abs(piece.volume):.6f} mm3 "
                    f"bbox {np.round(piece.bounds.ravel(), 3).tolist()}"
                )
            failed = True

    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
