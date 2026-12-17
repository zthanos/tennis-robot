#!/usr/bin/env python3
"""Tower-stability gate: reject tall, slender islands that print on their own.

The mesh is sliced at layer mid-planes and every section is rasterised on a
fine grid (4-connected cells, so a corner touch is not a connection); gaps up
to 6 mm inside one island (a bore through a post) do not split it.  On each
layer the main island is the largest island of the largest piece printed so
far.  Every other island belongs to a tower: a chain of overlapping non-main
islands from the bed (or where it left the main island) up to the layer where
it rejoins the main island.  A thin bed tab does not count as a joint, because
the chain is traced per layer.  The gate fails when

    (tower height) / sqrt(persistent island area) > class limit

The persistent area is the narrowest cross-section that lasts for at least
three consecutive layers, so a one-layer tangent does not dominate.  A tower
that separates from the main island after at least 3 mm of continuous base
plate is classed as anchored (limit 5.0) and receives only local root-spreading
credit; a bed-starting/free tower uses 3.2.
Such towers detach or sway while they print alone; the ramp-entry launcher
pusher v2a failed repeatedly this way (2026-11-26).
"""

from __future__ import annotations

import argparse
import importlib.util
import math
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage

_slices_path = Path(__file__).with_name("check-stl-slices.py")
_spec = importlib.util.spec_from_file_location("check_stl_slices", _slices_path)
if _spec is None or _spec.loader is None:
    raise RuntimeError(f"cannot load {_slices_path}")
_slices = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_slices)


def rasterise(loops, x0: float, y0: float, nx: int, ny: int, cell: float):
    """Even-odd scanline fill of all loops (holes included) at cell centres."""
    grid = np.zeros((ny, nx), dtype=bool)
    if not loops:
        return grid
    segments = []
    for loop in loops:
        pts = np.asarray(loop, dtype=float)
        segments.append(np.stack([pts, np.roll(pts, -1, axis=0)], axis=1))
    seg = np.concatenate(segments)
    ax, ay = seg[:, 0, 0], seg[:, 0, 1]
    bx, by = seg[:, 1, 0], seg[:, 1, 1]
    xs = x0 + (np.arange(nx) + 0.5) * cell
    for row in range(ny):
        y = y0 + (row + 0.5) * cell
        hit = (ay > y) != (by > y)
        if not hit.any():
            continue
        cx = np.sort(ax[hit] + (y - ay[hit]) * (bx[hit] - ax[hit]) / (by[hit] - ay[hit]))
        for left, right in zip(cx[0::2], cx[1::2]):
            grid[row, (xs >= left) & (xs < right)] = True
    return grid


def sections(path: Path, layer: float, cell: float, gap: float):
    mesh = list(_slices.triangles(path))
    pts = np.array([v for t in mesh for v in t], dtype=float)
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    x0, y0 = lo[0] - cell, lo[1] - cell
    nx = int(math.ceil((hi[0] - lo[0]) / cell)) + 3
    ny = int(math.ceil((hi[1] - lo[1]) / cell)) + 3
    heights, labels, areas = [], [], []
    z = lo[2] + layer / 2
    while z < hi[2]:
        loops = None
        for nudge in (1e-3, 4e-3, -3e-3, 9e-3):
            try:
                loops = _slices.section_loops(mesh, z + nudge)
                break
            except ValueError:
                continue
        if loops is None:
            raise SystemExit(f"TOWER_STABILITY ERROR {path}: cannot section Z{z:.2f}")
        grid = rasterise(loops, x0, y0, nx, ny, cell)
        # Gaps up to `gap` (a bore through a post, a slot) do not split an
        # island: label on a closed copy, measure on the real cells.
        radius = int(round(gap / 2 / cell))
        yy, xx = np.mgrid[-radius:radius + 1, -radius:radius + 1]
        closed = ndimage.binary_closing(grid, structure=(xx * xx + yy * yy) <= radius * radius,
                                        border_value=0)
        lab, count = ndimage.label(closed | grid)
        lab = lab * grid
        present = np.unique(lab)
        present = present[present > 0]
        remap = np.zeros(count + 1, dtype=lab.dtype)
        remap[present] = np.arange(1, len(present) + 1)
        lab = remap[lab]
        count = len(present)
        area = ndimage.sum(grid, lab, index=np.arange(1, count + 1)) * cell * cell
        heights.append(z - lo[2])
        labels.append(lab)
        areas.append(np.asarray(area, dtype=float))
        z += layer
    return heights, labels, areas


def main_islands(labels, areas, layer):
    """Main island per layer.

    Pieces are the 3D-connected parts of what has been printed so far (joined
    only through the bed).  The main piece is the one with the largest printed
    volume; its largest island on the layer is the main island.
    """
    parent: dict[int, int] = {}
    volume: dict[int, float] = {}

    def find(item):
        while parent[item] != item:
            parent[item] = parent[parent[item]]
            item = parent[item]
        return item

    result = []
    previous: dict[int, int] = {}
    next_id = 0
    for k, lab in enumerate(labels):
        current: dict[int, int] = {}
        for island in range(1, len(areas[k]) + 1):
            below = set()
            if k:
                for prev in set(np.unique(labels[k - 1][lab == island])) - {0}:
                    below.add(find(previous[prev]))
            if not below:
                parent[next_id], volume[next_id] = next_id, 0.0
                below = {next_id}
                next_id += 1
            keep = max(below, key=lambda b: volume[b])
            for other in below - {keep}:
                parent[other] = keep
                volume[keep] += volume[other]
            volume[keep] += float(areas[k][island - 1]) * layer
            current[island] = keep
        current = {island: find(piece) for island, piece in current.items()}
        if current:
            main_piece = max(set(current.values()), key=lambda b: volume[b])
            members = [i for i, piece in current.items() if piece == main_piece]
            result.append(max(members, key=lambda i: areas[k][i - 1]))
        else:
            result.append(0)
        previous = current
    return result


def _has_base_plate(k, island, labels, main, layer, thickness):
    """Whether an island stands on `thickness` mm of continuous main body."""
    required = int(math.ceil(thickness / layer - 1e-9))
    if required <= 0 or k < required:
        return False
    footprint = labels[k] == island
    return all(main[j] and np.any(labels[j][footprint] == main[j])
               for j in range(k - required, k))


def _persistent_area(samples, persistence):
    """Return the narrowest area sustained for consecutive layers.

    The widest sample in a window is the area guaranteed across that entire
    window.  Its minimum ignores isolated raster/tangent minima but retains a
    narrow neck that persists for the approved number of layers.
    """
    per_layer = {}
    for k, area in samples:
        per_layer[k] = min(per_layer.get(k, math.inf), area)
    ordered = sorted(per_layer.items())
    candidates = []
    for i in range(len(ordered) - persistence + 1):
        window = ordered[i:i + persistence]
        if window[-1][0] - window[0][0] == persistence - 1:
            candidates.append(max(area for _, area in window))
    return min(candidates, default=math.inf)


def _vertical_core_area(nodes, labels, cell):
    """Area that stays at the same XY cells for the complete chain.

    An anchored 45-degree transition can be a separate raster island on every
    layer without being a vertical column.  Only a non-empty full-height core
    is classified as an anchored column for the 5.0 limit.
    """
    by_layer = {}
    for k, island in nodes:
        by_layer.setdefault(k, []).append(island)
    core = None
    for k in sorted(by_layer):
        layer_mask = np.isin(labels[k], by_layer[k])
        core = layer_mask if core is None else core & layer_mask
        if not core.any():
            return 0.0
    return float(core.sum()) * cell * cell


def towers(heights, labels, areas, layer, persistence=3,
           base_plate_thickness=3.0, cell=0.2):
    """Chains of non-main islands, linked by overlap between layers.

    A chain stands on its own from its lowest layer (the bed, or where it left
    the main island) to the layer where it rejoins the main island (or its own
    top).  Its persistent area requires a narrow section to exist for the
    approved number of consecutive layers.
    """
    main = main_islands(labels, areas, layer)
    parent: dict[tuple, tuple] = {}

    def find(item):
        while parent[item] != item:
            parent[item] = parent[parent[item]]
            item = parent[item]
        return item

    for k, lab in enumerate(labels):
        for island in range(1, len(areas[k]) + 1):
            if island == main[k]:
                continue
            parent[(k, island)] = (k, island)
            if k == 0:
                continue
            for prev in set(np.unique(labels[k - 1][lab == island])) - {0, main[k - 1]}:
                a, b = find((k, island)), find((k - 1, int(prev)))
                if a != b:
                    parent[a] = b
    chains: dict[tuple, dict] = {}
    for node in parent:
        k, island = node
        root = find(node)
        record = chains.setdefault(root, {"start": math.inf, "end": -math.inf,
                                          "min_area": math.inf, "samples": [],
                                          "nodes": [], "anchor_samples": []})
        area = float(areas[k][island - 1])
        record["start"] = min(record["start"], heights[k] - layer / 2)
        record["end"] = max(record["end"], heights[k] + layer / 2)
        record["min_area"] = min(record["min_area"], area)
        record["samples"].append((k, area))
        record["nodes"].append((k, island))
        record["anchor_samples"].append((k, _has_base_plate(
            k, island, labels, main, layer, base_plate_thickness), area))
    for record in chains.values():
        record["persistent_area"] = _persistent_area(record["samples"], persistence)
        first_layer = min(k for k, _, _ in record["anchor_samples"])
        attachment = [area for k, attached, area in record["anchor_samples"]
                      if k == first_layer and attached]
        record["anchored"] = bool(attachment)
        record["attachment_area"] = sum(attachment)
        record["vertical_core_area"] = _vertical_core_area(
            record["nodes"], labels, cell)
        # A column rooted in a continuous plate gets local spreading support
        # over one plate thickness around its attachment.  This is deliberately
        # local (not credit for the whole plate) and is used only after the
        # >=3 mm continuity test above.
        record["anchored_area"] = (record["vertical_core_area"]
                                   + base_plate_thickness
                                   * math.sqrt(record["attachment_area"]))
    return list(chains.values())


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mesh", type=Path)
    parser.add_argument("--free-limit", type=float, default=3.2,
                        help="height/sqrt(area) limit for bed-starting towers")
    parser.add_argument("--anchored-limit", type=float, default=5.0,
                        help="limit for towers on a continuous base plate")
    parser.add_argument("--persistence-layers", type=int, default=3,
                        help="consecutive narrow layers required to govern")
    parser.add_argument("--base-plate-thickness", type=float, default=3.0,
                        help="continuous main-body thickness needed for anchoring")
    parser.add_argument("--limit", type=float, default=None,
                        help="deprecated override for the free-standing limit")
    parser.add_argument("--layer-height", type=float, default=0.2)
    parser.add_argument("--cell", type=float, default=0.2)
    parser.add_argument("--gap", type=float, default=6.0,
                        help="in-island gaps up to this width do not split it")
    parser.add_argument("--table", action="store_true",
                        help="print island count / smallest / main area per layer")
    args = parser.parse_args()

    heights, labels, areas = sections(args.mesh, args.layer_height, args.cell,
                                      args.gap)
    if args.table:
        for z, area in zip(heights, areas):
            print(f"  Z{z:6.2f}: {len(area)} islands {sorted(round(a) for a in area)}")
    if args.persistence_layers < 1:
        parser.error("--persistence-layers must be at least 1")
    free_limit = args.free_limit if args.limit is None else args.limit
    found = towers(heights, labels, areas, args.layer_height,
                   args.persistence_layers, args.base_plate_thickness, args.cell)
    failures = []
    for record in sorted(found, key=lambda r: r["start"]):
        height = record["end"] - record["start"]
        effective = (record["anchored_area"] if record["anchored"]
                     else record["persistent_area"])
        ratio = (0.0 if math.isinf(effective) or effective <= 0
                 else height / math.sqrt(max(effective, 1e-9)))
        limit = args.anchored_limit if record["anchored"] else free_limit
        record["height"], record["ratio"], record["limit"] = height, ratio, limit
        if ratio > limit:
            failures.append(record)
    worst = max((r["ratio"] for r in found), default=0.0)
    if failures:
        print(f"TOWER_STABILITY FAIL {args.mesh}: {len(failures)} tower(s) over "
              "class limit")
        for r in failures:
            tower_class = "anchored" if r["anchored"] else "free"
            print(f"  Z{r['start']:.1f}->{r['end']:.1f}: height {r['height']:.1f} mm, "
                  f"raw/persistent/core/root area {r['min_area']:.2f}/"
                  f"{r['persistent_area']:.2f}/{r['vertical_core_area']:.2f}/"
                  f"{r['anchored_area']:.2f} mm2, "
                  f"ratio {r['ratio']:.2f}, {tower_class} limit {r['limit']:g}")
        return 1
    print(f"TOWER_STABILITY PASS {args.mesh}: {len(found)} separate tower(s); "
          f"worst ratio {worst:.2f} (free {free_limit:g}, "
          f"anchored {args.anchored_limit:g})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
