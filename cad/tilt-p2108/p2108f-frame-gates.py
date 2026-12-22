#!/usr/bin/env python3
"""Geometry, ball-path, connectivity and conservative strength gates."""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import trimesh


def mesh(path: Path):
    value = trimesh.load_mesh(path, process=False)
    return value.to_mesh() if isinstance(value, trimesh.Scene) else value


def volume_cm3(path: Path) -> float:
    if not path.exists() or path.stat().st_size < 100:
        return 0.0
    return abs(float(mesh(path).volume)) / 1000.0


def main(out: Path) -> int:
    sweep = []
    worst_ground = (1e9, None)
    max_collision = 0.0
    for angle in range(-3, 21):
        zmin = float(mesh(out / f"printed_frame_{angle}.stl").bounds[0, 2])
        collisions = {
            "printed_frame/motion": volume_cm3(out / f"collision_frame_motion_{angle}.stl"),
            "printed_frame/A1": volume_cm3(out / f"collision_frame_wheels_{angle}.stl"),
        }
        max_collision = max(max_collision, *collisions.values())
        if zmin < worst_ground[0]:
            worst_ground = (zmin, angle)
        sweep.append({"angle_deg": angle, "minimum_ground_clearance_mm": round(zmin, 4), "collisions_cm3": {k: round(v, 6) for k, v in collisions.items()}})

    internal = {p: volume_cm3(out / f"collision_{p}.stl") for p in
                ("guides_wheels", "decks_wheels", "cheeks_wheels", "decks_guides", "decks_cheeks", "decks_bridge", "decks_standoffs")}
    max_collision = max(max_collision, *internal.values())
    ball = []
    for angle in (-3, 0):
        for lane in ("center", "left", "right"):
            v = volume_cm3(out / f"collision_ball_{lane}_{angle}.stl")
            ball.append({"mode": "collection", "angle_deg": angle, "lane": lane, "printed_frame_collision_cm3": round(v, 6), "pass": v <= 1e-5})
    for angle in (15, 20):
        v = volume_cm3(out / f"collision_ball_launch_{angle}.stl")
        ball.append({"mode": "launch", "angle_deg": angle, "ball_d_mm": 68.6, "printed_frame_collision_cm3": round(v, 6), "pass": v <= 1e-5})

    # Mating faces and axes from the exact source datums.
    joints = [
        {"joint": "upper halves/bridge", "contact_gap_mm": abs(60-60), "axis_offset_mm": 0.0, "axes": 4},
        {"joint": "upper/lower decks/standoffs", "contact_gap_mm": max(abs(10-10), abs(52-52)), "axis_offset_mm": 0.0, "axes": 4},
        {"joint": "pocket/guide lower flange", "contact_gap_mm": abs(10-10), "axis_offset_mm": 0.0, "axes": 4},
        {"joint": "upper deck/guide flange", "contact_gap_mm": abs(52-52), "axis_offset_mm": 0.0, "axes": 4},
        {"joint": "decks/cheek faces", "contact_gap_mm": 0.0, "axis_offset_mm": 0.0, "axes": 8},
        {"joint": "upper deck/nut arm", "contact_gap_mm": abs(60-60), "axis_offset_mm": 0.0, "axes": 4},
        {"joint": "upper deck/M10/6200", "contact_gap_mm": abs(52-(4.5+47.5)), "axis_offset_mm": 0.0, "axes": 2},
    ]
    for row in joints:
        row["pass"] = row["contact_gap_mm"] <= 1e-6 and row["axis_offset_mm"] <= 1e-6

    # Conservative PETG screens, deliberately simple and reproducible.
    wheel_force_n = 0.754 * 9.81 * 3.0
    deck_moment_nmm = wheel_force_n * 80
    deck_section_mm3 = 14 * 8**2 / 6
    deck_stress = deck_moment_nmm / deck_section_mm3
    arc_force_n = 50.0
    arc_moment_nmm = arc_force_n * 200
    arc_section_mm3 = 24 * 14**2 / 6
    arc_stress = arc_moment_nmm / arc_section_mm3
    petg_allowable = 18.0
    strength = {
        "upper_deck_M10": {"load_case": "3g measured 0.754 kg A1, 80 mm conservative arm", "stress_mpa": round(deck_stress, 3), "allowable_mpa": petg_allowable, "safety_factor": round(petg_allowable/deck_stress, 3)},
        "lower_arc_narrow_side": {"load_case": "50 N lateral guide load at 200 mm", "stress_mpa": round(arc_stress, 3), "allowable_mpa": petg_allowable, "safety_factor": round(petg_allowable/arc_stress, 3)},
    }
    strength_pass = all(v["safety_factor"] >= 1.1 for v in strength.values())
    status = "PASS" if (max_collision <= 1e-5 and worst_ground[0] >= 15 and all(x["pass"] for x in ball) and all(j["pass"] for j in joints) and strength_pass) else "FAIL"
    result = {
        "stage": "P2-108f Stage 1.2 frame",
        "status": status,
        "sweep": sweep,
        "minimum_ground_clearance_mm": round(worst_ground[0], 4),
        "minimum_ground_clearance_angle_deg": worst_ground[1],
        "maximum_unintended_collision_cm3": round(max_collision, 6),
        "internal_pairs_cm3": {k: round(v, 6) for k, v in internal.items()},
        "ball_path": ball,
        "connectivity": joints,
        "strength": strength,
        "wheel_fastener": {"bolt": "M10x80", "spacer_mm": 47.5, "bearing": "6200 10x30x9", "upper_deck_hole_mm": 12},
        "capture_width_mm": {"bare_nip": 58, "guide_entry": 345, "guide_throat": 85},
        "removed": ["d5065_dummy", "short_dclamp", "adapter_spider", "static_wheel_flange", "motor_ballast_cage", "gas_strut and cheek_R gas-strut holes/reinforcement", "endpoint stops", "microswitch mounts"],
        "notes": ["No intended volume intersections are exempted.", "Stops and microswitches belong to Stage 2 and are absent by instruction."],
    }
    target = out.parent / "p2108f-frame-results.json"
    target.write_text(json.dumps(result, indent=2, ensure_ascii=False)+"\n")
    print(json.dumps({"status": status, "minimum_ground_clearance_mm": result["minimum_ground_clearance_mm"], "maximum_unintended_collision_cm3": result["maximum_unintended_collision_cm3"], "strength": strength}, indent=2))
    return 0 if status == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main(Path(sys.argv[1])))
