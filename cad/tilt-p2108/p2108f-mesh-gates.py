#!/usr/bin/env python3
"""Mesh-derived P2-108f connectivity, collision and fastener-support gates."""
from __future__ import annotations

import argparse
import concurrent.futures
import hashlib
import itertools
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import trimesh


COLLISION_EPS_CM3 = 1e-5
SUPPORT_MIN = 0.90
SOURCE_FILES = ("p2108f-motion.scad", "p2108f-frame.scad")


def load_mesh(path: Path) -> trimesh.Trimesh:
    value = trimesh.load_mesh(path, process=True)
    mesh = value.to_mesh() if isinstance(value, trimesh.Scene) else value
    mesh.remove_unreferenced_vertices()
    return mesh


def exported_volume_cm3(mesh: trimesh.Trimesh) -> float:
    return abs(float(mesh.volume)) / 1000.0


def intersection_cm3(a: trimesh.Trimesh, b: trimesh.Trimesh) -> float:
    if np.any(a.bounds[1] <= b.bounds[0]) or np.any(b.bounds[1] <= a.bounds[0]):
        return 0.0
    try:
        # OpenSCAD has already certified each exported STL as manifold.  Some
        # exact coplanar mating faces make trimesh's signed-volume precheck
        # pessimistic, so let manifold3d resolve them directly.
        result = trimesh.boolean.intersection([a, b], engine="manifold", check_volume=False)
    except Exception as exc:
        raise RuntimeError(f"mesh Boolean failed: {exc}") from exc
    if result is None:
        return 0.0
    return exported_volume_cm3(result)


def mesh_clearance_mm(a: trimesh.Trimesh, b: trimesh.Trimesh) -> float:
    """Bidirectional vertex-to-triangle distance on exported meshes."""
    _, da, _ = trimesh.proximity.closest_point_naive(b, a.vertices)
    _, db, _ = trimesh.proximity.closest_point_naive(a, b.vertices)
    return float(min(np.min(da), np.min(db)))


def git_blob_hash(root: Path, ref: str, relative: str) -> str:
    if ref == "WORKTREE":
        return worktree_hash(root / "cad/tilt-p2108" / relative)
    data = subprocess.check_output(["git", "show", f"{ref}:cad/tilt-p2108/{relative}"], cwd=root)
    return hashlib.sha256(data).hexdigest()


def worktree_hash(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def export_one(openscad: str, selector: Path, target: Path, define: str, angle: int) -> None:
    target.parent.mkdir(parents=True, exist_ok=True)
    command = [openscad, "--backend=Manifold", "-o", str(target), "-D", define, "-D", f"angle={angle}", str(selector)]
    completed = subprocess.run(command, text=True, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    if completed.returncode != 0 or not target.exists():
        raise RuntimeError(f"OpenSCAD export failed for {target.name}: {completed.stderr[-1200:]}")


def export_meshes(root: Path, out: Path, manifest: dict, openscad: str, jobs: int) -> None:
    selector = root / "cad/tilt-p2108/p2108f-mesh-gates.scad"
    tasks: list[tuple[str, Path, Path, str, int]] = []
    for row in manifest["bodies"]:
        angles = manifest["angles_deg"] if row["moving"] and not row.get("rigid_frame") else [0]
        for angle in angles:
            target = out / "bodies" / f"{row['name']}__{angle}.stl"
            tasks.append((openscad, selector, target, f'body="{row["name"]}"', angle))
    for row in manifest["support_checks"]:
        target = out / "probes" / f"{row['probe']}.stl"
        tasks.append((openscad, selector, target, f'probe="{row["probe"]}"', 0))
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
        futures = [pool.submit(export_one, *task) for task in tasks]
        for index, future in enumerate(concurrent.futures.as_completed(futures), 1):
            future.result()
            if index % 100 == 0:
                print(f"exported {index}/{len(tasks)} meshes", file=sys.stderr)
    pivot = np.array([387.0, 0.0, 51.837363636])
    for row in manifest["bodies"]:
        if not row.get("rigid_frame"):
            continue
        base = load_mesh(out / "bodies" / f"{row['name']}__0.stl")
        for angle in manifest["angles_deg"]:
            if angle == 0:
                continue
            posed = base.copy()
            transform = trimesh.transformations.rotation_matrix(np.radians(-angle), [0, 1, 0], point=pivot)
            posed.apply_transform(transform)
            posed.export(out / "bodies" / f"{row['name']}__{angle}.stl")


def mesh_for(out: Path, moving: dict[str, bool], name: str, angle: int) -> trimesh.Trimesh:
    export_angle = angle if moving[name] else 0
    return load_mesh(out / "bodies" / f"{name}__{export_angle}.stl")


def collision_lookup(collisions: list[dict], left: str, right: str) -> list[dict]:
    pair = {left, right}
    return [row for row in collisions if {row["a"], row["b"]} == pair and row["volume_cm3"] > COLLISION_EPS_CM3]


def evaluate(root: Path, out: Path, manifest: dict, source_ref: str) -> dict:
    body_rows = manifest["bodies"]
    names = [row["name"] for row in body_rows]
    pair_names = [row["name"] for row in body_rows if row.get("pair_gate", True)]
    excluded_pairs = {frozenset(pair) for pair in manifest.get("collision_exclusions", [])}
    moving = {row["name"]: bool(row["moving"]) for row in body_rows}
    printed = [row["name"] for row in body_rows if row["kind"] == "printed"]
    source_match = {
        name: worktree_hash(root / "cad/tilt-p2108" / name) == git_blob_hash(root, source_ref, name)
        for name in SOURCE_FILES
    }

    components = []
    for name in printed:
        value = mesh_for(out, moving, name, 0)
        pieces = [piece for piece in value.split(only_watertight=False) if exported_volume_cm3(piece) > 0.001]
        components.append({
            "body": name,
            "connected_components": len(pieces),
            "component_volumes_cm3": sorted((round(exported_volume_cm3(p), 6) for p in pieces), reverse=True),
            "pass": len(pieces) == 1,
        })

    mesh_cache: dict[tuple[str, int], trimesh.Trimesh] = {}
    collisions = []
    for angle in manifest["angles_deg"]:
        for name in names:
            key = (name, angle if moving[name] else 0)
            if key not in mesh_cache:
                mesh_cache[key] = mesh_for(out, moving, name, angle)
        for a, b in itertools.combinations(pair_names, 2):
            if frozenset((a, b)) in excluded_pairs:
                continue
            if not (moving[a] or moving[b]) and angle != manifest["angles_deg"][0]:
                continue
            ma = mesh_cache[(a, angle if moving[a] else 0)]
            mb = mesh_cache[(b, angle if moving[b] else 0)]
            volume = intersection_cm3(ma, mb)
            if volume > COLLISION_EPS_CM3:
                collisions.append({"angle_deg": angle, "a": a, "b": b, "volume_cm3": round(volume, 6)})

    supports = []
    for check in manifest["support_checks"]:
        probe = load_mesh(out / "probes" / f"{check['probe']}.stl")
        probe_volume = exported_volume_cm3(probe)
        part_rows = []
        # The exported annular probe straddles the nominal mating plane by
        # equal 0.5 mm slabs.  Each part is therefore measured against its
        # own half-ring, not against material that belongs to its neighbour.
        available_volume = probe_volume / 2.0
        for name in check["parts"]:
            coverage = min(1.0, intersection_cm3(mesh_for(out, moving, name, 0), probe) / available_volume)
            part_rows.append({"body": name, "material_fraction": round(coverage, 4), "pass": coverage >= SUPPORT_MIN})
        supports.append({
            "finding": check["finding"],
            "joint": check["joint"],
            "probe_volume_cm3": round(probe_volume, 6),
            "available_probe_volume_per_part_cm3": round(available_volume, 6),
            "parts": part_rows,
            "pass": all(row["pass"] for row in part_rows),
        })

    by_component = {row["body"]: row for row in components}
    encoder_gap = mesh_clearance_mm(mesh_for(out, moving, "magnet", 0), mesh_for(out, moving, "as5600_board", 0))
    actuator_names = ("cradle", "kfl08", "fit0186", "tr8_rod", "pulleys_belt", "nut_arm", "nut_trunnion", "g14")
    basket = mesh_for(out, moving, "basket", 0)
    actuator_basket = []
    for angle in manifest["angles_deg"]:
        for name in actuator_names:
            clearance = mesh_clearance_mm(mesh_for(out, moving, name, angle), basket)
            actuator_basket.append({"angle_deg": angle, "body": name, "clearance_mm": round(clearance, 4)})
    worst_basket = min(actuator_basket, key=lambda row: row["clearance_mm"])

    clearance_gates = []
    for check in manifest.get("minimum_clearances", []):
        rows = []
        for angle in manifest["angles_deg"]:
            for left, right in check["pairs"]:
                clearance = mesh_clearance_mm(
                    mesh_for(out, moving, left, angle), mesh_for(out, moving, right, angle)
                )
                rows.append({"angle_deg": angle, "a": left, "b": right, "clearance_mm": round(clearance, 4)})
        worst = min(rows, key=lambda row: row["clearance_mm"])
        clearance_gates.append({
            "name": check["name"],
            "minimum_mm": check["min_mm"],
            "worst": worst,
            "pass": worst["clearance_mm"] + 1e-4 >= check["min_mm"],
        })

    evidence = {
        "1": collision_lookup(collisions, "nut_arm", "tr8_rod") + collision_lookup(collisions, "nut_arm", "g14"),
        "2": {"components": by_component["nut_arm"], "trunnion_collisions": collision_lookup(collisions, "nut_arm", "nut_trunnion")},
        "3": [row for row in supports if row["finding"] == 3 and not row["pass"]],
        "4": collision_lookup(collisions, "cassette_L", "arch") + collision_lookup(collisions, "cassette_R", "arch"),
        "5": sum((collision_lookup(collisions, cassette, console) for cassette in ("cassette_L", "cassette_R") for console in ("console_inboard", "console_outboard")), []),
        "6": {name: by_component[name] for name in ("lower_pocket_L", "lower_pocket_R")},
        "7": [row for row in supports if row["finding"] == 7 and not row["pass"]],
        "8": [row for row in supports if row["finding"] == 8 and not row["pass"]],
        "10": {
            "collisions": sum((collision_lookup(collisions, a, b) for a, b in (("shaft_R", "magnet_cap"), ("shaft_R", "as5600_board"), ("magnet_cap", "cassette_R"), ("magnet_cap", "bearing_R"))), []),
            "chip_magnet_clearance_mm": round(encoder_gap, 4),
        },
    }
    finding_fail = {
        "1": bool(evidence["1"]),
        "2": (not by_component["nut_arm"]["pass"]) or bool(evidence["2"]["trunnion_collisions"]),
        "3": bool(evidence["3"]),
        "4": bool(evidence["4"]),
        "5": bool(evidence["5"]),
        "6": any(not by_component[name]["pass"] for name in ("lower_pocket_L", "lower_pocket_R")),
        "7": bool(evidence["7"]),
        "8": bool(evidence["8"]),
        "9": any(not row["pass"] for row in supports if row["finding"] == 9),
        "10": bool(evidence["10"]["collisions"]) or not (0.5 <= encoder_gap <= 3.0),
    }
    mechanism_status = "PASS" if (
        not any(finding_fail[key] for key in ("1", "2", "3", "4", "5", "10"))
        and not collisions
        and worst_basket["clearance_mm"] >= 15.0
        and all(row["pass"] for row in clearance_gates)
    ) else "FAIL"
    frame_names = ("upper_deck_L", "upper_deck_R", "lower_pocket_L", "lower_pocket_R", "guide_L", "guide_R", "cheek_L", "cheek_R", "upper_bridge")
    frame_volume_cm3 = sum(exported_volume_cm3(mesh_for(out, moving, name, 0)) for name in frame_names)
    frame_mass_kg = frame_volume_cm3 * 1.27 / 1000.0
    frame_weight_n = frame_mass_kg * 9.81
    right_probes = [row for row in manifest["support_checks"] if row["finding"] in (7, 9) and "cheek_R" in row["joint"]]
    probe_x = [float(load_mesh(out / "probes" / f"{row['probe']}.stl").centroid[0]) for row in right_probes]
    bolt_span_mm = max(probe_x) - min(probe_x)
    torque_force_n = 12410.0 / bolt_span_mm
    support_fraction = min(part["material_fraction"] for row in supports if row["finding"] in (7, 9) for part in row["parts"])
    annulus_area_mm2 = np.pi * (5.0**2 - 2.3**2) * support_fraction
    bearing_stress_mpa = (torque_force_n + frame_weight_n) / annulus_area_mm2
    strength_sf = 18.0 / bearing_stress_mpa
    strength = {
        "source": "exported frame meshes and exported fastener probes",
        "frame_volume_cm3": round(frame_volume_cm3, 4),
        "petg_density_g_cm3": 1.27,
        "frame_mass_kg": round(frame_mass_kg, 4),
        "frame_weight_n": round(frame_weight_n, 4),
        "measured_bolt_span_mm": round(bolt_span_mm, 4),
        "load_torque_nm": 12.41,
        "torque_couple_force_n": round(torque_force_n, 4),
        "minimum_support_fraction": round(support_fraction, 4),
        "petg_bearing_stress_mpa": round(bearing_stress_mpa, 4),
        "petg_allowable_mpa": 18.0,
        "safety_factor": round(strength_sf, 4),
        "pass": strength_sf >= 1.5,
    }
    cassette_frame_rows = [row for row in collisions if (row["a"].startswith("cassette_") and row["b"] in frame_names) or (row["b"].startswith("cassette_") and row["a"] in frame_names)]
    finding_fail["13"] = bool(cassette_frame_rows)
    frame_status = "PASS" if (
        not collisions
        and all(row["pass"] for row in components)
        and all(row["pass"] for row in supports)
        and strength["pass"]
    ) else "FAIL"
    result = {
        "gate": "P2-108f exported-mesh audit",
        "geometry_ref": source_ref,
        "source_files_match_ref": source_match,
        "status": "FAIL" if collisions or any(not row["pass"] for row in components) or any(not row["pass"] for row in supports) else "PASS",
        "thresholds": {"collision_cm3": COLLISION_EPS_CM3, "fastener_material_fraction": SUPPORT_MIN, "printed_connected_components": 1},
        "angles_deg": manifest["angles_deg"],
        "nominal_exclusions": manifest["nominal_exclusions"],
        "clearance_gates": clearance_gates,
        "printed_components": components,
        "collisions": collisions,
        "fastener_support": supports,
        "review_findings_fail": finding_fail,
        "review_finding_evidence": evidence,
        "mechanism": {
            "status": mechanism_status,
            "m8_head_to_a1": next(row for row in clearance_gates if row["name"] == "m8_head_to_a1"),
            "chip_magnet_clearance_mm": round(encoder_gap, 4),
            "actuator_basket_minimum": worst_basket,
            "actuator_basket_sweep": actuator_basket,
        },
        "frame": {
            "status": frame_status,
            "strength_12_41_nm_plus_weight": strength,
            "cassette_sweep_coordinate_gate": {"collision_rows": cassette_frame_rows, "pass": not cassette_frame_rows},
        },
    }
    result["status"] = "PASS" if mechanism_status == "PASS" and frame_status == "PASS" else "FAIL"
    return result


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--openscad", default=os.environ.get("OPENSCAD_BIN", "openscad"))
    parser.add_argument("--jobs", type=int, default=max(1, min(8, os.cpu_count() or 1)))
    parser.add_argument("--source-ref", default="dcd5fd0d")
    parser.add_argument("--skip-export", action="store_true")
    args = parser.parse_args()
    script = Path(__file__).resolve()
    repo = script.parents[2]
    manifest_path = script.with_name("p2108f-mesh-gate-manifest.json")
    manifest = json.loads(manifest_path.read_text())
    if not args.skip_export:
        export_meshes(repo, args.out, manifest, args.openscad, args.jobs)
    result = evaluate(repo, args.out, manifest, args.source_ref)
    result_path = script.with_name("p2108f-mesh-gate-results.json")
    result_path.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n")
    print(f"status: {result['status']}")
    for row in result["collisions"]:
        print(f"FAIL collision {row['angle_deg']}deg {row['a']} / {row['b']}: {row['volume_cm3']} cm3")
    for row in result["clearance_gates"]:
        if not row["pass"]:
            print(f"FAIL clearance {row['name']}: {row['worst']['clearance_mm']} < {row['minimum_mm']} mm")
    for row in result["printed_components"]:
        if not row["pass"]:
            print(f"FAIL components {row['body']}: {row['connected_components']}")
    for row in result["fastener_support"]:
        if not row["pass"]:
            print(f"FAIL support {row['joint']}")
    expected = {"1", "2", "3", "4", "5", "6", "7", "8", "10"}
    proved = {key for key, failed in result["review_findings_fail"].items() if failed}
    return 0 if result["status"] == "PASS" else (2 if proved == expected else 3)


if __name__ == "__main__":
    raise SystemExit(main())
