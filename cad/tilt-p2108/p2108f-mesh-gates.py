#!/usr/bin/env python3
"""Mesh-derived P2-108f connectivity, collision and fastener-support gates."""
from __future__ import annotations

import argparse
import concurrent.futures
import functools
import hashlib
import itertools
import json
import os
import subprocess
import sys
from pathlib import Path

import manifold3d
import numpy as np
import trimesh


COLLISION_EPS_CM3 = 1e-5
SUPPORT_MIN = 0.90
EXTRA_DEFINES: list[str] = []
# Low switch, real lever posed at the click height and bottomed on the body.
LOW_LEVER_PROBES = ("low_lever_click", "low_lever_pressed")
SOURCE_FILES = ("p2108f-motion.scad", "p2108f-frame.scad")


@functools.lru_cache(maxsize=None)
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
        return abs(float((solid_of(a) ^ solid_of(b)).volume())) / 1000.0
    except Exception as exc:
        raise RuntimeError(f"mesh Boolean failed: {exc}") from exc


def mesh_clearance_mm(a: trimesh.Trimesh, b: trimesh.Trimesh) -> float:
    """Bidirectional vertex-to-triangle distance on exported meshes."""
    _, da, _ = trimesh.proximity.closest_point_naive(b, a.vertices)
    _, db, _ = trimesh.proximity.closest_point_naive(a, b.vertices)
    return float(min(np.min(da), np.min(db)))


_SOLIDS: dict[int, manifold3d.Manifold] = {}


def solid_of(value: trimesh.Trimesh) -> manifold3d.Manifold:
    if id(value) not in _SOLIDS:  # meshes are kept alive by the load_mesh cache
        mesh = manifold3d.Mesh(np.asarray(value.vertices, np.float32), np.asarray(value.faces, np.uint32))
        mesh.merge()
        solid = manifold3d.Manifold(mesh)
        if solid.status() != manifold3d.Error.NoError:
            raise RuntimeError(f"invalid solid: {solid.status()}")
        _SOLIDS[id(value)] = solid
    return _SOLIDS[id(value)]


def exact_gap_mm(a: trimesh.Trimesh, b: trimesh.Trimesh, search_mm: float = 60.0) -> float:
    """Exact triangle/triangle distance; 0 on overlap, search_mm when farther."""
    return float(solid_of(a).min_gap(solid_of(b), search_mm))


def insertion_row(check: dict, mesh_of) -> dict:
    """Slide the bodies from inboard to their seat past the fitted neighbours."""
    worst, overlap = {}, {}
    steps = np.arange(0.0, check["travel_mm"] + 1e-9, check["step_mm"])
    for other, minimum in check["against"].items():
        fixed = solid_of(mesh_of(other))
        box = fixed.bounding_box()
        for name in check["bodies"]:
            part = solid_of(mesh_of(name))
            for step in steps:
                posed = part.translate((0.0, -check["side"] * float(step), 0.0))
                b = posed.bounding_box()
                if any(b[i] - box[i + 3] > 10 or box[i] - b[i + 3] > 10 for i in range(3)):
                    continue
                if minimum:
                    gap = float(posed.min_gap(fixed, 10.0))
                    worst[other] = min(worst.get(other, 10.0), gap)
                overlap[other] = max(overlap.get(other, 0.0), (posed ^ fixed).volume() / 1000.0)
    return {
        "name": check["name"], "travel_mm": check["travel_mm"], "step_mm": check["step_mm"],
        "minimum_gap_mm": {k: round(v, 4) for k, v in worst.items()},
        "maximum_overlap_cm3": {k: round(v, 6) for k, v in overlap.items()},
        "pass": all(v <= COLLISION_EPS_CM3 for v in overlap.values())
        and all(worst.get(k, 10.0) + 1e-4 >= v for k, v in check["against"].items() if v),
    }


def tool_row(check: dict, body_rows: list[dict], mesh_of) -> dict:
    """Straight tool cylinder along Y at 0 degrees against every other body."""
    if "xz" in check:
        x, z = check["xz"]
    else:
        box = mesh_of(check["body_axis"]).bounds
        x, z = float(box[:, 0].mean()), float(box[:, 2].mean())
    y0, y1 = check["y"]
    tool = manifold3d.Manifold.cylinder(y1 - y0, check["d_mm"] / 2, -1, 48).rotate((-90, 0, 0)).translate((x, y0, z))
    hits = {}
    for row in body_rows:
        if row.get("clearance_only") or row["name"] == check.get("own"):
            continue
        volume = (tool ^ solid_of(mesh_of(row["name"]))).volume() / 1000.0
        if volume > COLLISION_EPS_CM3:
            hits[row["name"]] = round(volume, 4)
    blocking = [name for name in hits if name not in check["not_fitted"]]
    return {"name": check["name"], "d_mm": check["d_mm"], "y_mm": check["y"], "hits_cm3": hits,
            "must_be_removed": [n for n in check["not_fitted"] if n in hits], "pass": not blocking}


def press_row(check: dict, mesh_of) -> dict:
    """Push a part past its float onto a bearing; only the outer ring may be touched."""
    bearing = mesh_of(check["against"])
    hit = solid_of(mesh_of(check["body"])).translate(tuple(check["push"])) ^ solid_of(bearing)
    centre = bearing.bounds.mean(axis=0)
    points = hit.to_mesh().vert_properties[:, :3] - centre
    radii = np.hypot(points[:, 0], points[:, 2]) if len(points) else np.array([0.0])
    low, high = (float(v) * 2 for v in (radii.min(), radii.max()))
    return {"name": f"{check['body']}_on_{check['against']}", "contact_d_mm": [round(low, 3), round(high, 3)],
            "pass": low >= check["contact_d_mm"][0] and high <= check["contact_d_mm"][1]}


def git_blob_hash(root: Path, ref: str, relative: str) -> str:
    if ref == "WORKTREE":
        return worktree_hash(root / "cad/tilt-p2108" / relative)
    data = subprocess.check_output(["git", "show", f"{ref}:cad/tilt-p2108/{relative}"], cwd=root)
    return hashlib.sha256(data).hexdigest()


def worktree_hash(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def export_one(openscad: str, selector: Path, target: Path, define: str, angle: int) -> None:
    target.parent.mkdir(parents=True, exist_ok=True)
    command = [openscad, "--backend=Manifold", "-o", str(target), "-D", define, "-D", f"angle={angle}", *EXTRA_DEFINES, str(selector)]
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
    for row in manifest.get("bearing_checks", []):
        target = out / "probes" / f"{row['probe']}.stl"
        tasks.append((openscad, selector, target, f'probe="{row["probe"]}"', 0))
    for probe in LOW_LEVER_PROBES:
        target = out / "probes" / f"{probe}.stl"
        tasks.append((openscad, selector, target, f'probe="{probe}"', 0))
    for event_angle in manifest.get("event_angles_deg", []):
        for name in ("limit_pin_L", "limit_pin_R", "cheek_L", "cheek_R", "microswitch_lever_low"):
            target = out / "bodies" / f"{name}__{event_angle}.stl"
            tasks.append((openscad, selector, target, f'body="{name}"', event_angle))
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
    pair_names = [row["name"] for row in body_rows if not row.get("clearance_only")]
    excluded_pairs = {
        frozenset(row["pair"] if isinstance(row, dict) else row)
        for row in manifest.get("collision_exclusions", [])
    }
    moving = {row["name"]: bool(row["moving"]) for row in body_rows}
    kinds = {row["name"]: row["kind"] for row in body_rows}
    for pair in excluded_pairs:
        left, right = tuple(pair)
        if moving[left] != moving[right]:
            raise RuntimeError(f"moving/fixed collision exclusion is forbidden: {left} / {right}")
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
    stop_overtravel = {
        (21, frozenset(("cheek_R", "microswitch_lever_high"))),
    }
    for angle in manifest["angles_deg"]:
        for name in names:
            key = (name, angle if moving[name] else 0)
            if key not in mesh_cache:
                mesh_cache[key] = mesh_for(out, moving, name, angle)
        for a, b in itertools.combinations(pair_names, 2):
            if frozenset((a, b)) in excluded_pairs:
                continue
            # The exported high V-15 lever is its undeflected rest shape: only
            # this endpoint overlap represents real lever overtravel.  The low
            # lever is exported deflected at every angle and needs no exemption.
            if (angle, frozenset((a, b))) in stop_overtravel:
                continue
            # Context envelopes are not physical peers of bodies in the same
            # moving frame, but every moving/fixed context pair is still gated.
            if moving[a] == moving[b] and "context" in (kinds[a], kinds[b]):
                continue
            # The drive train and chassis are built and frozen: they are gated
            # against every tilt body, moving or fixed, but not against each
            # other (envelope and D35 body model the same motor twice).
            if kinds[a] == "robot" and kinds[b] == "robot":
                continue
            if not (moving[a] or moving[b]) and angle != manifest["angles_deg"][0]:
                continue
            ma = mesh_cache[(a, angle if moving[a] else 0)]
            mb = mesh_cache[(b, angle if moving[b] else 0)]
            volume = intersection_cm3(ma, mb)
            # The M6 stop pin touches the slot end by design at the two hard
            # limits; only mesh-facet contact below 1e-4 cm3 is accepted there.
            stop_contact = (
                angle in (-4, 21) and volume <= 1e-4
                and frozenset((a, b)) in {frozenset((f"cassette_{s}", f"limit_pin_{s}")) for s in "LR"}
            )
            if volume > COLLISION_EPS_CM3 and not stop_contact:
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
    actuator_names = (
        "cradle", "kfl08", "kfl_screw_plus", "kfl_screw_minus", "fit0186", "motor_screws", "tr8_rod", "pulleys_belt", "nut_arm", "nut_trunnion", "g14",
        "trunnion_pin_sensor", "trunnion_pin_plain", "trunnion_nut_sensor", "trunnion_nut_plain",
        "cap_nut", "pin_nyloc", "magnet_cap", "magnet",
    )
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
                clearance = exact_gap_mm(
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

    for check in manifest.get("drive_clearances", []):
        rows = []
        for name in check["bodies"]:
            for other in check["against"]:
                for angle in manifest["angles_deg"] if moving[name] else [0]:
                    gap = exact_gap_mm(mesh_for(out, moving, name, angle), mesh_for(out, moving, other, angle))
                    rows.append({"angle_deg": angle, "a": name, "b": other, "clearance_mm": round(gap, 4)})
        worst = min(rows, key=lambda row: row["clearance_mm"])
        clearance_gates.append({
            "name": check["name"], "minimum_mm": check["min_mm"], "worst": worst,
            "pass": worst["clearance_mm"] + 1e-4 >= check["min_mm"],
        })

    at_zero = lambda name: mesh_for(out, moving, name, 0)
    insertions = [insertion_row(check, at_zero) for check in manifest.get("insertion_checks", [])]
    tools = [tool_row(check, body_rows, at_zero) for check in manifest.get("tool_access", [])]

    presses = [press_row(check, at_zero) for check in manifest.get("press_checks", [])]

    # Stage-2 pin strength is derived from annular exported probes. Probe
    # intersection volume divided by its annular area gives real mesh bearing
    # thickness at each trunnion/arm ear.
    rod_force_n = 113.0  # total rod force; about 56 N is carried by each ear
    bearing_rows = []
    for check in manifest.get("bearing_checks", []):
        probe = load_mesh(out / "probes" / f"{check['probe']}.stl")
        body = mesh_for(out, moving, check["body"], 0)
        area = abs(float(probe.volume)) / (probe.bounds[1, 1] - probe.bounds[0, 1])
        thickness = intersection_cm3(probe, body) * 1000.0 / area
        stress = rod_force_n / (check["load_diameter_mm"] * thickness)
        sf = 18.0 / stress
        bearing_rows.append({
            "name": check["name"], "mesh_thickness_mm": round(thickness, 4),
            "rod_force_n": round(rod_force_n, 4), "bearing_stress_mpa": round(stress, 4),
            "safety_factor": round(sf, 4), "pass": bool(sf >= 1.5),
        })

    lock_pairs = [
        ("sensor_captive_nut", "trunnion_pin_sensor", "trunnion_nut_sensor"),
        ("plain_captive_nut", "trunnion_pin_plain", "trunnion_nut_plain"),
        ("cap_nut", "trunnion_pin_sensor", "cap_nut"),
        ("plain_nyloc", "trunnion_pin_plain", "pin_nyloc"),
    ]
    lock_rows = []
    for label, left, right in lock_pairs:
        engagement = intersection_cm3(mesh_for(out, moving, left, 0), mesh_for(out, moving, right, 0))
        lock_rows.append({"name": label, "thread_engagement_cm3": round(engagement, 6), "pass": engagement > 0.001})
    cap_capture_clearance = mesh_clearance_mm(
        mesh_for(out, moving, "magnet_cap", 0), mesh_for(out, moving, "cap_nut", 0)
    )
    cap_capture = {"nut_to_pocket_clearance_mm": round(cap_capture_clearance, 4), "pass": cap_capture_clearance <= 0.2}

    stop_rows = []
    for label, endpoint in (("low", -4), ("high", 21)):
        for side in ("L", "R"):
            cassette = mesh_for(out, moving, f"cassette_{side}", endpoint)
            pin_name = f"limit_pin_{side}"
            contact_gap = mesh_clearance_mm(cassette, mesh_for(out, moving, pin_name, endpoint))
            interior = []
            for interior_angle in (-3, 0, 8, 15, 20):
                gap = mesh_clearance_mm(
                    mesh_for(out, moving, f"cassette_{side}", interior_angle),
                    mesh_for(out, moving, pin_name, interior_angle),
                )
                interior.append({"angle_deg": interior_angle, "gap_mm": round(gap, 4)})
            force = 260.0
            pin_shear_stress = force / (np.pi * 6.0**2 / 4.0)
            pin_bending_stress = 32.0 * force * 6.0 / (np.pi * 6.0**3)
            tongue_bearing_stress = force / (6.0 * 10.0)
            tongue_shear_stress = force / (2.0 * 8.0 * 10.0)
            strength = {
                "pin_shear_sf": round(120.0 / pin_shear_stress, 4),
                "pin_bending_sf": round(240.0 / pin_bending_stress, 4),
                "tongue_bearing_sf": round(18.0 / tongue_bearing_stress, 4),
                "tongue_shear_sf": round(18.0 / tongue_shear_stress, 4),
                "slot_end_bearing_sf": round(18.0 / tongue_bearing_stress, 4),
                "slot_end_shear_sf": round(18.0 / tongue_shear_stress, 4),
            }
            stop_rows.append({
                "limit": label, "side": side, "angle_deg": endpoint,
                "contact_gap_mm": round(contact_gap, 4), "interior_clearances": interior,
                "single_side_force_n": force, "strength": strength,
                "pass": bool(
                    contact_gap <= 0.08
                    and all(row["gap_mm"] >= 0.1 for row in interior)
                    and min(strength.values()) >= 2.0
                ),
            })

    switch_rows = []
    # Low switch: the deflected lever must follow the pin, the click-pose lever
    # must be reached at -3.5 and not before -3, and at the -4 stop the pin must
    # still be clear of the bottomed lever, so the hard stop takes the force.
    click, pressed = (load_mesh(out / "probes" / f"{name}.stl") for name in LOW_LEVER_PROBES)
    pin = {angle: mesh_for(out, moving, "limit_pin_L", angle) for angle in (-4, -3.5, -3)}
    follow = {angle: mesh_clearance_mm(mesh_for(out, moving, "microswitch_lever_low", angle), pin[angle]) for angle in pin}
    event_gap = mesh_clearance_mm(click, pin[-3.5])
    operating_gap = mesh_clearance_mm(click, pin[-3])
    operating_overlap = intersection_cm3(click, pin[-3])
    stop_overlap = intersection_cm3(click, pin[-4])
    bottom_gap = mesh_clearance_mm(pressed, pin[-4])
    bottom_overlap = intersection_cm3(pressed, pin[-4])
    switch_rows.append({
        "pusher": "limit_pin_L", "lever_model": "real bent lever, deflected by the pin",
        "limit": "low", "event_angle_deg": -3.5, "event_gap_mm": round(event_gap, 4),
        "operating_angle_deg": -3, "operating_gap_to_click_mm": round(operating_gap, 4),
        "stop_angle_deg": -4, "click_lever_overlap_at_stop_cm3": round(stop_overlap, 6),
        "bottomed_lever_gap_at_stop_mm": round(bottom_gap, 4),
        "bottomed_lever_overlap_at_stop_cm3": round(bottom_overlap, 6),
        "lever_follow_gap_mm": {str(angle): round(gap, 4) for angle, gap in follow.items()},
        "pass": bool(
            event_gap <= 0.08 and operating_gap >= 0.2 and operating_overlap <= COLLISION_EPS_CM3
            and stop_overlap > 0.0001 and bottom_gap > 0.0 and bottom_overlap <= COLLISION_EPS_CM3
        ),
    })
    for label, pusher, event_angle, operating_angle, stop_angle in (
        ("high", "cheek_R", 20.5, 20, 21),
    ):
        lever = mesh_for(out, moving, f"microswitch_lever_{label}", event_angle)
        pusher_event = mesh_for(out, moving, pusher, event_angle)
        pusher_operating = mesh_for(out, moving, pusher, operating_angle)
        pusher_stop = mesh_for(out, moving, pusher, stop_angle)
        event_gap = mesh_clearance_mm(lever, pusher_event)
        operating_gap = mesh_clearance_mm(
            mesh_for(out, moving, f"microswitch_lever_{label}", operating_angle), pusher_operating
        )
        lever_stop = mesh_for(out, moving, f"microswitch_lever_{label}", stop_angle)
        stop_overlap = intersection_cm3(lever_stop, pusher_stop)
        switch_rows.append({
            "pusher": pusher, "lever_model": "undeflected_rest_shape",
            "limit": label, "event_angle_deg": event_angle, "event_gap_mm": round(event_gap, 4),
            "operating_angle_deg": operating_angle, "operating_gap_mm": round(operating_gap, 4),
            "stop_angle_deg": stop_angle, "allowed_rest_lever_overlap_at_stop_cm3": round(stop_overlap, 6),
            "pass": bool(event_gap <= 0.08 and operating_gap >= 0.2 and stop_overlap > 0.0001),
        })

    rod_clearance_21 = mesh_clearance_mm(
        mesh_for(out, moving, "tr8_rod", 21), mesh_for(out, moving, "nut_arm", 21)
    )
    stage2_pass = (
        all(row["pass"] for row in bearing_rows)
        and all(row["pass"] for row in lock_rows)
        and cap_capture["pass"]
        and all(row["pass"] for row in stop_rows)
        and all(row["pass"] for row in switch_rows)
        and rod_clearance_21 >= 1.0
    )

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
        and all(row["pass"] for row in insertions + tools + presses)
        and stage2_pass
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
        "collision_exclusions": manifest["collision_exclusions"],
        "clearance_gates": clearance_gates,
        "insertion_paths": insertions,
        "tool_access": tools,
        "press_contacts": presses,
        "stage2": {
            "pin_bearing_strength": bearing_rows,
            "pin_locking": lock_rows,
            "cap_nut_capture": cap_capture,
            "stop_contacts_and_strength": stop_rows,
            "switch_events": switch_rows,
            "tr8_to_nut_arm_clearance_at_21_mm": round(rod_clearance_21, 4),
            "pass": stage2_pass,
        },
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
    parser.add_argument("--source-ref", default="WORKTREE")
    parser.add_argument("--skip-export", action="store_true")
    parser.add_argument("--centres", type=float, help="belt centre distance other than nominal; writes its own result file into --out")
    parser.add_argument("--switch-shift", type=float, help="low-switch slot position other than mid; writes its own result file into --out")
    args = parser.parse_args()
    if args.centres is not None:
        EXTRA_DEFINES.extend(["-D", f"$p108f_c={args.centres}"])
    if args.switch_shift is not None:
        EXTRA_DEFINES.extend(["-D", f"$p108f_sw_shift={args.switch_shift}"])
    script = Path(__file__).resolve()
    repo = script.parents[2]
    manifest_path = script.with_name("p2108f-mesh-gate-manifest.json")
    manifest = json.loads(manifest_path.read_text())
    if not args.skip_export:
        export_meshes(repo, args.out, manifest, args.openscad, args.jobs)
    result = evaluate(repo, args.out, manifest, args.source_ref)
    result_path = script.with_name("p2108f-mesh-gate-results.json")
    if args.centres is not None:
        result_path = args.out / "results.json"
        result["belt_centres_mm"] = args.centres
    if args.switch_shift is not None:
        result_path = args.out / "results.json"
        result["low_switch_shift_mm"] = args.switch_shift
    result_path.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n")
    print(f"status: {result['status']}")
    for row in result["collisions"]:
        print(f"FAIL collision {row['angle_deg']}deg {row['a']} / {row['b']}: {row['volume_cm3']} cm3")
    for row in result["clearance_gates"]:
        if not row["pass"]:
            print(f"FAIL clearance {row['name']}: {row['worst']['clearance_mm']} < {row['minimum_mm']} mm")
    for row in result["insertion_paths"] + result["tool_access"] + result["press_contacts"]:
        if not row["pass"]:
            print(f"FAIL path {row}")
    for row in result["printed_components"]:
        if not row["pass"]:
            print(f"FAIL components {row['body']}: {row['connected_components']}")
    for row in result["fastener_support"]:
        if not row["pass"]:
            print(f"FAIL support {row['joint']}")
    for group in ("pin_bearing_strength", "pin_locking", "stop_contacts_and_strength", "switch_events"):
        for row in result["stage2"][group]:
            if not row["pass"]:
                print(f"FAIL stage2 {group} {row}")
    if not result["stage2"]["cap_nut_capture"]["pass"]:
        print(f"FAIL stage2 cap_nut_capture {result['stage2']['cap_nut_capture']}")
    if result["stage2"]["tr8_to_nut_arm_clearance_at_21_mm"] < 1.0:
        print(f"FAIL stage2 tr8 clearance {result['stage2']['tr8_to_nut_arm_clearance_at_21_mm']} < 1.0 mm")
    expected = {"1", "2", "3", "4", "5", "6", "7", "8", "10"}
    proved = {key for key, failed in result["review_findings_fail"].items() if failed}
    return 0 if result["status"] == "PASS" else (2 if proved == expected else 3)


if __name__ == "__main__":
    raise SystemExit(main())
