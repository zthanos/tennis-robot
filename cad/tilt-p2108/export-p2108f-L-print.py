#!/usr/bin/env python3
"""P2-108f Y- print STLs: rigid print poses of the exact meshes the gate passed.

Usage: export-p2108f-L-print.py GATE_OUT_DIR [PART ...]   (default: all parts)
Exporting from the gate meshes (not a second OpenSCAD render) guarantees that
the printed geometry and hand are the ones that were collision-checked.
"""
import sys
from pathlib import Path
import manifold3d as md
import numpy as np
import trimesh

BED = 256.0
X, Y, Z = np.eye(3)
S0 = np.array([127.0, 0.0, 51.837363636 + 110 - 220])
U = S0 / np.linalg.norm(S0)
N = np.array([-U[2], 0.0, U[0]])
# rows = installed directions that become print X, Y, Z (right-handed)
POSE = {
    "cassette_L": (X, -Z, Y),
    "bearing_retainer_L": (X, Z, -Y),
    "cheek_L": (X, Z, -Y),
    "console_inboard": (X, -Z, Y),
    "console_outboard": (X, -Z, Y),
    "nut_trunnion": (N, -Y, U),
    "magnet_cap": (N, U, Y),
    "as5600_mount": (X, Z, -Y),
    "nut_arm": (X, Y, Z),
    "upper_deck_L": (X, -Y, -Z),
    "cradle": (N, -Y, U),
    "lower_pocket_L": (X, Y, Z),
    "guide_L": (X, -Y, -Z),
}
# Not a gate body: export it first into GATE_OUT_DIR/bodies/<name>__0.stl with
# -D 'body="cassette_L_fit_gauge"' p2108f-mesh-gates.scad, then name it here.
COUPON = {"cassette_L_fit_gauge": (X, -Z, Y), "bearing_seat_coupon": (X, Y, Z)}


def clean(mesh):
    m = md.Mesh(np.asarray(mesh.vertices, np.float32), np.asarray(mesh.faces, np.uint32))
    m.merge()
    solid = md.Manifold(m)
    assert solid.status() == md.Error.NoError, solid.status()
    return solid.simplify(1e-3)


def main():
    src = Path(sys.argv[1]) / "bodies"
    out = Path(__file__).resolve().parent / "print-p2108f-L"
    out.mkdir(exist_ok=True)
    bad = 0
    for name in sys.argv[2:] or POSE:
        gate = clean(trimesh.load_mesh(src / f"{name}__0.stl"))
        rot = np.array({**POSE, **COUPON}[name])
        assert np.linalg.det(rot) > 0.999, name
        solid = gate.transform(np.column_stack([rot, np.zeros(3)]))
        b = solid.bounding_box()
        solid = solid.translate((-b[0], -b[1], -b[2]))
        g = solid.to_mesh()
        path = (out.parent / "print-coupons" if name in COUPON else out) / f"{name}.stl"
        trimesh.Trimesh(g.vert_properties[:, :3], g.tri_verts, process=False).export(path)
        m = trimesh.load_mesh(path)
        n, c, a = m.face_normals, m.triangles_center, m.area_faces
        bed = (c[:, 2] < 0.02) & (n[:, 2] < -0.99)
        over = (n[:, 2] < -0.72) & ~bed
        size = np.ptp(m.bounds, axis=0)
        ok = (m.is_watertight and m.body_count == 1 and abs(m.bounds[0, 2]) < 1e-3
              and (size < BED).all() and abs(m.volume / gate.volume() - 1) < 1e-3)
        bad += not ok
        print(f"{'OK ' if ok else 'BAD'} {name:17s} {size.round(1)} wt={m.is_watertight} bodies={m.body_count} "
              f"z0={m.bounds[0,2]:.3f} V={m.volume/1000:.1f}cm3 (gate {gate.volume()/1000:.1f}) A={m.area/100:.0f}cm2 "
              f"bed={a[bed].sum()/100:.1f}cm2 overhang={a[over].sum()/100:.1f}cm2")
    return bad


if __name__ == "__main__":
    raise SystemExit(main())
