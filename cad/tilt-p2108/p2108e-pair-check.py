#!/usr/bin/env python3
"""Exhaustive P2-108e internal and new-vs-baseline full-robot collision gate."""
from __future__ import annotations
import concurrent.futures as cf
import itertools, json, os, subprocess
from pathlib import Path
import manifold3d as m3d
import numpy as np
import trimesh

HERE=Path(__file__).resolve().parent
OUT=HERE/"qa-p2108e"
OPENSCAD=os.environ.get("OPENSCAD_BIN","/snap/bin/openscad-nightly")
ANGLES=(-3,0,20)
MOVING=("upper_decks","lower_decks","standoffs","nut_arm","cheeks","guides",
        "wheels","flanges","spiders","clamps","flywheel_motors","encoder_magnet")
FIXED=("cassette","encoder_fixed","stops","actuator_carrier","kfl08","thrust_stack","tr8",
       "pulley_tr8","pulley_motor","belt","fit0186","g14_nut","belt_guard","microswitch")
CONTEXT=("ctx_chassis","ctx_drive","ctx_ski","ctx_arch","ctx_rear_pod","ctx_rear_panels_f","ctx_basket_p2105a")
QA=("ball_sweep",)
BODIES=MOVING+FIXED+CONTEXT+QA

# Volumetric engagement that is correct by design (shaft/bore, belt/pulley,
# hardware envelope in its mount). Coplanar contacts have zero volume and do
# not need exclusion.
INTENDED={tuple(sorted(x)) for x in (
    ("clamps","flywheel_motors"),("tr8","kfl08"),("tr8","thrust_stack"),
    ("tr8","pulley_tr8"),("tr8","g14_nut"),("pulley_tr8","belt"),
    ("pulley_motor","belt"),("pulley_motor","fit0186"),("fit0186","actuator_carrier"),
    ("g14_nut","nut_arm"),("cassette","ctx_arch"),
    ("cassette","encoder_fixed"),
    ("ball_sweep","wheels"),("nut_arm","tr8"),
)}

def export(job):
    angle,name=job; out=OUT/f"{angle}__{name}.stl"
    cmd=[OPENSCAD,"--backend=Manifold","-q","-o",str(out),
         "-D",f'qa_body="{name}"',"-D",f"check_angle={angle}",str(HERE/"p2108e-qa-scene.scad")]
    r=subprocess.run(cmd,capture_output=True,text=True,timeout=600)
    return angle,name,r.returncode,r.stderr[-600:],out.exists()

def manifold(mesh):
    return m3d.Manifold(m3d.Mesh(vert_properties=np.asarray(mesh.vertices,np.float32),
                                 tri_verts=np.asarray(mesh.faces,np.uint32)))

def main():
    OUT.mkdir(exist_ok=True)
    jobs=list(itertools.product(ANGLES,BODIES))
    with cf.ThreadPoolExecutor(max_workers=min(6,os.cpu_count() or 2)) as ex:
        status=list(ex.map(export,jobs))
    failures=[{"angle":a,"body":n,"stderr":e} for a,n,rc,e,ok in status if rc or not ok]
    solids={}
    for a,n,rc,e,ok in status:
        if rc or not ok: continue
        mesh=trimesh.load(OUT/f"{a}__{n}.stl",force="mesh")
        if len(mesh.faces): solids[a,n]=(manifold(mesh),mesh)
    rows=[]; unexpected=[]; intended=[]; checked=0
    mechanism=set(MOVING+FIXED); context=set(CONTEXT)
    for angle in ANGLES:
        for a,b in itertools.combinations(BODIES,2):
            if {a,b}<=context: continue # established 96/44 baseline, not a new pair
            if "ball_sweep" in (a,b) and (a=="ctx_basket_p2105a" or b=="ctx_basket_p2105a"):
                continue # reserved collection envelope is not a physical wall
            if (angle,a) not in solids or (angle,b) not in solids: continue
            checked+=1
            ma,ta=solids[angle,a]; mb,tb=solids[angle,b]
            ba,bb=ma.bounding_box(),mb.bounding_box()
            if any(ba[i+3]<=bb[i] or bb[i+3]<=ba[i] for i in range(3)):
                continue
            inter=ma^mb; vol=inter.volume()
            if vol<=0.01: continue
            pair=tuple(sorted((a,b)))
            row={"angle_deg":angle,"a":a,"b":b,"intersection_mm3":round(vol,3),
                 "scope":"ball_path" if "ball_sweep" in (a,b) else ("internal" if a in mechanism and b in mechanism else "new_vs_96_44"),
                 "classification":"intended_hardware_engagement" if pair in INTENDED else "unexpected_collision"}
            rows.append(row)
            (intended if pair in INTENDED else unexpected).append(row)
    result={"status":"PASS" if not failures and not unexpected else "FAIL",
            "baseline":"96 bodies / 44 known collision pairs; context-context pairs excluded",
            "angles_deg":ANGLES,"body_groups":len(BODIES),"pair_angle_checks":checked,
            "export_failures":failures,"unexpected_collisions":unexpected,
            "intended_engagements":intended,"all_nonzero_intersections":rows}
    (HERE/"p2108e-pair-results.json").write_text(json.dumps(result,indent=2,ensure_ascii=False)+"\n")
    print(json.dumps(result,indent=2,ensure_ascii=False))
    return 0 if result["status"]=="PASS" else 1

if __name__=="__main__": raise SystemExit(main())
