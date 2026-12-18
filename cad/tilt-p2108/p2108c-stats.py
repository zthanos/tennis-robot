#!/usr/bin/env python3
"""Binary/ASCII STL volume and bed-footprint report for P2-108c HOLD meshes."""
from __future__ import annotations
import json, struct
from pathlib import Path

HERE=Path(__file__).resolve().parent
MULT={"cassette_plate_L":1,"cassette_plate_R":1,"arch_spacer":4,
      "pivot_half_L":1,"pivot_half_R":1,"dummy_side_arm":2,
      "ballast_beam":1,"ballast_cradle":2,"nut_carriage":1,
      "actuator_trunnion":1,"fit0186_clamp":1,"stop_fixed_low":1,
      "stop_fixed_high":1,"stop_striker":1,"switch_mount":2,
      "as5600_mount":1,"magnet_cap":1}
MOVING={"pivot_half_L","pivot_half_R","dummy_side_arm","ballast_beam",
        "ballast_cradle","nut_carriage","stop_striker","magnet_cap"}

def triangles(path):
    raw=path.read_bytes()
    n=struct.unpack_from("<I",raw,80)[0]
    if 84+n*50==len(raw):
        for i in range(n):
            vals=struct.unpack_from("<12fH",raw,84+i*50)
            yield (vals[3:6],vals[6:9],vals[9:12])
        return
    verts=[]
    for line in raw.decode(errors="ignore").splitlines():
        s=line.split()
        if len(s)==4 and s[0]=="vertex":
            verts.append(tuple(map(float,s[1:])))
            if len(verts)==3: yield tuple(verts); verts=[]

def stats(path):
    lo=[float("inf")]*3; hi=[-float("inf")]*3; v6=0.0
    for a,b,c in triangles(path):
        for p in (a,b,c):
            for i,x in enumerate(p): lo[i]=min(lo[i],x); hi[i]=max(hi[i],x)
        v6 += a[0]*(b[1]*c[2]-b[2]*c[1])+a[1]*(b[2]*c[0]-b[0]*c[2])+a[2]*(b[0]*c[1]-b[1]*c[0])
    return abs(v6)/6, [hi[i]-lo[i] for i in range(3)]

rows=[]; moving_solid=0; all_solid=0
for key,mult in MULT.items():
    p=HERE/"stl-p2108c-hold"/f"p2108c_{key}.stl"
    vol,bbox=stats(p); mass=vol/1000*1.24*mult
    rows.append({"part":key,"quantity":mult,"volume_each_cm3":round(vol/1000,2),
                 "solid_PLA_mass_total_g":round(mass,1),
                 "bbox_mm":[round(x,2) for x in bbox]})
    all_solid+=mass
    if key in MOVING: moving_solid+=mass
result={"status":"GEOMETRY_ONLY_NOT_SLICER_ESTIMATE","density_g_cm3":1.24,
        "parts":rows,"solid_equivalent_all_g":round(all_solid,1),
        "solid_equivalent_moving_frame_g":round(moving_solid,1),
        "dummy_target_total_g":1900,
        "ballast_rule":"weigh printed moving frame plus hardware; add retained ballast to 1900 g and verify CoM [-174.8,0,105.5]"}
(HERE/"p2108c-stats.json").write_text(json.dumps(result,indent=2,ensure_ascii=False)+"\n")
print(json.dumps(result,indent=2,ensure_ascii=False))
