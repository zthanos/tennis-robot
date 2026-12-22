#!/usr/bin/env python3
"""Inventory and bed-envelope gates for the P2-108e HOLD STL set."""
from __future__ import annotations
import json, struct
from pathlib import Path

HERE=Path(__file__).resolve().parent
OUT=HERE/"stl-p2108e-hold"
rows=[]
for path in sorted(OUT.glob("p2108e_*.stl")):
    raw=path.read_bytes()
    if len(raw)<84: raise SystemExit(f"empty STL: {path.name}")
    n=struct.unpack_from("<I",raw,80)[0]
    if 84+n*50!=len(raw): raise SystemExit(f"non-binary/malformed STL: {path.name}")
    lo=[1e9]*3; hi=[-1e9]*3; v6=0.0
    for i in range(n):
        r=struct.unpack_from("<12fH",raw,84+i*50); a,b,c=r[3:6],r[6:9],r[9:12]
        for p in (a,b,c):
            for j,x in enumerate(p):lo[j]=min(lo[j],x);hi[j]=max(hi[j],x)
        v6 += (a[0]*(b[1]*c[2]-b[2]*c[1])+a[1]*(b[2]*c[0]-b[0]*c[2])+a[2]*(b[0]*c[1]-b[1]*c[0]))
    bbox=[hi[i]-lo[i] for i in range(3)]
    flat=min((bbox[i],bbox[(i+1)%3]) for i in range(3))
    fits=any(bbox[i]<=250 and bbox[j]<=250 for i,j in ((0,1),(0,2),(1,2)))
    rows.append({"part":path.stem,"triangles":n,"bbox_mm":[round(x,2) for x in bbox],
                 "volume_mm3":round(abs(v6)/6,2),"fits_250x250_in_some_orientation":fits})
result={"status":"PASS" if rows and all(r["fits_250x250_in_some_orientation"] for r in rows) else "FAIL",
        "release":"HOLD_DO_NOT_PRINT_STRUCTURAL_PARTS","mesh_count":len(rows),"parts":rows}
(HERE/"p2108e-hold-gates.json").write_text(json.dumps(result,indent=2,ensure_ascii=False)+"\n")
print(json.dumps(result,indent=2,ensure_ascii=False))
raise SystemExit(0 if result["status"]=="PASS" else 1)
