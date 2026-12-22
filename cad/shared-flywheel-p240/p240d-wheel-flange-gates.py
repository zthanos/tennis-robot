#!/usr/bin/env python3
"""Independent dimensional/mesh gates for the single P2-106d coupon."""
from __future__ import annotations
import json, struct, sys
from pathlib import Path

path=Path(sys.argv[1])
raw=path.read_bytes()
if len(raw)<84:
    raise SystemExit("P2-106d FAIL: STL is empty or not binary")
n=struct.unpack_from("<I",raw,80)[0]
if 84+n*50!=len(raw):
    raise SystemExit("P2-106d FAIL: malformed binary STL")
lo=[1e9]*3; hi=[-1e9]*3; v6=0.0
edges={}
for i in range(n):
    rec=struct.unpack_from("<12fH",raw,84+i*50)
    tri=[rec[3:6],rec[6:9],rec[9:12]]
    for p in tri:
        for j,x in enumerate(p): lo[j]=min(lo[j],x); hi[j]=max(hi[j],x)
    a,b,c=tri
    v6 += (a[0]*(b[1]*c[2]-b[2]*c[1])+
           a[1]*(b[2]*c[0]-b[0]*c[2])+
           a[2]*(b[0]*c[1]-b[1]*c[0]))
    for p,q in ((a,b),(b,c),(c,a)):
        key=tuple(sorted((tuple(round(x,5) for x in p),tuple(round(x,5) for x in q))))
        edges[key]=edges.get(key,0)+1

bbox=[hi[i]-lo[i] for i in range(3)]
bad_edges=sum(v!=2 for v in edges.values())
checks={
    "one_watertight_body": bad_edges==0,
    "fits_250x250_bed": bbox[0]<=250 and bbox[1]<=250,
    "positive_volume": abs(v6)/6>1000,
    "nominal_flange_d_mm": round(max(bbox[0],bbox[1]),1)>=82,
    "height_includes_12p8_socket_mm": bbox[2]>=17.7,
}
result={"status":"PASS" if all(checks.values()) else "FAIL",
        "coupon_only_print_authorized":all(checks.values()),
        "triangles":n,"bbox_mm":[round(x,3) for x in bbox],
        "volume_mm3":round(abs(v6)/6,2),"nonmanifold_edges":bad_edges,
        "design_datums":{"hub_socket_d_mm":40.4,"bolt_slot_d_mm":6.6,
          "bolt_pcd_range_mm":[58,62],"flange_thickness_mm":5.0,
          "bolt":"M6x22, replace one at a time",
          "orientation":"adapter on rim face opposite valve; valve/service side remains free"},
        "checks":checks}
(path.parent/"p240d-wheel-flange-gates.json").write_text(json.dumps(result,indent=2,ensure_ascii=False)+"\n")
print(json.dumps(result,indent=2,ensure_ascii=False))
raise SystemExit(0 if result["status"]=="PASS" else 1)
