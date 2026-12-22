#!/usr/bin/env python3
"""Independent mesh/inventory gate for the locked P2-40 wheel flange."""
from __future__ import annotations
import json, struct, sys
from pathlib import Path

path=Path(sys.argv[1])
raw=path.read_bytes()
if len(raw)<84: raise SystemExit("P2-40 flange FAIL: empty STL")
n=struct.unpack_from("<I",raw,80)[0]
if 84+n*50!=len(raw): raise SystemExit("P2-40 flange FAIL: malformed binary STL")
lo=[1e9]*3; hi=[-1e9]*3; edges={}; v6=0.0
for i in range(n):
    rec=struct.unpack_from("<12fH",raw,84+i*50)
    tri=[rec[3:6],rec[6:9],rec[9:12]]
    for p in tri:
        for j,x in enumerate(p): lo[j]=min(lo[j],x); hi[j]=max(hi[j],x)
    a,b,c=tri
    v6 += (a[0]*(b[1]*c[2]-b[2]*c[1])+a[1]*(b[2]*c[0]-b[0]*c[2])+a[2]*(b[0]*c[1]-b[1]*c[0]))
    for p,q in ((a,b),(b,c),(c,a)):
        key=tuple(sorted((tuple(round(x,5) for x in p),tuple(round(x,5) for x in q))))
        edges[key]=edges.get(key,0)+1
bbox=[hi[i]-lo[i] for i in range(3)]
checks={
    "one_watertight_body":all(v==2 for v in edges.values()),
    "fits_250x250_bed":bbox[0]<=250 and bbox[1]<=250,
    "positive_volume":abs(v6)/6>1000,
    "nominal_flange_d_mm":round(max(bbox[0],bbox[1]),1)==82.0,
    "height_includes_socket_mm":bbox[2]>=17.7,
}
result={
    "status":"PASS" if all(checks.values()) else "FAIL",
    "release":"GEOMETRY_LOCKED_BENCH_REVIEW_P2_40_OPERATION_HOLD",
    "triangles":n,"bbox_mm":[round(x,3) for x in bbox],
    "volume_mm3":round(abs(v6)/6,2),"checks":checks,
    "locked_datums":{"hub_socket_d_mm":40.4,"wheel_hole_d_mm":6.8,
      "wheel_pcd_mm":62.4,"wheel_pcd_measurement_uncertainty_mm":0.3,
      "bolt":"M6x22","source":"P2-106d physical PASS, two independent measurements"},
}
(path.parent/"p240-final-wheel-flange-gates.json").write_text(json.dumps(result,indent=2,ensure_ascii=False)+"\n")
print(json.dumps(result,indent=2,ensure_ascii=False))
raise SystemExit(0 if result["status"]=="PASS" else 1)
