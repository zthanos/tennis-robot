#!/usr/bin/env python3
"""Dense sampled mesh gap from real A1 wheels at -3 deg to chassis and ski."""
from __future__ import annotations
import json,math,struct,sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree

HERE=Path(__file__).resolve().parent
def triangles(path):
 raw=Path(path).read_bytes()
 if len(raw)>=84:
  n=struct.unpack_from("<I",raw,80)[0]
  if 84+n*50==len(raw):
   for i in range(n):
    v=struct.unpack_from("<12fH",raw,84+i*50);yield np.array([v[3:6],v[6:9],v[9:12]])
   return
 verts=[]
 for line in raw.decode(errors="ignore").splitlines():
  s=line.split()
  if len(s)==4 and s[0]=="vertex":
   verts.append(tuple(map(float,s[1:])))
   if len(verts)==3:yield np.array(verts);verts=[]

def surface_samples(path,step=2.0):
 out=[]
 for t in triangles(path):
  if t[:,0].max()<250 or t[:,0].min()>570 or np.min(np.abs(t[:,1]))>285 or t[:,2].max()<-80 or t[:,2].min()>220:continue
  n=max(1,int(math.ceil(max(np.linalg.norm(t[1]-t[0]),np.linalg.norm(t[2]-t[0]),np.linalg.norm(t[2]-t[1]))/step)))
  # bounded barycentric grid gives <= roughly step error on planar faces
  for i in range(n+1):
   for j in range(n+1-i):
    out.append(t[0]+(t[1]-t[0])*(i/n)+(t[2]-t[0])*(j/n))
 return np.asarray(out)

def wheel_samples(a=-3):
 r=math.radians(a);ca,sa=math.cos(r),math.sin(r);p=np.array([387.,0.,51.837]);pts=[]
 def xf(v):return p+np.array([v[0]*ca-v[2]*sa,v[1],v[0]*sa+v[2]*ca])
 for side in (-1,1):
  for deg in range(720):
   ph=2*math.pi*deg/720
   for z in np.linspace(-25,25,26):pts.append(xf((55+100*math.cos(ph),side*129+100*math.sin(ph),z)))
  for z in (-25,25):
   for rr in np.linspace(0,100,51):
    for deg in range(0,720,4):
     ph=2*math.pi*deg/720;pts.append(xf((55+rr*math.cos(ph),side*129+rr*math.sin(ph),z)))
 return np.asarray(pts)

w=wheel_samples();result={"method":"2 mm target surface grid; 0.5 deg/2 mm wheel grid; values are upper-bound samples","angle_deg":-3}
for name,path in zip(("chassis","ski"),sys.argv[1:]):
 s=surface_samples(path);d,_=cKDTree(s).query(w,k=1,workers=-1)
 result[name+"_sampled_gap_mm"]=round(float(d.min()),2)
 result[name+"_target_samples"]=len(s)
result["ground_analytical_gap_mm"]=18.76
(HERE/"p2108d-mesh-clearance-results.json").write_text(json.dumps(result,indent=2)+"\n")
print(json.dumps(result,indent=2))
