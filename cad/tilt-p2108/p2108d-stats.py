#!/usr/bin/env python3
"""Mass, local CoM and gravity torque for P2-108d HOLD geometry."""
from __future__ import annotations
import json, math, struct
from pathlib import Path

HERE=Path(__file__).resolve().parent
DENSITY=1.27 # PETG solid-equivalent screening
PIVOT=(387.0,0.0,51.837)
PARTS={
 "deck_upper_L":1,"deck_upper_R":1,"deck_lower_L":1,"deck_lower_R":1,
 "deck_joiner":2,"frame_standoff":4,"cheek_L":1,"cheek_R":1,
 "d5065_dummy":2,"static_wheel_flange":2,"adapter_spider":2,
 "short_dclamp":2,"motor_ballast_cage":0,"actuator_carrier":0,"belt_guard":0,
}

def triangles(path):
    raw=path.read_bytes()
    if len(raw)>=84:
        n=struct.unpack_from("<I",raw,80)[0]
        if 84+n*50==len(raw):
            for i in range(n):
                v=struct.unpack_from("<12fH",raw,84+i*50)
                yield (v[3:6],v[6:9],v[9:12])
            return
    verts=[]
    for line in raw.decode(errors="ignore").splitlines():
        s=line.split()
        if len(s)==4 and s[0]=="vertex":
            verts.append(tuple(map(float,s[1:])))
            if len(verts)==3: yield tuple(verts); verts=[]

def mesh_stats(path):
    lo=[1e99]*3;hi=[-1e99]*3;v6=0.0;cnum=[0.0]*3
    for a,b,c in triangles(path):
        for p in (a,b,c):
            for i,x in enumerate(p):lo[i]=min(lo[i],x);hi[i]=max(hi[i],x)
        t=(a[0]*(b[1]*c[2]-b[2]*c[1])+
           a[1]*(b[2]*c[0]-b[0]*c[2])+
           a[2]*(b[0]*c[1]-b[1]*c[0]))
        v6+=t
        for i in range(3):cnum[i]+=t*(a[i]+b[i]+c[i])/4
    cen=[x/v6 for x in cnum]
    return abs(v6)/6,cen,[hi[i]-lo[i] for i in range(3)]

raw={}
for name in PARTS:
    p=HERE/"stl-p2108d-hold"/f"p2108d_{name}.stl"
    v,c,b=mesh_stats(p);raw[name]=(v,c,b)

items=[]
def add(name,pos,mass=None):
    v,c,b=raw[name];m=mass if mass is not None else v/1000*DENSITY
    items.append((name,m,pos,b,v))

for upper,z,name in [(True,39,"deck_upper_L"),(True,39,"deck_upper_R"),
                     (False,-47,"deck_lower_L"),(False,-47,"deck_lower_R")]:
    side=1 if name.endswith("R") else -1;c=raw[name][1]
    add(name,(c[0]-25,side*c[1],z+c[2]))
for z in (34,-52):
    c=raw["deck_joiner"][1];add("deck_joiner",(c[0]-20,c[1]-12,z+c[2]))
for x in (-15,155):
  for y in (-145,145):
    c=raw["frame_standoff"][1];add("frame_standoff",(x-c[2],y+c[1],-35+c[0]))
for side,name in [(-1,"cheek_L"),(1,"cheek_R")]:
    c=raw[name][1]
    pos=(c[0],side*(175-c[2]),c[1])
    add(name,pos)
for side in (-1,1):
    c=raw["d5065_dummy"][1];add("d5065_dummy",(55+c[0],side*129-c[1],112-c[2]))
    c=raw["static_wheel_flange"][1];add("static_wheel_flange",(55+c[0],side*129+c[1],25+c[2]))
    c=raw["adapter_spider"][1];add("adapter_spider",(55+c[0],side*129-c[1],42.8-c[2]))
    c=raw["short_dclamp"][1];add("short_dclamp",(55+c[0],side*129+c[1],38.2+c[2]))
# Real measured A1 wheels and retained moving hardware allowance.
for side in (-1,1):items.append(("A1_real_wheel",754.0,(55,side*129,0),(200,200,50),None))
items.append(("moving_fasteners_and_G14_allowance",180.0,(45,0,25),(0,0,0),None))

mass=sum(x[1] for x in items)
com=tuple(sum(x[1]*x[2][i] for x in items)/mass for i in range(3))
def torque(a,extra=False):
    total=list(items)
    if extra:
        total += [("future_D5065_ballast",450.0,(55,-129,79.5),(0,0,0),None),
                  ("future_D5065_ballast",450.0,(55,129,79.5),(0,0,0),None)]
    return sum(m*9.80665*(p[0]*math.cos(math.radians(a))-p[2]*math.sin(math.radians(a)))/1e6 for _,m,p,_,_ in total)

rows=[]
for name,m,p,b,v in items:
    rows.append({"part":name,"mass_g":round(m,1),"local_com_mm":[round(x,2) for x in p],
                 "bbox_mm":[round(x,2) for x in b]})
result={
 "status":"HOLD_SOLID_EQUIVALENT_SCREEN",
 "density_g_cm3":DENSITY,
 "moving_mass_g":round(mass,1),
 "moving_com_local_mm":[round(x,2) for x in com],
 "gravity_torque_Nm":{str(a):round(torque(a),3) for a in (-3,0,15,20)},
 "with_2x450g_future_ballast_after_gas_strut_only":{
   "mass_g":round(mass+900,1),
   "gravity_torque_Nm":{str(a):round(torque(a,True),3) for a in (-3,0,15,20)}},
 "parts":rows,
 "note":"Printed masses are conservative solid-volume PETG equivalents; weigh the built moving set before powered test.",
}
(HERE/"p2108d-stats.json").write_text(json.dumps(result,indent=2,ensure_ascii=False)+"\n")
print(json.dumps(result,indent=2,ensure_ascii=False))
