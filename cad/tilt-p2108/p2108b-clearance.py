#!/usr/bin/env python3
"""Conservative analytical clearances for P2-108b and the P2-105a envelope."""

from __future__ import annotations

import json
import math
from pathlib import Path

P=(387.0,0.0,51.837)
B=(260.0,-180.0,220.0)
N_LOCAL=(0.0,-180.0,110.0)
GAS_B=(260.0,170.0,220.0)
GAS_N_LOCAL=(0.0,170.0,110.0)
ANGLES=(-3,0,15,20)


def add(a,b): return tuple(x+y for x,y in zip(a,b))
def sub(a,b): return tuple(x-y for x,y in zip(a,b))
def mul(a,s): return tuple(x*s for x in a)
def dot(a,b): return sum(x*y for x,y in zip(a,b))
def norm(a): return math.sqrt(dot(a,a))
def unit(a): return mul(a,1/norm(a))


def moving(a,p):
    q=math.radians(a)
    return (P[0]+p[0]*math.cos(q)-p[2]*math.sin(q),p[1],
            P[2]+p[0]*math.sin(q)+p[2]*math.cos(q))


def components(a):
    n=moving(a,N_LOCAL); u=unit(sub(n,B)); normal=(-u[2],0,u[0])
    # Put the FIT0186 inboard at Y-160.  The historical outboard Y-255
    # placement left only 2.3 mm to the frozen arch knee at +20 degrees.
    motor_offset=add(mul(normal,33.17),(0,20,0))
    gas_n=moving(a,GAS_N_LOCAL)
    return {
      "motor": (add(add(B,motor_offset),mul(u,-20)),
                 add(add(B,motor_offset),mul(u,67)),18.5),
      "tr8": (add(B,mul(u,-35)),add(B,mul(u,165)),4.0),
      "nut": (add(n,mul(u,-12)),add(n,mul(u,18)),11.0),
      "kfl08": (add(B,mul(u,-17.5)),add(B,mul(u,-17.5)),24.0),
      "gas_strut": (GAS_B,gas_n,12.0),
    }


def point_segment(p,a,b):
    ab=sub(b,a); den=dot(ab,ab)
    t=0 if den==0 else max(0,min(1,dot(sub(p,a),ab)/den))
    return norm(sub(p,add(a,mul(ab,t))))


def segment_segment(p1,q1,p2,q2):
    # Ericson, Real-Time Collision Detection.
    d1=sub(q1,p1); d2=sub(q2,p2); r=sub(p1,p2)
    a=dot(d1,d1); e=dot(d2,d2); f=dot(d2,r); eps=1e-12
    if a<=eps and e<=eps: return norm(r)
    if a<=eps: s=0; t=max(0,min(1,f/e))
    else:
        c=dot(d1,r)
        if e<=eps: t=0; s=max(0,min(1,-c/a))
        else:
            b=dot(d1,d2); den=a*e-b*b
            s=0 if abs(den)<=eps else max(0,min(1,(b*f-c*e)/den))
            t=(b*s+f)/e
            if t<0: t=0; s=max(0,min(1,-c/a))
            elif t>1: t=1; s=max(0,min(1,(b-c)/a))
    return norm(sub(add(p1,mul(d1,s)),add(p2,mul(d2,t))))


def points_on_segment(a,b,n=160):
    return [add(a,mul(sub(b,a),i/n)) for i in range(n+1)]


def basket_distance(p):
    # Distance to the swept X-sections of the convex P2-105a frustum.
    best=float("inf")
    for i in range(691):
        x=-120+i*0.5
        t=(x+120)/345
        ylim=172+(125-172)*t
        zlo=126+(99.5-126)*t
        zhi=375+(250-375)*t
        y=max(-ylim,min(ylim,p[1])); z=max(zlo,min(zhi,p[2]))
        best=min(best,math.dist(p,(x,y,z)))
    return best


def aabb_distance(p,lo,hi):
    outside=[max(lo[i]-p[i],0,p[i]-hi[i]) for i in range(3)]
    if any(outside): return norm(outside)
    return -min(min(p[i]-lo[i],hi[i]-p[i]) for i in range(3))


def arch_distance(seg):
    a,b,r=seg; best=float("inf")
    # Frozen foot bases; knee is handled separately as a conservative capsule.
    for p in points_on_segment(a,b):
        for side in (-1,1):
            lo=(192,-240 if side<0 else 133,42)
            hi=(271,-133 if side<0 else 240,120)
            best=min(best,aabb_distance(p,lo,hi)-r)
    for side in (-1,1):
        ka=(258,side*221.6,100); kb=(390,side*221.6,245)
        best=min(best,segment_segment(a,b,ka,kb)-r-16.4)
    return best


def wheel_distance(seg):
    a,b,r=seg; best=float("inf")
    for p in points_on_segment(a,b):
        for x in (-65,300):
            for y in (-297,297):
                radial=math.hypot(p[0]-x,p[2]-85)
                dr=max(radial-85,0); dy=max(abs(p[1]-y)-41.5,0)
                d=math.hypot(dr,dy)
                if radial<85 and abs(p[1]-y)<41.5:
                    d=-min(85-radial,41.5-abs(p[1]-y))
                best=min(best,d-r)
    return best


def basket_capsule(seg):
    a,b,r=seg
    return min(basket_distance(p) for p in points_on_segment(a,b))-r


def bounds(rows,names,pad=0):
    lo=[float("inf")]*3; hi=[-float("inf")]*3
    for a in ANGLES:
        cc=rows[a]
        for name in names:
            p,q,r=cc[name]
            for v in (p,q):
                for i in range(3):
                    lo[i]=min(lo[i],v[i]-r-pad); hi[i]=max(hi[i],v[i]+r+pad)
    return {"min_xyz_mm":[round(x,2) for x in lo],
            "max_xyz_mm":[round(x,2) for x in hi],"included_margin_mm":pad}


def main():
    rows={a:components(a) for a in ANGLES}
    clear={}
    for a,cc in rows.items():
        clear[str(a)]={}
        for name,seg in cc.items():
            clear[str(a)][name]={
              "basket_mm": basket_capsule(seg),
              "arch_feet_knees_mm": arch_distance(seg),
              "drive_wheels_mm": wheel_distance(seg),
            }
    data={
      "status":"CONSERVATIVE_ENVELOPE_SCREEN",
      "basis":{
        "basket":"P2-105a user envelope X-120..225, Y172->125, floor126->99.5, roof375->250",
        "wheels":"active measured envelope centres X-65/300,Y+/-297,Z85,D170,width83",
        "arch":"confirmed P2-93g/P2-97b foot bases plus conservative knee capsule",
        "actuator":"Tr8 line moved from historical Y-205 to Y-180; FIT0186 moved from outboard Y-255 to balanced inboard Y-160 before coupon release",
        "gas":"future 24 mm OD keep-out moved from Y205 to Y170 before CAD release",
      },
      "clearance_by_angle":clear,
      "minimums_mm":{
        name:{target:min(clear[str(a)][name][target] for a in ANGLES)
              for target in ("basket_mm","arch_feet_knees_mm","drive_wheels_mm")}
        for name in rows[ANGLES[0]]
      },
      "keep_outs":{
        "actuator_plus_10mm":bounds(rows,("motor","tr8","nut","kfl08"),10),
        "future_gas_strut_plus_10mm":bounds(rows,("gas_strut",),10),
      },
      "method":"capsule envelopes; 0.5 mm basket-X sampling; solid drive-cylinder and conservative arch envelopes",
    }
    path=Path(__file__).with_name("p2108b-clearance-results.json")
    path.write_text(json.dumps(data,indent=2,ensure_ascii=False)+"\n")
    print(json.dumps(data,indent=2,ensure_ascii=False))


if __name__=="__main__": main()
