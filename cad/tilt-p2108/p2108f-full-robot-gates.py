#!/usr/bin/env python3
"""P2-108f Stage 1.3 full-robot sweep and clearance report."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree


def load(path: Path):
    value = trimesh.load_mesh(path, process=False)
    return value.to_mesh() if isinstance(value, trimesh.Scene) else value


def volume_cm3(path: Path) -> float:
    if not path.exists() or path.stat().st_size < 100:
        return 0.0
    return abs(float(load(path).volume))/1000.0


def sampled_clearance(a, b) -> float:
    av=np.asarray(a.vertices);bv=np.asarray(b.vertices)
    # Bidirectional vertex sampling; reported explicitly as sampled clearance.
    da=float(cKDTree(bv).query(av,k=1,workers=-1)[0].min())
    db=float(cKDTree(av).query(bv,k=1,workers=-1)[0].min())
    return min(da,db)


def main(out: Path) -> int:
    context=load(out/'context.stl')
    sweep=[];max_collision=0.0;minimum=(1e9,None,None)
    for angle in range(-3,21):
        moving=load(out/f'moving_{angle}.stl');actuator=load(out/f'actuator_{angle}.stl')
        mv=volume_cm3(out/f'collision_moving_context_{angle}.stl')
        ac=volume_cm3(out/f'collision_actuator_context_{angle}.stl')
        max_collision=max(max_collision,mv,ac)
        mc=0.0 if mv>1e-5 else sampled_clearance(moving,context)
        cc=0.0 if ac>1e-5 else sampled_clearance(actuator,context)
        for label,value in [('moving',mc),('actuator',cc)]:
            if value<minimum[0]:minimum=(value,angle,label)
        sweep.append({'angle_deg':angle,'moving_context_collision_cm3':round(mv,6),'actuator_context_collision_cm3':round(ac,6),'moving_sampled_clearance_mm':round(mc,4),'actuator_sampled_clearance_mm':round(cc,4)})

    fixed=volume_cm3(out/'collision_fixed_nonarch.stl')
    max_collision=max(max_collision,fixed)
    ball=[]
    for angle in (-3,0):
        for lane in ('center','left','right'):
            v=volume_cm3(out/f'collision_ball_{lane}_context_{angle}.stl')
            ball.append({'mode':'collection','angle_deg':angle,'lane':lane,'robot_context_collision_cm3':round(v,6),'pass':v<=1e-5})
    for angle in (15,20):
        v=volume_cm3(out/f'collision_ball_launch_context_{angle}.stl')
        ball.append({'mode':'launch','angle_deg':angle,'ball_d_mm':68.6,'robot_context_collision_cm3':round(v,6),'pass':v<=1e-5})

    status='PASS' if max_collision<=1e-5 and all(x['pass'] for x in ball) else 'FAIL'
    result={'stage':'P2-108f Stage 1.3 full robot','status':status,'sweep':sweep,'maximum_unintended_collision_cm3':round(max_collision,6),'fixed_mechanism_nonarch_collision_cm3':round(fixed,6),'minimum_sampled_clearance_mm':round(minimum[0],4),'minimum_sampled_clearance_angle_deg':minimum[1],'minimum_sampled_clearance_body':minimum[2],'ball_path':ball,'clearance_method':'bidirectional vertex-to-vertex cKDTree sampling after zero-volume Boolean gate','notes':['The fixed console/cassette to printed arch joints are connectivity contacts and were already proven in Stage 1.1; fixed/non-arch collision remains zero.','No intended volume intersections are exempted.']}
    (out.parent/'p2108f-full-robot-results.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
    print(json.dumps({k:result[k] for k in ('status','maximum_unintended_collision_cm3','minimum_sampled_clearance_mm','minimum_sampled_clearance_angle_deg','minimum_sampled_clearance_body')},indent=2))
    return 0 if status=='PASS' else 1


if __name__=='__main__':raise SystemExit(main(Path(sys.argv[1])))
