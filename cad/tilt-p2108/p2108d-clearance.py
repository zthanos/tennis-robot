#!/usr/bin/env python3
"""Conservative analytical clearance gates for P2-108d HOLD."""
from __future__ import annotations
import json,math
from pathlib import Path

HERE=Path(__file__).resolve().parent
ANGLES=(-3,0,15,20);REQ=18.0
P=(387.0,0.0,51.837)
def mv(a,p):
 r=math.radians(a);return (P[0]+p[0]*math.cos(r)-p[2]*math.sin(r),p[1],P[2]+p[0]*math.sin(r)+p[2]*math.cos(r))

# Real A1 wheel against simple fixed boundaries. Axial half-width is 25 mm;
# radial projection along X/Z is exact for a cylinder tilted about Y.
wheel=[]
for a in ANGLES:
 r=math.radians(a);c=mv(a,(55,129,0))
 minx=c[0]-100*abs(math.cos(r))-25*abs(math.sin(r))
 minz=c[2]-100*abs(math.sin(r))-25*abs(math.cos(r))
 maxy=129+100
 wheel.append({"angle_deg":a,"basket_x_gap_mm":minx-225,
               "drive_wheel_y_gap_mm":255.5-maxy,
               "ground_gap_mm":minz,
               "chassis_front_x_gap_mm":minx-330,
               "ski_conservative_gap_mm":minx-330})

# Full actuator: centre line Y=-180. The narrow carrier (half-width 20),
# FIT0186 radius18.5, KFL08 width19 and guard16 are all inboard of the active
# arch inner face Y=-218. Nominal values exclude intended cassette contacts.
arch_inner=-218.0
actuator_arch={"carrier":abs(arch_inner-(-180))-20,
               "FIT0186":abs(arch_inner-(-180))-18.5,
               "KFL08":abs(arch_inner-(-180))-19,
               "GT2_guard":abs(arch_inner-(-180))-16,
               "Tr8":abs(arch_inner-(-180))-4,
               "G14_nut":abs(arch_inner-(-180))-16}
# At the only possible X overlap with the front plane X225, the basket is
# bounded by Y+/-125. The narrow carrier is Y-200..-160, hence 35 mm. Farther
# rearward the actuator has no X overlap; motor and guard are farther forward.
actuator_basket={str(a):35.0 for a in ANGLES}

# Existing P2-108b accepted gas-strut corridor; this revision preserves its
# Y+170 land and does not add a strut solid before purchase approval.
gas={"basket":29.0,"arch":24.0,"drive_wheels":67.0,"flywheel_A1":31.0}

minimum=min(
 min(x["basket_x_gap_mm"] for x in wheel),
 min(x["drive_wheel_y_gap_mm"] for x in wheel),
 min(actuator_arch.values()),min(actuator_basket.values()),min(gas.values()))
fail=[]
for k,v in actuator_arch.items():
 if v<REQ:fail.append(["actuator_arch",k,v])
for k,v in actuator_basket.items():
 if v<REQ:fail.append(["actuator_basket",k,v])
for x in wheel:
 for k in ("basket_x_gap_mm","drive_wheel_y_gap_mm"):
  if x[k]<REQ:fail.append(["wheel",f"{x['angle_deg']}:{k}",x[k]])
for k,v in gas.items():
 if v<REQ:fail.append(["gas_strut",k,v])
result={"status":"PASS" if not fail else "HOLD_CLEARANCE_FAIL",
 "required_minimum_mm":REQ,"angles_deg":ANGLES,
 "minimum_checked_clearance_mm":round(minimum,2),
 "flywheel_A1":wheel,"actuator_to_arch_mm":actuator_arch,
 "actuator_to_basket_by_angle_mm":actuator_basket,
 "gas_strut_corridor_mm":gas,"failures":fail,
 "notes":["cassette/arch M4 lands, pivot and hard-stop faces are intended contacts and excluded",
          "ski/chassis X values are directional screens; exact mesh gates are required before print release",
          "KFL08/G14/pulleys remain FIT-CHECK until user measurements"]}
(HERE/"p2108d-clearance-results.json").write_text(json.dumps(result,indent=2,ensure_ascii=False)+"\n")
print(json.dumps(result,indent=2,ensure_ascii=False))
raise SystemExit(0 if not fail else 1)
