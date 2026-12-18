#!/usr/bin/env python3
"""P2-108b no-purchase Tr8 range and light-dummy gravity screen."""

from __future__ import annotations

import json
import math
from pathlib import Path

PIVOT = (387.0, 51.837)
FIXED = (260.0, 220.0)
CURRENT_N = (30.0, 110.0)
BENCH_N = (0.0, 110.0)
ANGLES = (-3, 0, 10, 15, 20)
TR8_LENGTH = 200.0
REAR_ALLOWANCE = 35.0
NUT_RUNOUT = 18.0
MAX_CENTRE_DISTANCE = TR8_LENGTH - REAR_ALLOWANCE - NUT_RUNOUT
DUMMY_MASS = 1.90
DUMMY_COM = (212.2, 157.35)
G = 9.81


def moving_point(angle: float, local: tuple[float, float]) -> tuple[float, float]:
    a = math.radians(angle)
    return (PIVOT[0] + local[0] * math.cos(a) - local[1] * math.sin(a),
            PIVOT[1] + local[0] * math.sin(a) + local[1] * math.cos(a))


def geometry(angle: float, local: tuple[float, float]) -> dict[str, float]:
    x, z = moving_point(angle, local)
    dx, dz = x-FIXED[0], z-FIXED[1]
    length = math.hypot(dx, dz)
    bx, bz = FIXED[0]-PIVOT[0], FIXED[1]-PIVOT[1]
    nx, nz = x-PIVOT[0], z-PIVOT[1]
    arm = abs(bx*nz-bz*nx)/length
    return {"centre_distance_mm": length, "lever_arm_mm": arm,
            "moving_anchor_x_mm": x, "moving_anchor_z_mm": z}


def torque(angle: float, mass: float = DUMMY_MASS,
           com: tuple[float, float] = DUMMY_COM) -> float:
    a = math.radians(angle)
    dx, dz = (com[0]-PIVOT[0])/1000, (com[1]-PIVOT[1])/1000
    return abs(mass*G*(dx*math.cos(a)-dz*math.sin(a)))


def first_angle_within(local: tuple[float, float]) -> float | None:
    candidates = [i/100 for i in range(-300, 2001)
                  if geometry(i/100, local)["centre_distance_mm"] <= MAX_CENTRE_DISTANCE]
    return min(candidates) if candidates else None


def result() -> dict:
    worst_tolerance = max(
        torque(a, 1.95, (DUMMY_COM[0]+sx, DUMMY_COM[1]+sz))
        for a in ANGLES for sx in (-5, 5) for sz in (-5, 5)
    )
    return {
        "status": "COUPON_STAGE_ONLY",
        "tr8": {
            "length_mm": TR8_LENGTH,
            "rear_allowance_mm": REAR_ALLOWANCE,
            "nut_runout_mm": NUT_RUNOUT,
            "max_centre_distance_mm": MAX_CENTRE_DISTANCE,
            "current_anchor_local_xz_mm": CURRENT_N,
            "current_geometry": {str(a): geometry(a, CURRENT_N) for a in ANGLES},
            "current_first_angle_within_deg": first_angle_within(CURRENT_N),
            "bench_anchor_local_xz_mm": BENCH_N,
            "bench_geometry": {str(a): geometry(a, BENCH_N) for a in ANGLES},
            "bench_first_angle_within_deg": first_angle_within(BENCH_N),
            "bench_range_confirmed_deg": [-3, 20],
        },
        "dummy": {
            "target_mass_kg": DUMMY_MASS,
            "mass_tolerance_kg": 0.05,
            "target_com_xz_mm": DUMMY_COM,
            "com_tolerance_mm": 5,
            "gravity_torque_Nm": {str(a): torque(a) for a in ANGLES},
            "worst_with_mass_and_com_tolerance_Nm": worst_tolerance,
            "historical_stop_bound_Nm": 8.0,
            "minimum_margin_to_historical_bound": 8.0/worst_tolerance,
        },
        "stop": {
            "design_moment_Nm": 12.405,
            "contact_radius_mm": 90,
            "tangential_force_N": 12.405/0.09,
        },
    }


def main() -> int:
    data = result()
    output = Path(__file__).with_name("p2108b-results.json")
    output.write_text(json.dumps(data, indent=2, ensure_ascii=False)+"\n")
    print(json.dumps(data, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

