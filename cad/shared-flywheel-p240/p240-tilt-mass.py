#!/usr/bin/env python3
"""Reproducible first-order P2-40 mass/tilt gravity screen.

The point placements for frame/controller/adapters are explicit conservative
screening assumptions, not frozen manufacturing datums. Wheel mass is measured;
D5065 mass is the user-approved 450 g budget per motor.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

G = 9.81
PIVOT_XZ_MM = (387.0, 51.837)
ANGLES_DEG = (-3, 0, 15, 20)

BASE_ITEMS = (
    # name, mass kg, angle-0 CoM X mm, angle-0 CoM Z mm, evidence
    ("two_A1_wheels", 1.508, 180.0, 140.0, "measured 2x754 g; placement screen"),
    ("two_D5065", 0.900, 180.0, 220.0, "approved budget 2x450 g; placement screen"),
    ("Makerbase_ODrive36", 0.300, 350.0, 100.0, "mass/placement estimate near pivot"),
    ("new_P240_frame", 1.300, 245.0, 150.0, "first-CAD mass/CoM budget"),
    ("two_metal_adapters", 0.200, 180.0, 140.0, "mass budget only; geometry open"),
)


def torque(items, angle_deg: float) -> float:
    a = math.radians(angle_deg)
    total = 0.0
    for _name, mass, x_mm, z_mm, _evidence in items:
        dx = (x_mm-PIVOT_XZ_MM[0])/1000
        dz = (z_mm-PIVOT_XZ_MM[1])/1000
        # Active P2-93 convention rotates the moving body by -angle about Y.
        x_lever = dx*math.cos(a)-dz*math.sin(a)
        total += mass*G*x_lever
    return total


def result() -> dict:
    mass = sum(item[1] for item in BASE_ITEMS)
    com_x = sum(item[1]*item[2] for item in BASE_ITEMS)/mass
    com_z = sum(item[1]*item[3] for item in BASE_ITEMS)/mass
    torques = {str(a): torque(BASE_ITEMS, a) for a in ANGLES_DEG}
    sensitivity = {}
    for frame_mass in (0.9, 1.3, 1.7):
        for controller_mass in (0.2, 0.3, 0.4):
            items = tuple(
                (name,
                 frame_mass if name == "new_P240_frame" else
                 controller_mass if name == "Makerbase_ODrive36" else m,
                 x, z, evidence)
                for name, m, x, z, evidence in BASE_ITEMS
            )
            sensitivity[f"frame_{frame_mass:.1f}_controller_{controller_mass:.1f}"] = abs(
                torque(items, 20))
    return {
        "status": "SCREEN_ONLY_NOT_RELEASED",
        "pivot_xz_mm": PIVOT_XZ_MM,
        "items": [dict(name=n, mass_kg=m, com_x_mm=x, com_z_mm=z, evidence=e)
                  for n, m, x, z, e in BASE_ITEMS],
        "total_mass_kg": mass,
        "angle0_com_xz_mm": [com_x, com_z],
        "gravity_torque_Nm_signed": torques,
        "gravity_torque_Nm_abs": {a: abs(v) for a, v in torques.items()},
        "design_screen_1p5_at_20deg_Nm": 1.5*abs(torques["20"]),
        "sensitivity_20deg_Nm_abs": sensitivity,
        "fit0186_tr8_released": False,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    data = result()
    text = json.dumps(data, indent=2, ensure_ascii=False) + "\n"
    if args.output:
        args.output.write_text(text)
    print(text, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
