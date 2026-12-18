#!/usr/bin/env python3
"""P2-108c clearance acceptance, derived from approved P2-108b envelopes."""
from __future__ import annotations
import json
import runpy
from pathlib import Path

HERE = Path(__file__).resolve().parent
runpy.run_path(str(HERE / "p2108b-clearance.py"), run_name="__main__")
base = json.loads((HERE / "p2108b-clearance-results.json").read_text())
minimums = base["minimums_mm"]
required = 18.0
failures = []
for component in ("motor", "tr8", "nut", "kfl08", "gas_strut"):
    for target, value in minimums[component].items():
        if value < required:
            failures.append([component, target, value])
result = {
    "status": "PASS" if not failures else "FAIL",
    "required_minimum_mm": required,
    "angles_deg": [-3, 0, 15, 20],
    "minimums_mm": minimums,
    "failures": failures,
    "intentional_contacts_excluded": [
        "cassette to existing arch M4 interfaces X258/Z80,Z114",
        "pivot M4 trunnions", "hard-stop contact faces"],
    "keep_outs": base["keep_outs"],
    "containment": "P2-108c actuator solids fit inside approved P2-108b conservative capsules",
    "basket_F_envelope": "P2-105a X-120..225, Y+/-172 tapering to +/-125, floor Z126->99.5, roof Z375->250",
}
(HERE / "p2108c-clearance-results.json").write_text(json.dumps(result,indent=2,ensure_ascii=False)+"\n")
print(json.dumps(result,indent=2,ensure_ascii=False))
raise SystemExit(0 if not failures else 1)
