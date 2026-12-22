#!/usr/bin/env python3
"""Reproducible print-release review for every P2-108e HOLD mesh."""
from __future__ import annotations
import json, subprocess
from pathlib import Path

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent.parent
MESH_DIR=HERE/"stl-p2108e-hold"
CHECK=ROOT/"cad/check-stl-printability.sh"

def check_mesh(path: Path) -> dict:
    r=subprocess.run(["bash",str(CHECK),str(path),"1"],capture_output=True,text=True,timeout=600)
    output=(r.stdout+"\n"+r.stderr).strip().splitlines()
    diagnostics=[line for line in output if
                 "FAIL" in line or "error:" in line or
                 line.startswith(("STL_","SLICE_"))]
    return {"part":path.stem,"result":"PASS" if r.returncode==0 else "FAIL",
            "returncode":r.returncode,"diagnostics":diagnostics[:12]}

def main() -> int:
    meshes=sorted(MESH_DIR.glob("p2108e_*.stl"))
    # The common gate scripts use shared scratch names.  Run serially so the
    # release record is deterministic and cannot hide diagnostics in a race.
    parts=[check_mesh(mesh) for mesh in meshes]
    pair=json.loads((HERE/"p2108e-pair-results.json").read_text())
    conn=json.loads((HERE/"p2108e-connectivity-results.json").read_text())
    inventory=json.loads((HERE/"p2108e-hold-gates.json").read_text())
    print_pass=all(p["result"]=="PASS" for p in parts)
    cad_pass=all(x["status"]=="PASS" for x in (pair,conn,inventory))
    blockers=[]
    if not print_pass: blockers.append("one_or_more_common_printability_gates_failed")
    blockers.append("assembled_structural_proof_load_not_performed")
    blockers.append("P2_40_rotating_adapter_material_balance_runout_overspeed_not_released")
    result={
      "status":"HOLD",
      "release_authorized":False,
      "cad_collision_connectivity_inventory_pass":cad_pass,
      "common_printability_all_parts_pass":print_pass,
      "mesh_count":len(parts),
      "pass_count":sum(p["result"]=="PASS" for p in parts),
      "fail_count":sum(p["result"]=="FAIL" for p in parts),
      "parts":parts,"blockers":blockers,
      "locked_wheel_interface":{"hub_socket_d_mm":40.4,"hole_d_mm":6.8,
        "pcd_mm":62.4,"pcd_uncertainty_mm":0.3,"bolt":"M6x22"},
    }
    (HERE/"p2108e-release-review.json").write_text(json.dumps(result,indent=2,ensure_ascii=False)+"\n")
    print(json.dumps(result,indent=2,ensure_ascii=False))
    return 0 # review completed; HOLD is a valid fail-closed outcome

if __name__=="__main__": raise SystemExit(main())
