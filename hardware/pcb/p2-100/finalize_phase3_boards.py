#!/usr/bin/env python3
"""Apply fabrication metadata that is not represented in the Phase 2 netlist."""

from pathlib import Path

import pcbnew


ROOT = Path(__file__).resolve().parent
DNP_MAIN = {
    "C101", "C102", "C103", "C104", "C105",
    "C106", "C107", "C108", "C109", "C110",
    "F4", "R120", "R121", "R122", "R123",
}


def main() -> None:
    path = ROOT / "p2-100.kicad_pcb"
    board = pcbnew.LoadBoard(str(path))
    seen = set()
    for footprint in board.GetFootprints():
        reference = footprint.GetReference()
        if reference in DNP_MAIN:
            footprint.SetDNP(True)
            footprint.SetExcludedFromPosFiles(True)
            seen.add(reference)
    missing = DNP_MAIN - seen
    if missing:
        raise SystemExit(f"DNP references not present: {sorted(missing)}")
    pcbnew.SaveBoard(str(path), board)
    print(f"Marked {len(seen)} Phase 3 footprints DNP in {path.name}")


if __name__ == "__main__":
    main()
