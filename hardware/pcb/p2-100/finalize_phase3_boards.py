#!/usr/bin/env python3
"""Apply fabrication metadata that is not represented in the Phase 2 netlist."""

from pathlib import Path

import pcbnew


ROOT = Path(__file__).resolve().parent
DNP_MAIN = {
    "C101", "C102", "C103", "C104", "C105",
    "C106", "C107", "C108", "C109", "C110",
    "F4", "R120", "R121", "R122", "R123",
    # C5116450 could not be confirmed in the JLC feeder library.  The
    # compatible C5182057 is LCSC-stocked but likewise not proven selectable
    # for Economic PCBA, so Rev 1 keeps the protection footprints DNP.
    "D101", "D102", "D103", "D104", "D105", "D106",
    "D107", "D108", "D109", "D110", "D111", "D112",
}


def mm(value: float) -> int:
    return pcbnew.FromMM(value)


def vec(x: float, y: float) -> pcbnew.VECTOR2I:
    return pcbnew.VECTOR2I(mm(x), mm(y))


def add_ground_planes(board: pcbnew.BOARD) -> None:
    """Add reproducible full-board GND pours and explicit stitching vias."""
    # KiCad 9's Python wrapper can invalidate filled-zone SWIG handles when a
    # saved board is finalized twice.  A finalized board has exactly these two
    # zones already, so leave it untouched on repeat runs.
    if board.GetAreaCount() >= 2:
        return
    gnd = board.FindNet("GND")
    if gnd is None:
        raise SystemExit("GND net not present")

    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        zone = pcbnew.ZONE(board)
        zone.SetLayer(layer)
        zone.SetNet(gnd)
        zone.SetLocalClearance(mm(0.20))
        zone.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
        outline = zone.Outline().NewOutline()
        for point in (vec(0.50, 0.50), vec(79.50, 0.50),
                      vec(79.50, 119.50), vec(0.50, 119.50)):
            zone.Outline().Append(point, outline)
        board.Add(zone)

    candidates = (
        (4.0, 14.0), (4.0, 31.0), (4.0, 48.0), (4.0, 65.0),
        (4.0, 82.0), (4.0, 99.0), (4.0, 108.0),
        (18.0, 108.0), (38.0, 108.0), (58.0, 108.0),
    )
    # Also remove coordinates tried by earlier Phase-3b iterations so the
    # script remains idempotent when run on an already-finalized board.
    cleanup = candidates + ((18.0, 12.0), (38.0, 12.0), (58.0, 12.0),
                            (76.0, 25.0), (76.0, 57.0), (76.0, 91.0))
    candidate_iu = {(mm(x), mm(y)) for x, y in cleanup}
    for track in list(board.GetTracks()):
        if (isinstance(track, pcbnew.PCB_VIA) and track.GetNetname() == "GND"
                and (track.GetPosition().x, track.GetPosition().y) in candidate_iu):
            board.Remove(track)
    for x, y in candidates:
        via = pcbnew.PCB_VIA(board)
        via.SetPosition(vec(x, y))
        via.SetWidth(mm(0.70))
        via.SetDrill(mm(0.35))
        via.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        via.SetNet(gnd)
        board.Add(via)

    # Freerouting may insert a via exactly at a plated through-hole.  It is
    # electrically redundant and KiCad correctly reports it as co-located.
    pth_positions = {
        (pad.GetPosition().x, pad.GetPosition().y)
        for footprint in board.GetFootprints()
        for pad in footprint.Pads()
        if pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH
    }
    for track in list(board.GetTracks()):
        if isinstance(track, pcbnew.PCB_VIA) and (
                track.GetPosition().x, track.GetPosition().y) in pth_positions:
            board.Remove(track)

    pcbnew.ZONE_FILLER(board).Fill(board.Zones())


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
    add_ground_planes(board)
    pcbnew.SaveBoard(str(path), board)
    print(f"Marked {len(seen)} Phase 3 footprints DNP in {path.name}")

    # The official Mega outline and both ICSP cut-outs are genuine board
    # edges.  JLCPCB's 2-layer standard process supports 0.20-mm copper/hole
    # clearance; record that explicit constraint instead of the KiCad
    # template's conservative 0.50/0.25-mm defaults.
    adapter_path = ROOT / "p2-100-mega-adapter.kicad_pcb"
    adapter = pcbnew.LoadBoard(str(adapter_path))
    settings = adapter.GetDesignSettings()
    settings.m_CopperEdgeClearance = mm(0.20)
    settings.m_HoleClearance = mm(0.20)
    settings.m_HoleToHoleMin = mm(0.20)
    pcbnew.SaveBoard(str(adapter_path), adapter)
    print(f"Applied 0.20-mm fab clearances to {adapter_path.name}")


if __name__ == "__main__":
    main()
