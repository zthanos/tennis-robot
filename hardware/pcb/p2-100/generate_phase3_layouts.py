#!/usr/bin/env python3
"""Generate the P2-100 Phase-3 placed/routed-input KiCad boards.

The Phase-2 schematics intentionally have no footprint assignments.  This
script is the reproducible bridge from their exported KiCad XML netlists to
the two Phase-3 layouts.  It does not contact a fab or place an order.

Run with the system KiCad 9 Python bindings::

    python3 hardware/pcb/p2-100/generate_phase3_layouts.py

Routing is performed as a separate, recorded Freerouting/SES step so that the
generated placement remains inspectable before copper is imported.
"""

from __future__ import annotations

import argparse
import subprocess
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path

import pcbnew


HERE = Path(__file__).resolve().parent
KICAD_FP = Path("/usr/share/kicad/footprints")
MEGA_TEMPLATE = Path("/usr/share/kicad/template/Arduino_Mega/Arduino_Mega.kicad_pcb")


def mm(value: float) -> int:
    return pcbnew.FromMM(value)


def vec(x: float, y: float) -> pcbnew.VECTOR2I:
    return pcbnew.VECTOR2I(mm(x), mm(y))


def load_fp(lib: str, name: str) -> pcbnew.FOOTPRINT:
    fp = pcbnew.FootprintLoad(str(KICAD_FP / f"{lib}.pretty"), name)
    if fp is None:
        raise RuntimeError(f"cannot load {lib}:{name}")
    return fp


def set_reference_value(fp: pcbnew.FOOTPRINT, ref: str, value: str) -> None:
    fp.SetReference(ref)
    fp.SetValue(value)
    fp.Reference().SetVisible(True)
    fp.Reference().SetLayer(pcbnew.F_SilkS)
    fp.Reference().SetTextSize(vec(0.9, 0.9))
    fp.Reference().SetTextThickness(mm(0.15))
    fp.Value().SetVisible(False)


def place(fp: pcbnew.FOOTPRINT, x: float, y: float, angle: float = 0.0) -> None:
    fp.SetPosition(vec(x, y))
    fp.SetOrientationDegrees(angle)


def add_line(board: pcbnew.BOARD, x1: float, y1: float, x2: float, y2: float,
             layer: int, width: float = 0.2) -> None:
    line = pcbnew.PCB_SHAPE(board)
    line.SetShape(pcbnew.SHAPE_T_SEGMENT)
    line.SetStart(vec(x1, y1))
    line.SetEnd(vec(x2, y2))
    line.SetLayer(layer)
    line.SetWidth(mm(width))
    board.Add(line)


def add_text(board: pcbnew.BOARD, text: str, x: float, y: float,
             size: float = 1.2, angle: float = 0.0,
             layer: int = pcbnew.F_SilkS) -> None:
    size = max(size, 0.8)
    item = pcbnew.PCB_TEXT(board)
    item.SetText(text)
    item.SetPosition(vec(x, y))
    item.SetLayer(layer)
    item.SetTextSize(vec(size, size))
    item.SetTextThickness(mm(max(0.15, size * 0.14)))
    item.SetTextAngleDegrees(angle)
    board.Add(item)


def add_rect_outline(board: pcbnew.BOARD, width: float, height: float) -> None:
    add_line(board, 0, 0, width, 0, pcbnew.Edge_Cuts, 0.1)
    add_line(board, width, 0, width, height, pcbnew.Edge_Cuts, 0.1)
    add_line(board, width, height, 0, height, pcbnew.Edge_Cuts, 0.1)
    add_line(board, 0, height, 0, 0, pcbnew.Edge_Cuts, 0.1)


def add_mounting_hole(board: pcbnew.BOARD, ref: str, x: float, y: float,
                      diameter: float = 3.2) -> None:
    fp = load_fp("MountingHole", "MountingHole_3.2mm_M3")
    set_reference_value(fp, ref, "M3")
    fp.Reference().SetVisible(False)
    place(fp, x, y)
    board.Add(fp)


def make_pa_side_entry(ref: str, value: str, pins: int) -> pcbnew.FOOTPRINT:
    """JST PA SxxB-PASK-2 compatible 2.00-mm THT land pattern.

    The pin row is the footprint origin.  The body is on +Y and the mating
    direction is -Y.  Rotation therefore points the cable exit outwards.
    """
    fp = pcbnew.FOOTPRINT(None)
    fp.SetReference(ref)
    fp.SetValue(value)
    fp.SetAttributes(pcbnew.FP_THROUGH_HOLE)

    for index in range(pins):
        pad = pcbnew.PAD(fp)
        pad.SetNumber(str(index + 1))
        pad.SetPosition(vec(index * 2.0, 0))
        # JST drawing ePA-F, side-entry PCB layout: finished signal holes
        # dia 0.7..0.8 mm on an exact 2.00-mm pitch.  A 1.6-mm land leaves a
        # robust 0.4-mm annulus with the 0.8-mm finished drill.
        pad.SetSize(vec(1.6, 1.6))
        pad.SetDrillSize(vec(0.8, 0.8))
        pad.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
        pad.SetShape(pcbnew.PAD_SHAPE_RECT if index == 0 else pcbnew.PAD_SHAPE_CIRCLE)
        pad.SetLayerSet(pcbnew.PAD.PTHMask())
        fp.Add(pad)

    # The moulded locating pegs are not electrical pins.  The official
    # mounting-surface view locates dia-1.1 +0.1/0 holes 2.0 mm before pin 1
    # and 1.5 mm after the last pin, both 2.1 mm behind the signal row.
    for index, x in enumerate((-2.0, 2.0 * (pins - 1) + 1.5), start=1):
        peg = pcbnew.PAD(fp)
        peg.SetNumber("")
        peg.SetPosition(vec(x, 2.1))
        peg.SetSize(vec(1.2, 1.2))
        peg.SetDrillSize(vec(1.2, 1.2))
        peg.SetAttribute(pcbnew.PAD_ATTRIB_NPTH)
        peg.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
        peg.SetLayerSet(pcbnew.PAD.UnplatedHoleMask())
        fp.Add(peg)

    body_x1, body_x2 = -2.0, 2.0 * (pins - 1) + 2.0
    for x1, y1, x2, y2 in (
        (body_x1, -1.4, body_x2, -1.4),
        (body_x2, -1.4, body_x2, 6.7),
        (body_x2, 6.7, body_x1, 6.7),
        (body_x1, 6.7, body_x1, -1.4),
    ):
        line = pcbnew.PCB_SHAPE(fp)
        line.SetShape(pcbnew.SHAPE_T_SEGMENT)
        line.SetStart(vec(x1, y1))
        line.SetEnd(vec(x2, y2))
        line.SetLayer(pcbnew.F_Fab)
        line.SetWidth(mm(0.2))
        fp.Add(line)

    # Pin-1 triangle, visible after rotation.
    for x1, y1, x2, y2 in ((-1.6, -1.2, -0.8, -2.1),
                           (-0.8, -2.1, 0.0, -1.2),
                           (0.0, -1.2, -1.6, -1.2)):
        line = pcbnew.PCB_SHAPE(fp)
        line.SetShape(pcbnew.SHAPE_T_SEGMENT)
        line.SetStart(vec(x1, y1))
        line.SetEnd(vec(x2, y2))
        line.SetLayer(pcbnew.F_SilkS)
        line.SetWidth(mm(0.2))
        fp.Add(line)

    fp.Reference().SetPosition(vec((pins - 1), 3.0))
    fp.Reference().SetLayer(pcbnew.F_SilkS)
    fp.Reference().SetTextSize(vec(0.9, 0.9))
    fp.Reference().SetTextThickness(mm(0.15))
    fp.Value().SetVisible(False)
    return fp


def make_sot353_esd(ref: str, value: str) -> pcbnew.FOOTPRINT:
    fp = load_fp("Package_TO_SOT_SMD", "SOT-353_SC-70-5")
    set_reference_value(fp, ref, value)
    # PESD5V0L4UG-N: physical pin 2 is common GND.  The schematic symbol
    # numbers its common node 5, so remap footprint pad numbers explicitly.
    logical_by_physical = {"1": "1", "2": "5", "3": "2", "4": "3", "5": "4"}
    for pad in fp.Pads():
        pad.SetNumber(logical_by_physical[pad.GetNumber()])
    return fp


def make_net_table(board: pcbnew.BOARD, net_names: set[str]) -> dict[str, pcbnew.NETINFO_ITEM]:
    result: dict[str, pcbnew.NETINFO_ITEM] = {}
    for name in sorted(net_names):
        net = pcbnew.NETINFO_ITEM(board, name)
        board.Add(net)
        result[name] = net
    return result


def parse_xml_netlist(path: Path) -> tuple[dict[str, str], dict[tuple[str, str], str]]:
    root = ET.parse(path).getroot()
    values = {item.attrib["ref"]: item.findtext("value", "")
              for item in root.find("components") or []}
    pad_nets: dict[tuple[str, str], str] = {}
    for net in root.find("nets") or []:
        name = net.attrib["name"].removeprefix("/")
        for node in net:
            pad_nets[(node.attrib["ref"], node.attrib["pin"])] = name
    return values, pad_nets


def assign_fp_nets(fp: pcbnew.FOOTPRINT, ref: str,
                   pad_nets: dict[tuple[str, str], str],
                   nets: dict[str, pcbnew.NETINFO_ITEM]) -> None:
    for pad in fp.Pads():
        name = pad_nets.get((ref, pad.GetNumber()))
        if name is not None:
            pad.SetNet(nets[name])


def export_xml(schematic: Path, output: Path) -> None:
    subprocess.run(
        ["kicad-cli", "sch", "export", "netlist", "--format", "kicadxml",
         "-o", str(output), str(schematic)],
        check=False,
    )
    if not output.exists():
        raise RuntimeError(f"failed to export {schematic}")


def build_main() -> Path:
    xml = HERE / "phase3-build" / "p2-100.xml"
    xml.parent.mkdir(parents=True, exist_ok=True)
    export_xml(HERE / "p2-100.kicad_sch", xml)
    values, pad_nets = parse_xml_netlist(xml)

    # Phase-3 board-level use of the formerly reserved conductors.
    for pin in range(36, 51):
        pad_nets[("J1", str(pin))] = f"A{pin - 36}_RSV"

    board = pcbnew.BOARD()
    board.SetCopperLayerCount(2)
    board.GetDesignSettings().SetBoardThickness(mm(1.6))
    add_rect_outline(board, 80.0, 120.0)
    for ref, x, y in (("H1", 2.5, 2.5), ("H2", 77.5, 2.5),
                      ("H3", 2.5, 117.5), ("H4", 77.5, 117.5)):
        add_mounting_hole(board, ref, x, y)

    net_names = set(pad_nets.values())
    nets = make_net_table(board, net_names)

    placements: dict[str, tuple[float, float, float]] = {
        # Encoder bank, cable exits to -Y.
        "J5": (20, 4, 0), "J6": (32, 4, 0), "J7": (46, 4, 0),
        "J8": (62, 4, 0), "J31": (72, 101, 0),
        # Sensor bank, cable exits to +Y.
        "J11": (22, 116, 180), "J12": (48, 116, 180),
        "J13": (74, 116, 180),
        # Active motor/expansion bank, cable exits to +X.
        "J21": (76, 12, 270), "J22": (76, 40, 270),
        "J23": (76, 70, 270), "J30": (18, 101, 0),
        # User and explicit DNP reserves; side entry faces a tray opening.
        "J2": (52, 101, 0), "J24": (25, 92, 0), "J40": (24, 65, 0),
    }

    # Ribbon header occupies the -X strip and ejects/serves from that side.
    idc = load_fp("Connector_IDC", "IDC-Header_2x25-1MP_P2.54mm_Latch_Horizontal")
    set_reference_value(idc, "J1", values["J1"])
    place(idc, 18.0, 82.0, 180)
    assign_fp_nets(idc, "J1", pad_nets, nets)
    board.Add(idc)

    connector_pins = {
        "J2": 8, "J5": 4, "J6": 5, "J7": 6, "J8": 7,
        "J11": 9, "J12": 10, "J13": 11, "J21": 12, "J22": 13,
        "J23": 14, "J24": 16, "J30": 15, "J31": 3, "J40": 10,
    }
    for ref, pins in connector_pins.items():
        fp = make_pa_side_entry(ref, values[ref], pins)
        place(fp, *placements[ref])
        assign_fp_nets(fp, ref, pad_nets, nets)
        board.Add(fp)

    jp = load_fp("Connector_PinHeader_2.54mm", "PinHeader_1x03_P2.54mm_Vertical")
    set_reference_value(jp, "JP1", values["JP1"])
    place(jp, 65, 65, 270)
    assign_fp_nets(jp, "JP1", pad_nets, nets)
    board.Add(jp)

    # PCBA parts: every SMD footprint is on F.Cu.  Remote BTS pull-downs are
    # intentionally absent because their fail-safe location is driver-side.
    remote = {f"R{i}" for i in range(2, 10)}
    refs = [ref for ref in values if ref not in connector_pins and ref not in
            {"J1", "JP1"} and not ref.startswith("TP") and ref not in remote]
    smd_grid = []
    for row in range(7):
        for col in range(8):
            smd_grid.append((25.0 + col * 5.2, 16.0 + row * 7.0))

    refs_without_bulk = [ref for ref in refs if ref != "C2"]
    if len(refs_without_bulk) > len(smd_grid):
        raise RuntimeError(f"SMD grid has {len(smd_grid)} slots for {len(refs_without_bulk)} parts")
    part_positions = {"C2": (50.0, 65.0)}
    part_positions.update(dict(zip(refs_without_bulk, smd_grid)))
    for ref in refs:
        x, y = part_positions[ref]
        value = values[ref]
        if ref == "C2":
            fp = load_fp("Capacitor_SMD", "CP_Elec_6.3x7.7")
        elif ref.startswith("C"):
            fp = load_fp("Capacitor_SMD", "C_0805_2012Metric")
        elif ref == "D10":
            fp = load_fp("LED_SMD", "LED_0805_2012Metric")
        elif ref.startswith("D"):
            fp = make_sot353_esd(ref, value)
        elif ref.startswith("F"):
            fp = load_fp("Fuse", "Fuse_1206_3216Metric")
        elif ref.startswith("R"):
            fp = load_fp("Resistor_SMD", "R_0805_2012Metric")
        else:
            raise RuntimeError(f"no SMD footprint rule for {ref}")
        set_reference_value(fp, ref, value)
        place(fp, x, y, 0 if int(ref.lstrip("CDFR") or "0") % 2 else 90)
        assign_fp_nets(fp, ref, pad_nets, nets)
        board.Add(fp)

    # One low-profile plated probe point per schematic signal, plus 15 analog
    # reserve points that are carried by ribbon positions 36..50.
    tp_positions = []
    for row in range(5):
        for col in range(11):
            tp_positions.append((23.0 + col * 4.1, 74.0 + row * 3.6))
    tp_refs = sorted((ref for ref in values if ref.startswith("TP")),
                     key=lambda s: int(s[2:]))
    for index, ref in enumerate(tp_refs):
        fp = load_fp("TestPoint", "TestPoint_THTPad_D1.5mm_Drill0.7mm")
        set_reference_value(fp, ref, values[ref])
        fp.Reference().SetVisible(False)
        place(fp, *tp_positions[index])
        assign_fp_nets(fp, ref, pad_nets, nets)
        board.Add(fp)
    for analog in range(15):
        ref = f"TPA{analog}"
        fp = load_fp("TestPoint", "TestPoint_THTPad_D1.5mm_Drill0.7mm")
        set_reference_value(fp, ref, f"A{analog}_RSV")
        fp.Reference().SetVisible(False)
        place(fp, *tp_positions[len(tp_refs) + analog])
        fp.Pads()[0].SetNet(nets[f"A{analog}_RSV"])
        board.Add(fp)

    # Large service labels and explicit pin-1 cues.
    add_text(board, "P2-100 MAIN REV P3", 21.0, 53, 1.15, 90)
    for label, x in (("LF J5", 25), ("LR J6", 39), ("RF J7", 53), ("RR J8", 70)):
        add_text(board, label, x, 8.0, 0.75)
    for label, x in (("IMU J11", 14), ("AS5600 J12", 39), ("IR J13", 62)):
        add_text(board, label, x, 112.0, 0.72)
    for label, y in (("BTS1 J21", 18), ("BTS2 J22", 50), ("BTS3 J23", 85)):
        add_text(board, label, 72.0, y, 0.72, 90)
    for label, x, y in (("FLYWHEEL J30", 32, 104), ("USER J2", 59, 104),
                        ("EXT5V J31", 74, 104), ("BTS4 DNP J24", 40, 95),
                        ("LIMIT DNP J40", 33, 68)):
        add_text(board, label, x, y, 0.68)
    add_text(board, "J1 P1", 20.5, 20, 0.8, 90)

    # References are in fabrication/assembly exports; the service silkscreen
    # uses destination labels above to avoid cramped, ambiguous reference text.
    for fp in board.GetFootprints():
        fp.Reference().SetVisible(False)

    output = HERE / "p2-100.kicad_pcb"
    pcbnew.SaveBoard(str(output), board)
    pcbnew.ExportSpecctraDSN(board, str(HERE / "phase3-build" / "p2-100.dsn"))
    return output


def build_adapter() -> Path:
    board = pcbnew.LoadBoard(str(MEGA_TEMPLATE))
    # Preserve the official Mega outline, header locations, mounting holes and
    # useful documentation-layer geometry.  The template has no routed copper.
    for track in list(board.GetTracks()):
        board.Remove(track)

    # Normalize template origin to make fabrication coordinates compact.
    delta = vec(-110.0, -46.0)
    board.Move(delta)
    board.SetCopperLayerCount(2)
    board.GetDesignSettings().SetBoardThickness(mm(1.6))
    board.GetDesignSettings().m_CopperEdgeClearance = mm(0.30)

    refs = {fp.GetReference(): fp for fp in board.GetFootprints()}
    # Keep every mechanical feature from the official Mega template.  The
    # Phase-3b vertical IDC fits the low corridor between the lower shield
    # headers and the central ICSP opening, so no mounting hole is sacrificed.
    rename = {"J1": "J106", "J2": "J102", "J3": "J107", "J4": "J101",
              "J5": "J108", "J6": "J103", "J7": "J104"}
    for old, new in rename.items():
        refs[old].SetReference(new)
        refs[old].SetValue({
            "J101": "MEGA_D0_D7", "J102": "MEGA_D8_D13_AUX",
            "J103": "MEGA_D14_D21", "J104": "MEGA_D22_D53_5V_GND",
            "J106": "MEGA_POWER", "J107": "MEGA_A0_A7",
            "J108": "MEGA_A8_A15",
        }[new])
        refs[old].Reference().SetVisible(True)

    # All header pads receive a unique reserved net first.  Active ribbon pins
    # are then tied to the exact Mega pad below.
    net_names = {"GND", "MEGA_5V"}
    for number in range(54):
        net_names.add(f"D{number}")
    for number in range(16):
        net_names.add(f"A{number}_RSV")
    nets = make_net_table(board, net_names)

    # Clear template net assignments, then assign by the official template's
    # existing pad ordering.
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            if pad.GetNumber():
                pad.SetNetCode(0)

    by_ref = {fp.GetReference(): fp for fp in board.GetFootprints()}
    for idx, d in enumerate(range(7, -1, -1), start=1):
        by_ref["J101"].FindPadByNumber(str(idx)).SetNet(nets[f"D{d}"])
    # J102: SCL21, SDA20, AREF, GND, D13..D8.
    for pad_num, name in {1: "D21", 2: "D20", 4: "GND", 5: "D13", 6: "D12",
                          7: "D11", 8: "D10", 9: "D9", 10: "D8"}.items():
        by_ref["J102"].FindPadByNumber(str(pad_num)).SetNet(nets[name])
    for idx, d in enumerate(range(14, 22), start=1):
        by_ref["J103"].FindPadByNumber(str(idx)).SetNet(nets[f"D{d}"])
    # 2x18 has GND/GND, D52/D53...D22/D23, 5V/5V.
    j104_map = {1: "GND", 2: "GND", 35: "MEGA_5V", 36: "MEGA_5V"}
    for row, even in enumerate(range(52, 21, -2), start=1):
        j104_map[2 * row + 1] = f"D{even}"
        j104_map[2 * row + 2] = f"D{even + 1}"
    for pad_num, name in j104_map.items():
        by_ref["J104"].FindPadByNumber(str(pad_num)).SetNet(nets[name])
    for pad_num, name in {5: "MEGA_5V", 6: "GND", 7: "GND"}.items():
        by_ref["J106"].FindPadByNumber(str(pad_num)).SetNet(nets[name])
    for idx in range(8):
        by_ref["J107"].FindPadByNumber(str(idx + 1)).SetNet(nets[f"A{idx}_RSV"])
        by_ref["J108"].FindPadByNumber(str(idx + 1)).SetNet(nets[f"A{idx + 8}_RSV"])

    idc_pin_to_net = {
        1: "D32", 2: "D33", 3: "D2", 4: "D22", 5: "D3", 6: "D23",
        7: "D19", 8: "D25", 9: "D18", 10: "D24", 11: "D5", 12: "D6",
        13: "D30", 14: "D9", 15: "D10", 16: "D20", 17: "D21",
        18: "MEGA_5V", 19: "D34", 20: "GND", 21: "D31", 22: "D44",
        23: "D45", 24: "D40", 25: "D36", 26: "D37", 27: "D14",
        28: "D15", 29: "D7", 30: "D8", 31: "D26", 32: "D27",
        33: "D46", 34: "D11", 35: "D42",
        **{pin: f"A{pin - 36}_RSV" for pin in range(36, 51)},
    }
    idc = load_fp("Connector_IDC", "IDC-Header_2x25_P2.54mm_Vertical")
    set_reference_value(idc, "J1", "MAIN_RIBBON_2x25")
    # Across the long Mega axis, above the central ICSP cut-out and below the
    # A0..A15/POWER headers.  Phase-3b deliberately uses the low 9.1-mm
    # shrouded box header without ejectors: the 17.4-mm ejector version breaks
    # the conservative 52-mm tray stack.  The mating socket has strain relief;
    # a tray clip/tie provides the separate mechanical retention.
    place(idc, 10.0, 37.0, 90)
    for pad in idc.Pads():
        if pad.GetNumber().isdigit():
            pad.SetNet(nets[idc_pin_to_net[int(pad.GetNumber())]])
    board.Add(idc)

    # A15 remains available locally as an explicit reserved probe pad.
    tp = load_fp("TestPoint", "TestPoint_THTPad_D1.5mm_Drill0.7mm")
    set_reference_value(tp, "TPA15", "A15_RSV_LOCAL")
    place(tp, 75.0, 23.0)
    tp.Pads()[0].SetNet(nets["A15_RSV"])
    board.Add(tp)

    # Mechanical keep-outs around both Mega R3 ICSP headers.  The exact
    # component positions are represented as routed-board cutouts so adapter
    # copper/FR4 cannot collide with the 2x3 headers below.
    # Coordinates are referenced to the official Mega outline/template.
    for cx, cy, sx, sy in ((10.0, 8.5, 9.0, 5.5),
                           (54.897, 26.06, 6.08, 8.62)):
        for x1, y1, x2, y2 in (
            (cx - sx / 2, cy - sy / 2, cx + sx / 2, cy - sy / 2),
            (cx + sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2),
            (cx + sx / 2, cy + sy / 2, cx - sx / 2, cy + sy / 2),
            (cx - sx / 2, cy + sy / 2, cx - sx / 2, cy - sy / 2),
        ):
            add_line(board, x1, y1, x2, y2, pcbnew.Edge_Cuts, 0.1)
        add_text(board, "ICSP CLEAR", cx, cy, 0.8, layer=pcbnew.Dwgs_User)

    # Convert dense template/connector body graphics to fabrication artwork;
    # service markings below remain the uncluttered front silkscreen.
    for fp in board.GetFootprints():
        fp.Reference().SetVisible(False)
        fp.SetFPID(pcbnew.LIB_ID())
        for graphic in fp.GraphicalItems():
            if graphic.GetLayer() == pcbnew.F_SilkS:
                graphic.SetLayer(pcbnew.F_Fab)
    add_text(board, "P2-100 MEGA ADAPTER P3B", 47, 23.0, 1.1)
    add_text(board, "J1 PIN 1 / KEY", 70, 43.5, 0.8)
    add_text(board, "A15 LOCAL", 75, 20.5, 0.8)
    add_text(board, "USB-B  <-  -X", 16, 45, 0.85)

    output = HERE / "p2-100-mega-adapter.kicad_pcb"
    pcbnew.SaveBoard(str(output), board)
    pcbnew.ExportSpecctraDSN(board, str(HERE / "phase3-build" / "p2-100-mega-adapter.dsn"))
    return output


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--main-only", action="store_true")
    parser.add_argument("--adapter-only", action="store_true")
    args = parser.parse_args()
    if not args.adapter_only:
        print(build_main())
    if not args.main_only:
        print(build_adapter())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
