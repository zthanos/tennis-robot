#!/usr/bin/env python3
"""Generate the JLC BOM/CPL and the Phase 3 procurement snapshots.

Prices and stock are an engineering snapshot dated 2026-12-13.  They are not
an order and must be refreshed at the final fabrication gate.
"""

from __future__ import annotations

import csv
from pathlib import Path


ROOT = Path(__file__).resolve().parent

PARTS = [
    # comment, designators, footprint, LCSC, MPN, class, stock, price USD
    ("220uF 25V", "C2", "CP_Elec_6.3x7.7", "C4747974", "RST220UF25V019", "Extended", 87810, 0.0338),
    ("100nF 50V X7R", "C3,C4,C5,C6,C7,C8,C9,C10,C11,C12", "C_0805_2012Metric", "C49678", "CC0805KRX7R9BB104", "Basic", 9415140, 0.0206),
    ("Green LED", "D10", "LED_0805_2012Metric", "C2297", "KT-0805G", "Basic", 2763300, 0.0166),
    ("Quad 5V ESD array", "D101,D102,D103,D104,D105,D106,D107,D108,D109,D110,D111,D112", "SOT-353_SC-70-5", "C5116450", "PESD5V0L4UG", "Extended", 0, 0.0700),
    ("PTC 0.25A hold 30V", "F1", "Fuse_1206_3216Metric", "C70070", "nSMD025-30V", "Extended", 107320, 0.0750),
    ("PTC 0.20A hold 30V", "F2,F3", "Fuse_1206_3216Metric", "C220145", "FSMD020-1206-R", "Extended", 19030, 0.0692),
    ("470R 1%", "R1", "R_0805_2012Metric", "C17710", "0805W8F4700T5E", "Basic/verify", 2500000, 0.0052),
    ("68R 1%", "R101,R102,R103,R104,R105,R106,R107,R108", "R_0805_2012Metric", "C17802", "0805W8F680JT5E", "Extended", 126200, 0.0032),
    ("220R 1%", "R109,R110", "R_0805_2012Metric", "C17557", "0805W8F2200T5E", "Basic/verify", 524800, 0.0055),
    ("0R", "R111,R112", "R_0805_2012Metric", "C17477", "0805W8F0000T5E", "Basic/verify", 5400000, 0.0045),
    ("2.2k 1%", "R130", "R_0805_2012Metric", "C17520", "0805W8F2201T5E", "Basic/verify", 3100000, 0.0055),
]

DNP = [
    ("1nF DNP", "C101,C102,C103,C104,C105,C106,C107,C108,C109,C110", "C_0805_2012Metric", "", "DNP"),
    ("PTC 0.10A DNP", "F4", "Fuse_1206_3216Metric", "C220143", "DNP"),
    ("I2C pull-up DNP", "R120,R121", "R_0805_2012Metric", "", "DNP"),
    ("BTS3 limit links DNP", "R122,R123", "R_0805_2012Metric", "C17477", "DNP"),
]


def qty(designators: str) -> int:
    return len(designators.split(","))


def write_jlc_bom() -> None:
    with (ROOT / "p2-100-jlc-bom.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
        for comment, refs, footprint, lcsc, *_ in PARTS:
            writer.writerow([comment, refs, footprint, lcsc])


def write_cpl() -> None:
    source = ROOT / "p2-100-jlc-cpl-raw.csv"
    target = ROOT / "p2-100-jlc-cpl.csv"
    with source.open(newline="") as input_stream, target.open("w", newline="") as output_stream:
        reader = csv.DictReader(input_stream)
        writer = csv.writer(output_stream)
        writer.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for row in reader:
            writer.writerow([
                row["Ref"], f'{float(row["PosX"]):.4f}mm',
                f'{float(row["PosY"]):.4f}mm', "Top", f'{float(row["Rot"]):.2f}',
            ])


def write_smd_snapshot() -> None:
    with (ROOT / "p2-100-smd-bom-snapshot.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow([
            "Populate", "Value", "Designators", "Qty/board", "Qty 2 boards + spares",
            "Qty 5 boards + spares", "Footprint", "MPN", "LCSC", "JLC class snapshot",
            "LCSC stock snapshot", "Unit USD snapshot", "Extended USD/board",
        ])
        for comment, refs, footprint, lcsc, mpn, part_class, stock, price in PARTS:
            count = qty(refs)
            writer.writerow([
                "YES", comment, refs, count, count * 2 + max(2, count // 5),
                count * 5 + max(3, count // 4), footprint, mpn, lcsc, part_class,
                stock if stock else "UNVERIFIED — HOLD", f"{price:.4f}", f"{count * price:.4f}",
            ])
        for comment, refs, footprint, lcsc, status in DNP:
            writer.writerow(["NO", comment, refs, 0, 0, 0, footprint, "", lcsc, status, "", "", ""])


def write_harness_snapshot() -> None:
    headers = [(n, f"S{n:02d}B-PASK-2", f"PAP-{n:02d}V-S") for n in range(3, 16)]
    with (ROOT / "p2-100-tht-harness-bom-snapshot.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["Populate", "Item", "MPN", "Qty", "Spare", "Supplier code/search key", "Unit EUR ex VAT snapshot", "Note"])
        for _, header, housing in headers:
            writer.writerow(["YES", "JST PA side-entry PCB header", header, 1, 1, header, "refresh", "THT user solder; footprint must be checked against JST drawing"])
            writer.writerow(["YES", "JST PA cable housing", housing, 1, 1, housing, "refresh", "Harness side"])
        writer.writerow(["YES", "JST PA pre-crimp lead 203.2mm", "APAPA22K203", 50, 5, "DigiKey 455-3356-ND", "0.2672", "50-break price; cut gives 100 terminated pigtails"])
        writer.writerow(["HOLD", "IDC 2x25 R/A eject-latch header", "71978-150LF", 2, 1, "Amphenol 71978-150LF", "no stock", "Active but no authorized distributor stock; adapter collision"])
        writer.writerow(["YES after adapter decision", "IDC ribbon receptacle", "61205023021", 2, 1, "DigiKey 732-5449-ND", "1.5100", "50-way, 28AWG, strain relief; 554 stock snapshot"])
        writer.writerow(["YES after adapter decision", "50-way ribbon, per foot", "3365/50 300", 1, 1, "DigiKey 3M 3365/50 300", "2.5800", "50 conductors, 1.27mm pitch; cut after physical routing"])


def main() -> None:
    write_jlc_bom()
    write_cpl()
    write_smd_snapshot()
    write_harness_snapshot()


if __name__ == "__main__":
    main()
