#!/usr/bin/env python3
"""Import the recorded Freerouting SES results for both P2-100 boards."""

from pathlib import Path

import pcbnew


HERE = Path(__file__).resolve().parent


def import_one(stem: str) -> None:
    board_path = HERE / f"{stem}.kicad_pcb"
    session_path = HERE / "phase3-build" / f"{stem}.ses"
    board = pcbnew.LoadBoard(str(board_path))
    if not pcbnew.ImportSpecctraSES(board, str(session_path)):
        raise RuntimeError(f"failed to import {session_path}")
    pcbnew.SaveBoard(str(board_path), board)
    print(board_path)


def main() -> int:
    import_one("p2-100")
    import_one("p2-100-mega-adapter")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
