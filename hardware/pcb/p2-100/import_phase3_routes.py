#!/usr/bin/env python3
"""Import recorded Freerouting SES results into fabrication-capable boards.

Only the main board has a valid routing session.  The Mega adapter is a
placement-only NOT-FOR-FAB study until its IDC collision is resolved.
"""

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
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
