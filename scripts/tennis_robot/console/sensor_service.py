"""Narrow systemd boundary for the manually started physical sensors unit."""

from __future__ import annotations

import subprocess
from typing import Callable


class SensorService:
    UNIT = "tennis-robot-sensors.service"
    ACTIONS = {"start", "stop"}

    def __init__(self, *, runner: Callable[..., subprocess.CompletedProcess] = subprocess.run) -> None:
        self._runner = runner

    def control(self, action: str) -> dict:
        if action not in self.ACTIONS:
            return {"ok": False, "unit": self.UNIT, "message": "action must be start or stop"}
        try:
            result = self._runner(
                ["systemctl", "--no-ask-password", action, self.UNIT],
                capture_output=True,
                text=True,
                timeout=20.0,
                check=False,
            )
        except (OSError, subprocess.SubprocessError) as exc:
            return {"ok": False, "unit": self.UNIT, "action": action, "message": str(exc)}
        output = (result.stderr or result.stdout or "").strip()
        return {
            "ok": result.returncode == 0,
            "unit": self.UNIT,
            "action": action,
            "message": output or ("started" if action == "start" else "stopped"),
        }
