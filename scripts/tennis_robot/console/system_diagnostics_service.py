"""Read-only host service/port diagnostics for the operator console.

This boundary deliberately knows about systemd and Linux listen sockets so the
HTTP controller and :class:`ConsoleApp` do not.  It never starts/stops a unit
and never opens a serial device.
"""

from __future__ import annotations

import subprocess
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable


@dataclass(frozen=True)
class MonitoredService:
    id: str
    label: str
    unit: str
    port: int | None
    legacy: bool = False


MONITORED_SERVICES = (
    MonitoredService("console", "Central console", "tennis-robot-console.service", 8081),
    MonitoredService("intake", "Intake bench panel", "tennis-robot-intake-bench.service", 8082, True),
    MonitoredService("mega", "Mega buttons panel", "tennis-robot-mega-buttons.service", 8083),
    MonitoredService("sensors", "Physical sensors", "tennis-robot-sensors.service", None),
)

DIAGNOSTIC_LINKS = (
    {"id": "mega", "label": "Mega buttons panel", "port": 8083, "path": "/"},
    {"id": "intake", "label": "Intake bench panel (legacy)", "port": 8082, "path": "/"},
    {"id": "sensors", "label": "Live sensors", "same_origin": True, "view": "sensors"},
)


class SystemDiagnosticsService:
    """Report configured units and listening TCP ports without mutating them."""

    def __init__(
        self,
        *,
        runner: Callable[..., subprocess.CompletedProcess] = subprocess.run,
        proc_net_paths: tuple[Path, ...] = (Path("/proc/net/tcp"), Path("/proc/net/tcp6")),
        proc_root: Path = Path("/proc"),
        mega_device: Path = Path("/dev/ttyACM0"),
    ) -> None:
        self._runner = runner
        self._proc_net_paths = proc_net_paths
        self._proc_root = proc_root
        self._mega_device = mega_device

    def read(self) -> dict:
        listening_ports = self._listening_ports()
        return {
            "generated_at": time.time(),
            "links": [dict(link) for link in DIAGNOSTIC_LINKS],
            "services": [self._service_status(service, listening_ports) for service in MONITORED_SERVICES],
            "mega_serial": self._serial_ownership(),
        }

    def _service_status(self, service: MonitoredService, listening_ports: set[int]) -> dict:
        fields = {
            "LoadState": "unknown",
            "ActiveState": "unknown",
            "SubState": "unknown",
            "UnitFileState": "unknown",
        }
        error = None
        try:
            result = self._runner(
                [
                    "systemctl", "show", service.unit,
                    "--property=LoadState,ActiveState,SubState,UnitFileState",
                    "--no-pager",
                ],
                capture_output=True,
                text=True,
                timeout=2.0,
                check=False,
            )
            for line in (result.stdout or "").splitlines():
                key, separator, value = line.partition("=")
                if separator and key in fields:
                    fields[key] = value or "unknown"
            if result.returncode != 0:
                error = (result.stderr or "systemctl failed").strip()
        except (OSError, subprocess.SubprocessError) as exc:
            error = str(exc)

        loaded = fields["LoadState"] == "loaded"
        active = fields["ActiveState"] == "active"
        listening = service.port in listening_ports if service.port is not None else None
        state = (
            "RUNNING (manual)" if listening and not active
            else "NOT INSTALLED" if not loaded
            else "RUNNING" if active and (service.port is None or listening)
            else "PORT CLOSED" if active
            else "STOPPED"
        )
        return {
            "id": service.id,
            "label": service.label,
            "unit": service.unit,
            "port": service.port,
            "installed": loaded,
            "active": active,
            "state": state,
            "load_state": fields["LoadState"],
            "active_state": fields["ActiveState"],
            "sub_state": fields["SubState"],
            "unit_file_state": fields["UnitFileState"],
            "port_listening": listening,
            "legacy": service.legacy,
            "error": error,
        }

    def _serial_ownership(self) -> dict:
        """Inspect owners without opening or configuring the Mega serial port."""

        if not self._mega_device.exists():
            return {
                "device": str(self._mega_device),
                "present": False,
                "owner_count": 0,
                "owners": [],
                "state": "NOT CONNECTED",
            }
        try:
            device = self._mega_device.resolve()
        except OSError:
            device = self._mega_device
        owners = []
        for process_dir in self._proc_root.iterdir():
            if not process_dir.name.isdigit():
                continue
            try:
                holds_device = any(
                    fd.resolve() == device for fd in (process_dir / "fd").iterdir()
                )
            except OSError:
                continue
            if not holds_device:
                continue
            try:
                command = (process_dir / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
            except OSError:
                command = ""
            owners.append({"pid": int(process_dir.name), "command": command})
        owners.sort(key=lambda owner: owner["pid"])
        count = len(owners)
        return {
            "device": str(self._mega_device),
            "present": True,
            "owner_count": count,
            "owners": owners,
            "state": "CONFLICT" if count > 1 else "OWNED" if count == 1 else "FREE",
        }

    def _listening_ports(self) -> set[int]:
        ports: set[int] = set()
        for path in self._proc_net_paths:
            try:
                lines = path.read_text(encoding="ascii").splitlines()[1:]
            except OSError:
                continue
            for line in lines:
                columns = line.split()
                if len(columns) < 4 or columns[3] != "0A":
                    continue
                _, separator, port_hex = columns[1].rpartition(":")
                if not separator:
                    continue
                try:
                    ports.add(int(port_hex, 16))
                except ValueError:
                    continue
        return ports
