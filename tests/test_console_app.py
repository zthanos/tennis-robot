"""Tests for the refactored console application layer (tennis_robot.console).

These exercise ConsoleApp orchestration and the HTTP route table with fakes, so
they run without ROS 2, a webcam, or DuckDB. Run: `uv run pytest tests/test_console_app.py`.
"""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile

import pytest
from http import HTTPStatus
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

from tennis_robot.console.app import CommandRejected, ConsoleApp  # noqa: E402
from tennis_robot.console.camera_service import CameraService  # noqa: E402
from tennis_robot.console.config import ConsoleConfig  # noqa: E402
from tennis_robot.console.path_service import PathService  # noqa: E402
from tennis_robot.console.ros_service import NavPreflight  # noqa: E402
from tennis_robot.console.server import (  # noqa: E402
    ControlPanelHandler,
    _accepts_gzip,
    encode_json_response,
)
from tennis_robot.console.survey_service import SurveyService  # noqa: E402
from tennis_robot.console.system_diagnostics_service import SystemDiagnosticsService  # noqa: E402
from tennis_robot.console.sensor_service import SensorService  # noqa: E402


class _Cmd:
    def to_mapping(self):
        return {"mode": "idle"}


class _FakeStore:
    def read(self):
        return _Cmd()

    def read_history(self, n=None):
        return []

    def write(self, mode):
        self.last = mode
        return _Cmd()


class _FakeStatus:
    def read(self):
        return {"updated_at": 0.0}


class _FakeDB:
    def __init__(self):
        self.imported = []

    def read_all(self):
        return {}

    def write_all(self, d):
        self.written = d

    def active_session(self):
        return {"court_id": 1, "vendor_id": 2}

    def surveys(self):
        return []

    def survey_archive(self):
        return []

    def import_survey(self, bounds, court_id=None, vendor_id=None):
        self.imported.append((court_id, vendor_id))

    def obstacle_runs(self, limit=20):
        return []

    def save_obstacle_run(self, obs):
        pass


class _FakeRos:
    def __init__(self):
        self.preflight = NavPreflight(timed_out=False, ready=True, output="Action servers: 1")
        self.send_result = (
            subprocess.CompletedProcess([], 0, stdout="Goal accepted\nstatus: SUCCEEDED"),
            False,
        )
        self.started = self.stopped = False

    def survey_status(self):
        return {"running": False}

    def start_survey(self):
        self.started = True
        return {}

    def stop_survey(self):
        self.stopped = True
        return {}

    def nav_preflight(self):
        return self.preflight

    def nav_send_goal(self, goal_json):
        return self.send_result

    def nav_cancel(self):
        return True


def _make(root: Path, ros: _FakeRos, db: _FakeDB, system_diagnostics=None, sensor_service=None) -> ConsoleApp:
    cfg = ConsoleConfig(root=root)
    cfg.runtime_dir.mkdir(parents=True, exist_ok=True)
    return ConsoleApp(
        config=cfg,
        command_store=_FakeStore(),
        status_store=_FakeStatus(),
        sensor_store=_FakeStore(),
        ros=ros,
        survey=SurveyService(cfg),
        path=PathService(cfg.robot_path_path),
        camera=CameraService(),
        db=db,
        system_diagnostics=system_diagnostics,
        sensor_service=sensor_service,
    )


def _write_boundary(root: Path, status: str = "OK") -> None:
    boundary = {
        "schema": "court_knowledge_model/v2",
        "status": status,
        "surveyed_at": 1.0,
        "fence": {"corners": [
            {"x_m": -8.582, "y_m": -8.549},
            {"x_m": 24.568, "y_m": -8.593},
            {"x_m": 24.591, "y_m": 8.657},
            {"x_m": -8.559, "y_m": 8.701},
        ]},
    }
    (root / "runtime" / "court_boundary.json").write_text(json.dumps(boundary))


def test_nav_test_out_of_bounds():
    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        app = _make(root, _FakeRos(), _FakeDB())
        _write_boundary(root)
        out = app.nav_test(100.0, 100.0, 0.0)
        assert out.kind == "out_of_bounds"
        assert out.payload["out_of_bounds"] is True


def test_nav_test_preflight_states():
    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        ros = _FakeRos()
        app = _make(root, ros, _FakeDB())
        _write_boundary(root)

        ros.preflight = NavPreflight(timed_out=False, ready=False, output="Action servers: 0")
        assert app.nav_test(0.0, 0.0, 0.0).kind == "not_ready"

        ros.preflight = NavPreflight(timed_out=True, ready=False, output="")
        assert app.nav_test(0.0, 0.0, 0.0).kind == "preflight_timeout"


def test_nav_test_send_outcomes():
    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        ros = _FakeRos()
        app = _make(root, ros, _FakeDB())
        _write_boundary(root)

        out = app.nav_test(0.0, 0.0, 1.57)
        assert out.kind == "sent"
        assert out.payload["ok"] is True and out.payload["succeeded"] is True

        ros.send_result = (None, True)
        assert app.nav_test(0.0, 0.0, 0.0).kind == "timeout"

        ros.send_result = (subprocess.CompletedProcess([], 1, stdout="error"), False)
        out = app.nav_test(0.0, 0.0, 0.0)
        assert out.kind == "sent" and out.payload["ok"] is False


def test_nav_test_allowed_without_survey():
    with tempfile.TemporaryDirectory() as td:
        # No boundary file -> bounds unknown -> goal allowed (preflight gates).
        app = _make(Path(td), _FakeRos(), _FakeDB())
        assert app.nav_test(999.0, 999.0, 0.0).kind == "sent"


def test_goal_json_quaternion():
    gj = json.loads(ConsoleApp._goal_json(1.0, 2.0, 0.0))
    assert gj["pose"]["header"]["frame_id"] == "map"
    assert gj["pose"]["pose"]["orientation"]["w"] == 1.0
    assert gj["pose"]["pose"]["orientation"]["z"] == 0.0


def test_build_diagnostics_and_db_import():
    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        db = _FakeDB()
        app = _make(root, _FakeRos(), db)
        _write_boundary(root, status="OK")
        diag = app.build_diagnostics(view="survey")
        for key in ("generated_at", "transport", "command", "robot", "robot_path", "court_boundary",
                    "court_survey_live", "court_survey_launch", "obstacle_runs", "history", "stats"):
            assert key in diag
        # completed survey is imported tagged to the active court
        assert db.imported == [(1, 2)]


def test_collection_diagnostics_excludes_only_survey_bulk_geometry():
    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        app = _make(root, _FakeRos(), _FakeDB())
        app.path.update({"x_m": 1.0, "y_m": 2.0})
        (root / "runtime/court_survey_live.json").write_text(
            json.dumps({
                "updated_at": 1.0,
                "running": False,
                "state": "done",
                "map_points": [{"x_m": 1.0, "y_m": 2.0}],
                "navigation_points": [{"x_m": 3.0, "y_m": 4.0}],
            }),
            encoding="utf-8",
        )
        compact = app.build_diagnostics(view="collection")
        survey = app.build_diagnostics(view="survey")
        assert "robot_path" not in compact
        assert "map_points" not in compact["court_survey_live"]
        assert "navigation_points" not in compact["court_survey_live"]
        assert compact["court_survey_live"]["state"] == "done"
        assert survey["robot_path"]
        assert survey["court_survey_live"]["map_points"]
        assert survey["transport"]["survey_geometry_included"] is True


def test_path_display_sample_preserves_endpoints_and_full_audit():
    points = [{"x_m": float(index), "y_m": 0.0} for index in range(1000)]
    sampled = PathService.display_sample(points, max_points=200)
    assert len(sampled) == 200
    assert sampled[0] == points[0]
    assert sampled[-1] == points[-1]
    assert points == [{"x_m": float(index), "y_m": 0.0} for index in range(1000)]


def test_set_command_drives_survey_launch():
    with tempfile.TemporaryDirectory() as td:
        ros = _FakeRos()
        app = _make(Path(td), ros, _FakeDB())
        app.set_command("map_court")
        app.set_command("idle")
        assert ros.started and ros.stopped


def test_get_routes_map_to_app_methods():
    for name in ControlPanelHandler.GET_JSON_ROUTES.values():
        assert hasattr(ConsoleApp, name), name


class _FakeSystemDiagnostics:
    def read(self):
        return {
            "links": [{"id": "mega", "port": 8083, "path": "/"}],
            "services": [{"id": "console", "port": 8081, "active": True}],
        }


def test_system_diagnostics_route_delegates_to_service(tmp_path):
    app = _make(tmp_path, _FakeRos(), _FakeDB(), _FakeSystemDiagnostics())
    result = app.system_diagnostics()
    assert result["links"][0] == {"id": "mega", "port": 8083, "path": "/"}
    assert result["services"][0]["active"] is True
    assert ControlPanelHandler.GET_JSON_ROUTES["/api/system-diagnostics"] == "system_diagnostics"


def test_system_diagnostics_reports_units_ports_and_no_fixed_host(tmp_path):
    tcp = tmp_path / "tcp"
    tcp.write_text(
        "  sl  local_address rem_address   st\n"
        "   0: 00000000:1F91 00000000:0000 0A\n",  # 8081 in hex
        encoding="ascii",
    )

    def fake_run(command, **_kwargs):
        unit = command[2]
        active = unit == "tennis-robot-console.service"
        stdout = (
            "LoadState=loaded\n"
            f"ActiveState={'active' if active else 'inactive'}\n"
            f"SubState={'running' if active else 'dead'}\n"
            "UnitFileState=enabled\n"
        )
        return subprocess.CompletedProcess(command, 0, stdout=stdout, stderr="")

    result = SystemDiagnosticsService(runner=fake_run, proc_net_paths=(tcp,)).read()
    by_id = {service["id"]: service for service in result["services"]}
    assert by_id["console"]["active"] is True
    assert by_id["console"]["port_listening"] is True
    assert by_id["intake"]["port_listening"] is False
    assert by_id["intake"]["legacy"] is True
    assert by_id["sensors"]["port"] is None
    assert all("host" not in link and "url" not in link for link in result["links"])


def test_listening_port_without_active_unit_is_manual(tmp_path):
    tcp = tmp_path / "tcp"
    tcp.write_text("sl local rem st\n0: 00000000:1F93 00000000:0000 0A\n")
    def fake_run(command, **kwargs):
        return subprocess.CompletedProcess(command, 0, stdout="LoadState=not-found\nActiveState=inactive\n")
    result = SystemDiagnosticsService(runner=fake_run, proc_net_paths=(tcp,)).read()
    mega = next(service for service in result["services"] if service["id"] == "mega")
    assert mega["state"] == "RUNNING (manual)"
    assert mega["installed"] is False


def test_mega_owner_scan_does_not_open_device(tmp_path):
    device = tmp_path / "ttyACM0"
    device.touch()
    process = tmp_path / "proc" / "123"
    (process / "fd").mkdir(parents=True)
    (process / "fd" / "7").symlink_to(device)
    (process / "cmdline").write_bytes(b"python3\0mega_buttons_panel.py\0")
    service = SystemDiagnosticsService(
        runner=lambda command, **kwargs: subprocess.CompletedProcess(command, 1, stdout="", stderr="missing"),
        proc_net_paths=(),
        proc_root=tmp_path / "proc",
        mega_device=device,
    )
    ownership = service.read()["mega_serial"]
    assert ownership["owner_count"] == 1
    assert ownership["state"] == "OWNED"
    assert "mega_buttons_panel.py" in ownership["owners"][0]["command"]
    second_process = tmp_path / "proc" / "456"
    (second_process / "fd").mkdir(parents=True)
    (second_process / "fd" / "8").symlink_to(device)
    (second_process / "cmdline").write_bytes(b"python3\0intake_bench_panel.py\0")
    conflict = service.read()["mega_serial"]
    assert conflict["owner_count"] == 2
    assert conflict["state"] == "CONFLICT"


class _FakeSensorService:
    def __init__(self):
        self.actions = []

    def control(self, action):
        self.actions.append(action)
        return {"ok": True, "action": action}


def test_sensor_service_control_delegates_through_app(tmp_path):
    service = _FakeSensorService()
    app = _make(tmp_path, _FakeRos(), _FakeDB(), sensor_service=service)
    assert app.sensor_service_control("start") == {"ok": True, "action": "start"}
    assert service.actions == ["start"]


def test_sensor_service_allows_only_start_stop():
    calls = []

    def fake_run(command, **kwargs):
        calls.append(command)
        return subprocess.CompletedProcess(command, 0, stdout="", stderr="")

    service = SensorService(runner=fake_run)
    assert service.control("restart")["ok"] is False
    assert calls == []
    assert service.control("start")["ok"] is True
    assert calls == [["systemctl", "--no-ask-password", "start", "tennis-robot-sensors.service"]]


def test_polkit_rule_is_narrowly_scoped():
    rule = (ROOT / "config/polkit/49-tennis-robot-sensors.rules.in").read_text(encoding="utf-8")
    assert 'subject.user == "@USER@"' in rule
    assert 'action.lookup("unit") == "tennis-robot-sensors.service"' in rule
    assert 'action.lookup("verb") == "start"' in rule
    assert 'action.lookup("verb") == "stop"' in rule
    assert "sudo" not in rule


def test_nav_status_mapping():
    by_kind = ControlPanelHandler._NAV_STATUS_BY_KIND
    assert by_kind["out_of_bounds"] == HTTPStatus.BAD_REQUEST
    assert by_kind["preflight_timeout"] == HTTPStatus.SERVICE_UNAVAILABLE
    assert by_kind["not_ready"] == HTTPStatus.SERVICE_UNAVAILABLE
    assert by_kind["timeout"] == HTTPStatus.GATEWAY_TIMEOUT


def test_json_transport_negotiates_gzip_without_changing_data():
    data = {"path": [{"x_m": index / 10, "y_m": index / 20} for index in range(200)]}
    compressed, encoding = encode_json_response(data, "br, gzip;q=1")
    identity, identity_encoding = encode_json_response(data, "gzip;q=0")
    assert encoding == "gzip"
    assert identity_encoding is None
    import gzip

    assert json.loads(gzip.decompress(compressed)) == data
    assert json.loads(identity) == data
    assert len(compressed) < len(identity)
    assert _accepts_gzip("br, gzip") is True
    assert _accepts_gzip("gzip;q=0") is False


# ---------------------------------------------------------------------------
# Machine-ownership interlock: Throwing Mode vs collection/drive commands
# ---------------------------------------------------------------------------

class _FakeThrowing:
    def __init__(self, conflict=None):
        self.conflict = conflict

    def machine_owner_conflict(self):
        return self.conflict


class _CollectorRos(_FakeRos):
    def __init__(self):
        super().__init__()
        self.collector_actions = []

    def collector_control(self, action):
        self.collector_actions.append(action)
        return {"ok": True}


def _make_with_throwing(root: Path, ros, throwing) -> ConsoleApp:
    app = _make(root, ros, _FakeDB())
    app.throwing = throwing
    return app


def test_drive_commands_are_refused_while_throwing_owns_the_machine(tmp_path):
    app = _make_with_throwing(tmp_path, _FakeRos(), _FakeThrowing("Throwing Mode owns the robot"))
    for mode in ("collect_route", "map_court", "move_forward"):
        with pytest.raises(CommandRejected):
            app.set_command(mode)
    # idle is the stop command and must never be blocked by an interlock.
    assert app.set_command("idle") is not None


def test_drive_commands_pass_through_when_the_machine_is_free(tmp_path):
    app = _make_with_throwing(tmp_path, _FakeRos(), _FakeThrowing(None))
    assert app.set_command("collect_route") is not None
    # An app built without a Throwing Mode service keeps the old behaviour.
    assert _make(tmp_path, _FakeRos(), _FakeDB()).set_command("collect_route") is not None


def test_collector_start_is_refused_but_stop_always_reaches_the_robot(tmp_path):
    ros = _CollectorRos()
    app = _make_with_throwing(tmp_path, ros, _FakeThrowing("Throwing Mode owns the robot"))
    assert not app.collector_control("start")["ok"]
    assert ros.collector_actions == []
    assert app.collector_control("stop")["ok"]
    assert ros.collector_actions == ["stop"]
