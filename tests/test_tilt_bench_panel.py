"""The tilt panel against the real sketch, compiled for the PC on a pty."""
from __future__ import annotations

import importlib.util
import os
import pty
import re
import shutil
import subprocess
import sys
import threading
import time
import tty
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SKETCH = ROOT / "arduino/tilt/01_tilt_bench_mega/01_tilt_bench_mega.ino"
SIM = ROOT / "tests/support/tilt_bench_sim"
SPEC = importlib.util.spec_from_file_location("tilt_bench_panel", ROOT / "scripts/tilt_bench_panel.py")
assert SPEC and SPEC.loader
panel = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = panel
SPEC.loader.exec_module(panel)


@pytest.fixture(scope="session")
def simulator(tmp_path_factory):
    if not shutil.which("g++"):
        pytest.skip("needs g++")
    pytest.importorskip("serial")
    binary = tmp_path_factory.mktemp("sim") / "sim"
    subprocess.run(["g++", "-std=c++17", f"-I{SIM}", f'-DSKETCH="{SKETCH}"',
                    "-o", str(binary), str(SIM / "sim.cpp")], check=True)
    return binary


@pytest.fixture
def rig(simulator):
    """Panel <-> pty <-> sketch. `model('!jam 1')` drives the motor model."""
    master, slave = pty.openpty()
    tty.setraw(slave)
    process = subprocess.Popen([str(simulator)], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    write_lock = threading.Lock()

    def to_sketch() -> None:
        while True:
            try:
                data = os.read(master, 1024)
            except OSError:
                return
            with write_lock:
                process.stdin.write(data)
                process.stdin.flush()

    def to_panel() -> None:
        while data := os.read(process.stdout.fileno(), 1024):
            try:
                os.write(master, data)
            except OSError:
                return

    controller = panel.TiltBenchController(os.ttyname(slave))
    controller.start()
    time.sleep(0.05)
    for target in (to_sketch, to_panel):
        threading.Thread(target=target, daemon=True).start()

    def model(line: str) -> None:
        with write_lock:
            process.stdin.write((line + "\n").encode())
            process.stdin.flush()
        time.sleep(0.05)

    controller.model = model
    yield controller
    controller.close()
    process.kill()
    process.wait()
    os.close(master)
    os.close(slave)


def wait(controller, condition, timeout=6.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        snap = controller.snapshot()
        if condition(snap):
            return snap
        time.sleep(0.02)
    raise AssertionError(controller.snapshot())


def do(controller, name, **query):
    controller.action(name, {key: [str(value)] for key, value in query.items()})


def idle(controller):
    return wait(controller, lambda s: not s["busy"])


def ready(controller, mm=128):
    wait(controller, lambda s: s["firmware_ok"] and s["state"] == "DISARMED")
    do(controller, "distance", mm=mm)
    do(controller, "arm")
    wait(controller, lambda s: s["state"] == "ARMED")


def commission(controller, mm=128, toward="toward"):
    ready(controller, mm)
    do(controller, "test", sign="p", pwm=60)
    idle(controller)
    do(controller, "direction", dir=toward)


def test_geometry_matches_the_cad_table():
    for angle, expected in ((-3, 145.0), (0, 139.7), (8, 126.4), (15, 116.4), (20, 110.4)):
        assert panel.pin_distance(angle) == pytest.approx(expected, abs=0.1)
        assert panel.angle_for_distance(panel.pin_distance(angle)) == pytest.approx(angle, abs=0.01)


def test_pins_match_the_board_map():
    source = SKETCH.read_text(encoding="utf-8")
    for name, pin in {"TILT_RPWM_PIN": "44", "TILT_LPWM_PIN": "45", "TILT_EN_PIN": "40",
                      "TILT_ENC_A_PIN": "A10", "TILT_ENC_B_PIN": "A11", "ESTOP_PIN": "33"}.items():
        assert re.search(rf"\b{name} = {pin};", source)
    largest = round(max(panel.STEPS_MM) / panel.MM_PER_COUNT)
    assert largest <= int(re.search(r"MAX_JOG_COUNTS = (\d+)", source).group(1))
    assert max(panel.PWMS) <= int(re.search(r"MAX_PWM = (\d+)", source).group(1))


@pytest.mark.parametrize("flip", [0, 1])
@pytest.mark.parametrize("toward,sign", [("toward", -1), ("away", 1)])
def test_position_follows_every_wiring_combination(rig, flip, toward, sign):
    rig.model(f"!flip {flip}")
    commission(rig, toward=toward)
    start = rig.snapshot()["distance_mm"]
    assert start == pytest.approx(128 + sign, abs=0.3)
    do(rig, "jog", dir="toward", mm=0.5, pwm=60)
    assert idle(rig)["distance_mm"] == pytest.approx(start - 0.5, abs=0.3)
    do(rig, "jog", dir="away", mm=1.0, pwm=60)
    assert idle(rig)["distance_mm"] == pytest.approx(start + 0.5, abs=0.5)


def test_refuses_until_measured_armed_and_direction_known(rig):
    wait(rig, lambda s: s["state"] == "DISARMED")
    with pytest.raises(panel.Refused):
        do(rig, "test", sign="p", pwm=60)
    for bad in ("nan", 90, 150):
        with pytest.raises(panel.Refused):
            do(rig, "distance", mm=bad)
    do(rig, "distance", mm=128)
    with pytest.raises(panel.Refused):
        do(rig, "test", sign="p", pwm=60)
    do(rig, "arm")
    wait(rig, lambda s: s["state"] == "ARMED")
    with pytest.raises(panel.Refused):
        do(rig, "jog", dir="toward", mm=0.5, pwm=60)
    with pytest.raises(panel.Refused):
        do(rig, "test", sign="p", pwm=200)


def test_travel_limits_and_step_unlock(rig):
    commission(rig, mm=113.5)
    for _ in range(12):
        try:
            do(rig, "jog", dir="toward", mm=1.0, pwm=90)
        except panel.Refused:
            break
        idle(rig)
    else:
        raise AssertionError("no limit")
    assert rig.snapshot()["distance_mm"] >= 109.5
    with pytest.raises(panel.Refused):
        do(rig, "jog", dir="away", mm=2.0, pwm=60)
    rig.bench.high_mm = 143.0
    do(rig, "jog", dir="away", mm=2.0, pwm=90)
    assert idle(rig)["last_jog"]["reason"] == "DONE"


def test_jam_locks_and_only_allows_backing_out(rig):
    commission(rig)
    do(rig, "jog", dir="toward", mm=1.0, pwm=60)
    time.sleep(0.6)
    rig.model("!jam 1")
    snap = wait(rig, lambda s: s["fault"] == "STALL" and not s["busy"])
    assert snap["pwm"] == 0 and snap["blocked_toward"] is True
    rig.model("!jam 0")
    with pytest.raises(panel.Refused):
        do(rig, "arm")
    do(rig, "ack")
    wait(rig, lambda s: s["state"] == "DISARMED")
    do(rig, "arm")
    wait(rig, lambda s: s["state"] == "ARMED")
    with pytest.raises(panel.Refused):
        do(rig, "jog", dir="toward", mm=0.5, pwm=60)
    do(rig, "jog", dir="away", mm=1.0, pwm=60)
    assert idle(rig)["blocked_toward"] is None


def test_never_started_motor_faults_without_blocking_a_direction(rig):
    ready(rig)
    rig.model("!jam 1")
    do(rig, "test", sign="p", pwm=45)
    snap = wait(rig, lambda s: s["fault"] == "STALL" and not s["busy"])
    assert rig.bench.blocked_sign is None and snap["last_jog"]["moved_mm"] == 0


def test_stop_estop_and_closed_page_all_stop_the_motor(rig):
    commission(rig)
    do(rig, "jog", dir="toward", mm=1.0, pwm=45)
    time.sleep(0.3)
    do(rig, "stop")
    assert idle(rig)["last_jog"]["reason"] == "STOP"

    do(rig, "jog", dir="toward", mm=1.0, pwm=45)
    time.sleep(0.3)
    rig.model("!estop 1")
    snap = wait(rig, lambda s: s["state"] == "ESTOPPED")
    assert snap["pwm"] == 0 and snap["estop_open"]
    rig.model("!estop 0")
    wait(rig, lambda s: s["state"] == "DISARMED")

    do(rig, "arm")
    wait(rig, lambda s: s["state"] == "ARMED")
    time.sleep(1.8)  # nobody polls: the page was closed
    assert rig.bench.fault == "HOST_TIMEOUT" and rig.bench.state == 3


def test_swapped_encoder_after_setup_locks(rig):
    commission(rig)
    rig.model("!flip 1")
    do(rig, "jog", dir="away", mm=0.5, pwm=60)
    assert idle(rig)["fault"] == "ENCODER_DIRECTION"
    do(rig, "ack")
    assert rig.snapshot()["measured"] is False


def test_other_firmware_is_refused():
    bench = panel.TiltBench(lambda line: None)
    bench.handle_line("READY,DRIVE_TEST_MEGA,1")
    bench.handle_line("T,1,1,0,0,0")
    bench.set_distance(128)
    with pytest.raises(panel.Refused):
        bench.test_jog(1, 60)


def test_missed_ready_line_is_recovered(rig):
    wait(rig, lambda s: s["firmware_ok"])
    rig.bench.firmware_ok = False
    wait(rig, lambda s: s["firmware_ok"])


def test_nothing_is_sent_while_the_mega_boots():
    class Port:
        def __init__(self):
            self.sent = []

        def write(self, data):
            self.sent.append(data)

        def flush(self):
            pass

        def readline(self):
            return b"READY,TILT_BENCH_MEGA,1,DISARMED\r\n"

    controller = panel.TiltBenchController("unused")
    port = controller._serial = Port()
    with pytest.raises(RuntimeError):
        controller._write("PING")
    assert port.sent == []
    controller._read_line(port)
    controller._write("PING")
    assert port.sent == [b"PING\n"]
