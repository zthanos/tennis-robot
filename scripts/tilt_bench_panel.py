#!/usr/bin/env python3
"""Web panel on the Pi for the table test of the P2-108f tilt screw (phase 1).

Small forward/back jogs of the Tr8x2 nut through BTS7960 #3, with the firmware
arduino/tilt/01_tilt_bench_mega. No limit switches and no AS5600 yet: position
comes from the user's ruler measurement plus the motor encoder, and the travel
window is enforced here, before a jog is ever sent.

Rules enforced by the server (the page only displays them):
  * no jog before the pin-to-pin distance has been entered;
  * the first jogs are test jogs of 1 mm, until the user says which way the nut
    moved; only then are direction and travel limits known;
  * jogs stay inside 110-145 mm and start at 0.5/1 mm; 2 mm unlocks after the
    whole range has been covered cleanly;
  * a stall, a time-out or an encoder that disagrees with the command locks the
    panel until the user acknowledges it.

The heartbeat runs only while a browser polls: closing the page stops the motor.
"""

from __future__ import annotations

import argparse
import json
import math
import signal
import threading
import time
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, urlparse


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_HTML = ROOT / "scripts" / "tilt_bench_panel.html"
STATES = {0: "DISARMED", 1: "ARMED", 2: "ESTOPPED", 3: "FAULTED", 4: "MOVING"}
FIRMWARE_ID = "READY,TILT_BENCH_MEGA,"

COUNTS_PER_REV = 700.8          # FIT0186, rising A edges, output shaft
MM_PER_COUNT = 2.0 / COUNTS_PER_REV  # Tr8x2, GT2 20T:20T
MIN_MM, MAX_MM = 110.0, 145.0   # trunnion pin to trunnion pin
TEST_JOG_MM = 1.0
TEST_MARGIN_MM = 3.0            # direction still unknown: stay off both ends
STEPS_MM = (0.5, 1.0, 2.0)
UNLOCKED_STEPS_MM = (0.5, 1.0)
COVERED_LOW_MM, COVERED_HIGH_MM = 113.0, 142.0
PWMS = (45, 60, 75, 90)
MOVED_MM = 0.1                  # less than this = the motor never started

HEARTBEAT_PERIOD_S = 0.1
BROWSER_STALE_S = 1.0
SETTLE_S = 0.2                  # coast after the jog ends

# P2-108f side view, robot X-Z: tilt pivot, motor trunnion, nut arm radius.
PIVOT, MOTOR_PIN, NUT_ARM_MM = (387.0, 51.837), (260.0, 220.0), 110.0


def pin_distance(angle_deg: float) -> float:
    a = math.radians(angle_deg)
    nut = (PIVOT[0] - NUT_ARM_MM * math.sin(a), PIVOT[1] + NUT_ARM_MM * math.cos(a))
    return math.dist(nut, MOTOR_PIN)


def angle_for_distance(distance: float) -> float:
    """Tilt the assembled robot would have at this pin distance."""
    low, high = -10.0, 30.0  # distance falls as the angle grows
    for _ in range(40):
        mid = (low + high) / 2
        if pin_distance(mid) > distance:
            low = mid
        else:
            high = mid
    return (low + high) / 2


class Refused(ValueError):
    """The command was not sent; the text is shown to the user."""


class TiltBench:
    """Position, direction and locks. No I/O: `send` writes one serial line."""

    def __init__(self, send: Any) -> None:
        self._send = send
        self.lock = threading.RLock()
        self.events: deque[dict[str, Any]] = deque(maxlen=400)
        self.seq = 0
        self.state: int | None = None
        self.estop_open: bool | None = None
        self.firmware_ok = False
        self.count = 0
        self.pwm = 0
        self.reset_setup()

    def reset_setup(self) -> None:
        self.start_mm: float | None = None
        self.start_count = 0
        self.encoder_sign: int | None = None  # raw count sign for +PWM
        self.toward_sign: int | None = None   # PWM sign that closes the pins
        self.test_jogs_mm = 0.0               # net travel in +PWM direction
        self.pending: dict[str, Any] | None = None
        self.fault: str | None = None
        self.blocked_sign: int | None = None
        self.low_mm: float | None = None
        self.high_mm: float | None = None
        self.last_jog: dict[str, Any] | None = None

    def event(self, kind: str, text: str) -> None:
        self.seq += 1
        self.events.append({"seq": self.seq, "at": time.time(), "kind": kind, "text": text})

    # -- position ------------------------------------------------------------
    def screw_mm(self) -> float:
        """Nut travel since the measurement, positive in the +PWM direction."""
        return (self.count - self.start_count) * (self.encoder_sign or 0) * MM_PER_COUNT

    def distance(self) -> float | None:
        if self.start_mm is None:
            return None
        if self.toward_sign is None:
            return self.start_mm if self.count == self.start_count else None
        return self.start_mm - self.toward_sign * self.screw_mm()

    def steps(self) -> tuple[float, ...]:
        covered = (self.low_mm is not None and self.high_mm is not None
                   and self.low_mm <= COVERED_LOW_MM and self.high_mm >= COVERED_HIGH_MM)
        return STEPS_MM if covered else UNLOCKED_STEPS_MM

    # -- serial input --------------------------------------------------------
    def handle_line(self, line: str) -> bool:
        """Record one line; returns True on a Mega boot."""
        with self.lock:
            if line.startswith("T,"):
                parts = line.split(",")
                try:
                    state, count, pwm = int(parts[2]), int(parts[3]), int(parts[4])
                    estop_open = parts[5] == "1"
                except (IndexError, ValueError):
                    return False
                if state != self.state:
                    self.event("state", STATES.get(state, str(state)))
                self.state, self.count, self.pwm = state, count, pwm
                self.estop_open = estop_open
                self._settle()
                return False
            if line.startswith("ID,"):  # READY was missed
                self.firmware_ok = line.startswith(FIRMWARE_ID.replace("READY", "ID"))
                return False
            if line.startswith("READY,"):
                self.firmware_ok = line.startswith(FIRMWARE_ID)
                self.event("rx", line)
                if not self.firmware_ok:
                    self.event("fault", "Το Mega δεν έχει το πρόγραμμα του tilt")
                had_setup = self.start_mm is not None
                self.reset_setup()
                self.state = None
                if had_setup:
                    self.event("fault", "Το Mega έκανε επανεκκίνηση: μέτρησε ξανά την απόσταση")
                return True
            self.event("fault" if line.startswith(("FAULT", "ERR", "ESTOP,OPEN")) else "rx", line)
            if line.startswith("JOG,"):
                parts = line.split(",")
                if self.pending is not None and len(parts) == 4:
                    self.pending["reason"] = parts[1]
                    self.pending["ended"] = time.monotonic()
            elif line.startswith("FAULT,") and self.fault is None:
                self.fault = line.split(",", 1)[1]
            elif line.startswith("ERR,") and self.pending and "ended" not in self.pending:
                self.pending = None
            return False

    def _settle(self) -> None:
        """Judge the finished jog once the motor has coasted to a stop."""
        jog = self.pending
        if jog is None or "ended" not in jog or time.monotonic() - jog["ended"] < SETTLE_S:
            return
        self.pending = None
        delta = self.count - jog["count"]
        moved = abs(delta) * MM_PER_COUNT
        reason, sign = jog["reason"], jog["sign"]
        self.last_jog = {"asked_mm": jog["mm"], "moved_mm": round(moved, 2),
                         "reason": reason, "test": jog["test"]}
        self.event("jog", f"ζητήθηκε {jog['mm']:g} mm, έγινε {moved:.2f} mm ({reason})")
        if moved >= MOVED_MM:
            raw = (1 if delta > 0 else -1) * sign
            if self.encoder_sign is None:
                self.encoder_sign = raw
            elif raw != self.encoder_sign:
                self.fault = "ENCODER_DIRECTION"
                self.event("fault", "Ο encoder μέτρησε προς την αντίθετη φορά")
                return
        if jog["test"]:
            self.test_jogs_mm += sign * moved
        if reason in ("STALL", "JOG_TIMEOUT"):
            # A jam after real movement: only backing out is allowed.
            self.blocked_sign = sign if moved >= MOVED_MM else None
        elif self.blocked_sign == -sign and moved >= 0.4:
            self.blocked_sign = None
        here = self.distance()
        if here is not None and self.toward_sign is not None and reason in ("DONE", "STOP"):
            self.low_mm = here if self.low_mm is None else min(self.low_mm, here)
            self.high_mm = here if self.high_mm is None else max(self.high_mm, here)

    # -- commands ------------------------------------------------------------
    def set_distance(self, mm: float) -> None:
        with self.lock:
            if not math.isfinite(mm) or not MIN_MM <= mm <= MAX_MM:
                raise Refused(f"Η απόσταση πρέπει να είναι {MIN_MM:g}–{MAX_MM:g} mm")
            if self.pending or self.state == 4:
                raise Refused("Περίμενε να σταματήσει το μοτέρ")
            # A new measurement keeps the learned directions but restarts the
            # range that counts as covered.
            self.start_mm, self.start_count = mm, self.count
            self.test_jogs_mm = 0.0
            self.low_mm = self.high_mm = None
            self.event("info", f"απόσταση πείρων {mm:g} mm")

    def _start(self, sign: int, mm: float, pwm: int, test: bool) -> None:
        if not self.firmware_ok:
            raise Refused("Το Mega δεν έχει το πρόγραμμα του tilt")
        if self.start_mm is None:
            raise Refused("Γράψε πρώτα την απόσταση των πείρων")
        if self.fault:
            raise Refused("Κλειδωμένο μετά από σφάλμα: έλεγξε και πάτα «Το έλεγξα»")
        if self.pending or self.state == 4:
            raise Refused("Κινείται ήδη")
        if self.state != 1:
            raise Refused("Πάτα πρώτα «Όπλιση»")
        if pwm not in PWMS:
            raise Refused("Μη επιτρεπτή ισχύς")
        if sign == self.blocked_sign:
            raise Refused("Μάγκωσε προς αυτή τη φορά: πήγαινε πρώτα προς την άλλη")
        self.pending = {"sign": sign, "mm": mm, "count": self.count, "test": test}
        try:
            self._send(f"J {sign * round(mm / MM_PER_COUNT)} {pwm}")
        except Exception:
            self.pending = None
            raise

    def test_jog(self, sign: int, pwm: int) -> None:
        with self.lock:
            if self.toward_sign is not None:
                raise Refused("Η φορά έχει ήδη οριστεί")
            if self.start_mm is not None:
                travel = abs(self.test_jogs_mm + sign * TEST_JOG_MM)
                room = min(self.start_mm - MIN_MM, MAX_MM - self.start_mm)
                if room < TEST_MARGIN_MM:
                    raise Refused(f"Για τη δοκιμή φοράς ξεκίνα από {MIN_MM + TEST_MARGIN_MM:g}–"
                                  f"{MAX_MM - TEST_MARGIN_MM:g} mm")
                if travel > TEST_MARGIN_MM + 0.01:
                    raise Refused("Πες πρώτα προς τα πού κινήθηκε το παξιμάδι")
            self._start(sign, TEST_JOG_MM, pwm, True)

    def set_direction(self, toward: bool) -> None:
        """The user saw where the nut went after the net test travel."""
        with self.lock:
            if self.toward_sign is not None or self.pending:
                raise Refused("Δεν υπάρχει δοκιμή που περιμένει απάντηση")
            if abs(self.test_jogs_mm) < 0.4:
                raise Refused("Κάνε πρώτα μια δοκιμαστική κίνηση")
            net = 1 if self.test_jogs_mm > 0 else -1
            self.toward_sign = net if toward else -net
            self.event("info", "φορά: " + ("προς" if toward else "μακριά από") + " το μοτέρ")

    def jog(self, toward: bool, mm: float, pwm: int) -> None:
        with self.lock:
            if self.start_mm is None:
                raise Refused("Γράψε πρώτα την απόσταση των πείρων")
            if self.toward_sign is None:
                raise Refused("Κάνε πρώτα τη δοκιμή φοράς")
            if mm not in self.steps():
                raise Refused("Αυτό το βήμα ανοίγει αφού περάσει όλη η διαδρομή")
            here = self.distance()
            assert here is not None
            target = here - mm if toward else here + mm
            # Moving back inside is always allowed.
            if (toward and target < MIN_MM - 0.01) or (not toward and target > MAX_MM + 0.01):
                raise Refused(f"Όριο διαδρομής ({MIN_MM:g}–{MAX_MM:g} mm)")
            self._start(self.toward_sign if toward else -self.toward_sign, mm, pwm, False)

    def acknowledge(self) -> None:
        with self.lock:
            if self.pending:
                raise Refused("Περίμενε να σταματήσει το μοτέρ")
            if self.fault == "ENCODER_DIRECTION":
                self.reset_setup()
            self.fault = None
            self._send("DISARM")

    def snapshot(self, since: int) -> dict[str, Any]:
        with self.lock:
            here = self.distance()
            return {
                "state": STATES.get(self.state) if self.state is not None else None,
                "firmware_ok": self.firmware_ok,
                "estop_open": self.estop_open,
                "count": self.count,
                "pwm": self.pwm,
                "measured": self.start_mm is not None,
                "distance_mm": None if here is None else round(here, 2),
                "angle_deg": None if here is None else round(angle_for_distance(here), 1),
                "test_travel_mm": round(self.test_jogs_mm, 2),
                "direction_known": self.toward_sign is not None,
                "blocked_toward": (None if self.blocked_sign is None or self.toward_sign is None
                                   else self.blocked_sign == self.toward_sign),
                "busy": self.pending is not None or self.state == 4,
                "fault": self.fault,
                "last_jog": self.last_jog,
                "steps_mm": STEPS_MM,
                "allowed_steps_mm": self.steps(),
                "pwms": PWMS,
                "min_mm": MIN_MM, "max_mm": MAX_MM,
                "covered_mm": [self.low_mm, self.high_mm],
                "seq": self.seq,
                "events": [event for event in self.events if event["seq"] > since],
            }


class TiltBenchController:
    """Owns the serial port, the reader thread and the browser heartbeat."""

    def __init__(self, port: str, baud: int = 115200) -> None:
        self.port, self.baud = port, baud
        self.bench = TiltBench(self._write)
        self._serial: Any = None
        self._serial_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._last_poll = 0.0
        self._last_line = 0.0
        self._last_error = ""
        self._heard = False  # a line has arrived since the port was opened
        self._threads: list[threading.Thread] = []

    def start(self) -> None:
        for target in (self._reader_loop, self._heartbeat_loop):
            thread = threading.Thread(target=target, daemon=True)
            thread.start()
            self._threads.append(thread)

    def close(self) -> None:
        self._stop_event.set()
        try:
            self._write("DISARM")
        except Exception:
            pass
        for thread in self._threads:
            thread.join(timeout=2.0)
        self._close_serial()

    def _write(self, command: str) -> None:
        with self._serial_lock:
            if self._serial is None:
                raise RuntimeError("Το Mega δεν είναι συνδεδεμένο")
            if not self._heard:
                # Opening the port resets the Mega. Bytes that reach its
                # bootloader keep it there, so nothing is sent until the
                # sketch itself has spoken.
                raise RuntimeError("Το Mega ξεκινάει, περίμενε λίγο")
            self._serial.write((command + "\n").encode("ascii"))
            self._serial.flush()
        if command != "PING":
            with self.bench.lock:
                self.bench.event("tx", command)

    def _close_serial(self) -> None:
        with self._serial_lock:
            port, self._serial = self._serial, None
        if port is not None:
            try:
                port.close()
            except Exception:
                pass

    def _reader_loop(self) -> None:
        import serial  # type: ignore[import-not-found]

        while not self._stop_event.is_set():
            port = self._serial
            try:
                if port is None:
                    port = serial.Serial(self.port, self.baud, timeout=0.1,
                                         write_timeout=1.0, exclusive=True)
                    with self._serial_lock:
                        self._heard = False
                        self._serial = port
                    self._last_error = ""
                    # Opening the port resets the Mega, which boots disarmed.
                    # Commands stay refused until the tilt firmware has identified itself.
                self._read_line(port)
            except Exception as exc:  # USB may appear later.
                self._last_error = str(exc)
                self._close_serial()
                with self.bench.lock:
                    self.bench.state = None
                    self.bench.firmware_ok = False
                    self.bench.reset_setup()
                self._stop_event.wait(2.0)

    def _read_line(self, port: Any) -> None:
        raw = port.readline()
        line = raw.decode("ascii", "replace").strip() if raw else ""
        if line:
            self._last_line = time.monotonic()
            self._heard = True
            self.bench.handle_line(line)

    def _heartbeat_loop(self) -> None:
        ticks = 0
        while not self._stop_event.wait(HEARTBEAT_PERIOD_S):
            if time.monotonic() - self._last_poll < BROWSER_STALE_S:
                try:
                    self._write("PING")
                    ticks += 1
                    if not self.bench.firmware_ok and ticks % 20 == 0:
                        self._write("ID")
                except Exception:
                    pass

    # -- API -----------------------------------------------------------------
    def snapshot(self, since: int = 0) -> dict[str, Any]:
        self._last_poll = time.monotonic()
        return {**self.bench.snapshot(since),
                "connected": time.monotonic() - self._last_line < 1.0,
                "port": self.port, "last_error": self._last_error}

    def action(self, name: str, query: dict[str, list[str]]) -> None:
        if name == "stop":  # never waits for anything else
            self._write("STOP")
            return
        self._last_poll = time.monotonic()

        def value(key: str) -> str:
            return query.get(key, [""])[0]

        def toward() -> bool:
            if value("dir") not in ("toward", "away"):
                raise Refused("Άγνωστη φορά")
            return value("dir") == "toward"

        if name == "arm":
            if self.bench.fault:
                raise Refused("Κλειδωμένο μετά από σφάλμα: έλεγξε και πάτα «Το έλεγξα»")
            self._write("PING")
            self._write("ARM")
        elif name == "disarm":
            self._write("DISARM")
        elif name == "ack":
            self.bench.acknowledge()
        elif name == "distance":
            self.bench.set_distance(float(value("mm").replace(",", ".")))
        elif name == "test":
            self.bench.test_jog(-1 if value("sign") == "-" else 1, int(value("pwm")))
        elif name == "direction":
            self.bench.set_direction(toward())
        elif name == "jog":
            self.bench.jog(toward(), float(value("mm")), int(value("pwm")))
        else:
            raise Refused(f"Άγνωστη ενέργεια: {name}")


class TiltBenchServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address: tuple[str, int], controller: TiltBenchController,
                 html_path: Path = DEFAULT_HTML) -> None:
        super().__init__(address, TiltBenchHandler)
        self.controller = controller
        self.html_path = html_path


class TiltBenchHandler(BaseHTTPRequestHandler):
    server: TiltBenchServer

    def log_message(self, fmt: str, *args: Any) -> None:
        pass  # the page polls several times a second

    def _reply(self, body: bytes, content_type: str, status: int = HTTPStatus.OK) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, payload: Any, status: int = HTTPStatus.OK) -> None:
        self._reply(json.dumps(payload, ensure_ascii=False).encode("utf-8"),
                    "application/json; charset=utf-8", status)

    def do_GET(self) -> None:  # noqa: N802
        parsed = urlparse(self.path)
        if parsed.path == "/":
            self._reply(self.server.html_path.read_bytes(), "text/html; charset=utf-8")
        elif parsed.path == "/api/status":
            since = parse_qs(parsed.query).get("since", ["0"])[0]
            self._json(self.server.controller.snapshot(int(since) if since.isdigit() else 0))
        else:
            self.send_error(HTTPStatus.NOT_FOUND)

    def do_POST(self) -> None:  # noqa: N802
        parsed = urlparse(self.path)
        if parsed.path != "/api/action":
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        query = parse_qs(parsed.query)
        try:
            self.server.controller.action(query.get("name", [""])[0], query)
            self._json({"ok": True})
        except Refused as exc:
            self._json({"error": str(exc)}, HTTPStatus.CONFLICT)
        except ValueError:
            self._json({"error": "Μη έγκυρος αριθμός"}, HTTPStatus.BAD_REQUEST)
        except Exception as exc:
            self._json({"error": str(exc)}, HTTPStatus.SERVICE_UNAVAILABLE)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8084)
    parser.add_argument("--serial-port", default="/dev/ttyACM0")
    args = parser.parse_args()

    controller = TiltBenchController(args.serial_port)
    controller.start()
    server = TiltBenchServer((args.host, args.port), controller)

    def stop_server(_signum: int, _frame: Any) -> None:
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, stop_server)
    signal.signal(signal.SIGTERM, stop_server)
    print(f"Tilt bench panel: http://{args.host}:{args.port} (Mega {args.serial_port})")
    try:
        server.serve_forever(poll_interval=0.25)
    finally:
        controller.close()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
