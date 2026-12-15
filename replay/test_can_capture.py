"""Capture-tool + BAW Pony CAN codec tests. The ELM327 path runs against a pty-emulated adapter (no hardware)."""

from __future__ import annotations

import json
import os
import pty
import select
import socket
import subprocess
import sys
import threading
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "tools"))

import baw_pony_can as can  # noqa: E402
import can_capture  # noqa: E402

EXAMPLE = REPO_ROOT / "examples" / "baw_pony" / "obd_urban_drive.candump"


# ---------------------------------------------------------------- codec ------------------------
@pytest.mark.parametrize(
    "pid,value,tol",
    [(can.PID_VEHICLE_SPEED, 47.0, 0.0), (can.PID_ENGINE_RPM, 3245.25, 0.0), (can.PID_ACCEL_PEDAL_D, 40.0, 0.4)],
)
def test_obd_roundtrip(pid: int, value: float, tol: float) -> None:
    data = can.obd_response(pid, value)
    assert len(data) == 8
    decoded = can.decode_obd(0x7E8, data)
    assert decoded["kind"] == "response" and decoded["pid"] == pid
    assert abs(decoded["value"] - value) <= tol
    assert can.decode_obd(0x7DF, can.obd_request(pid))["kind"] == "request"


def test_homologation_kinematics() -> None:
    # 90 km/h governor <-> 6200 rpm class motor speed through 6.957:1 and 1.671 m tyre circumference
    assert 6150 < can.kmh_to_motor_rpm(90.0) < 6300
    assert abs(can.motor_rpm_to_mps(can.kmh_to_motor_rpm(36.0)) - 10.0) < 1e-9


def test_candump_parse_rejects_garbage() -> None:
    assert can.parse_candump_line("(1.000000) can0 7E8#03410D28AAAAAAAA").data[3] == 0x28
    ext = can.parse_candump_line("(1.000000) can1 18DAF110#03410D28")
    assert ext.extended and ext.can_id == 0x18DAF110
    for bad in ("", "garbage", "(1.0) can0 7E8##0112233", "(1.0) can0 7E8#123", "(1.0) can0 7E8#R"):
        assert can.parse_candump_line(bad) is None


def test_example_candump_is_consistent() -> None:
    frames = can.read_candump(EXAMPLE)
    assert len(frames) > 2000
    speeds, rpms = [], []
    for f in frames:
        d = can.decode_obd(f.can_id, f.data)
        assert d is not None, can.format_candump(f)
        if d["kind"] == "response" and d["pid"] == can.PID_VEHICLE_SPEED:
            speeds.append(d["value"])
        if d["kind"] == "response" and d["pid"] == can.PID_ENGINE_RPM:
            rpms.append(d["value"])
    assert max(speeds) <= can.GOVERNOR_KMH
    for kmh, rpm in zip(speeds, rpms):  # rpm sampled 10 ms after speed in the same poll cycle
        assert abs(rpm - can.kmh_to_motor_rpm(kmh)) < 40 + 0.03 * rpm


def test_envelope_accepted_by_cpp_blackbox(telemetry_router_bin: Path, tmp_path: Path) -> None:
    frames = can.read_candump(EXAMPLE)
    bin_path = tmp_path / "can.bin"
    bin_path.write_bytes(can.candump_to_bin(frames))
    proc = subprocess.run([str(telemetry_router_bin), "--input", str(bin_path), "--output", "-"],
                          capture_output=True, text=True, check=True)
    stats = json.loads(proc.stderr.strip().splitlines()[-1])
    assert stats["frames_parsed"] == len(frames)
    assert stats["frames_rejected_parse"] == 0
    assert stats["frames_unknown_sensor"] == len(frames)  # 0x0200 is validated then skipped, never emitted
    assert stats["frames_emitted"] == 0 and proc.stdout == ""


# ---------------------------------------------------------------- capture tool -----------------
def test_capture_simulate_and_convert(tmp_path: Path) -> None:
    assert can_capture.main(["simulate", "--duration", "1.0", "--speed", "8", "--out", str(tmp_path / "sim"),
                             "--quiet"]) == 0
    meta = json.loads((tmp_path / "sim.meta.json").read_text())
    assert meta["frames"] > 100 and meta["source"]["synthetic"] is True

    assert can_capture.main(["candump", "--log", str(EXAMPLE), "--out", str(tmp_path / "conv"), "--quiet"]) == 0
    original = [can.format_candump(f) for f in can.read_candump(EXAMPLE)]
    assert [can.format_candump(f) for f in can.read_candump(tmp_path / "conv.candump")] == original
    assert (tmp_path / "conv.bin").read_bytes() == can.candump_to_bin(can.read_candump(EXAMPLE))


class FakeElm327:
    """Answers like an ELM327 v1.5 on a BAW-Pony-like ECU (0x7E8) supporting PIDs 0C, 0D, 49."""

    def __init__(self, tcp: bool = False, old_firmware: bool = False) -> None:
        self.old_firmware = old_firmware  # ELM327 < v1.3: no response-count suffix ("010D1" -> "?")
        self._slave = None
        self._listener = None
        if tcp:  # Wi-Fi adapter flavour: accept one TCP client and speak the same protocol over it
            self._listener = socket.socket()
            self._listener.bind(("127.0.0.1", 0))
            self._listener.listen(1)
            self.port = f"tcp://127.0.0.1:{self._listener.getsockname()[1]}"
            self.master = -1
        else:
            self.master, self._slave = pty.openpty()
            self.port = os.ttyname(self._slave)
        self.commands: list[str] = []
        self.monitoring = False
        self._stop = False
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _reply(self, text: str) -> None:
        os.write(self.master, (text + "\r\r>").encode())

    def _handle(self, cmd: str) -> None:
        self.commands.append(cmd)
        c = cmd.upper().replace(" ", "")
        if c == "ATZ":
            self._reply("\r\rELM327 v1.5")
        elif c == "ATMA":
            self.monitoring = True
        elif c.startswith("AT"):
            self._reply("OK")
        elif c == "0100":
            self._reply("7E8 06 41 00 00 18 00 01")  # 0C, 0D, and "0x20 range follows"
        elif c == "0120":
            self._reply("7E8 06 41 20 00 00 00 01")  # 0x40 range follows
        elif c == "0140":
            self._reply("7E8 06 41 40 00 80 00 00")  # 0x49
        elif self.old_firmware and c.startswith("01") and len(c) == 5:
            self._reply("?")
        elif c in ("010D1", "010D") and self.old_firmware == (c == "010D"):
            self._reply("7E8 03 41 0D 2A")  # 42 km/h
        elif c in ("010C1", "010C") and self.old_firmware == (c == "010C"):
            self._reply("7E8 04 41 0C 2E 2C")  # 2955 rpm
        elif c in ("01491", "0149") and self.old_firmware == (c == "0149"):
            self._reply("7E8 03 41 49 33")  # 20 %
        else:
            self._reply("NO DATA")

    def _run(self) -> None:
        if self._listener is not None:
            self._conn, _ = self._listener.accept()
            self.master = self._conn.fileno()
        buf = b""
        while not self._stop:
            if self.monitoring:
                os.write(self.master, b"3A1 01 02 03 04 05 06 07 08\r1F0 11 22\r")
            r, _, _ = select.select([self.master], [], [], 0.01)
            if not r:
                continue
            try:
                chunk = os.read(self.master, 1024)
            except OSError:
                return
            if self.monitoring:
                self.monitoring = False
                self._reply("STOPPED")
                continue
            buf += chunk
            while b"\r" in buf:
                line, buf = buf.split(b"\r", 1)
                if line.strip():
                    self._handle(line.decode().strip())

    def close(self) -> None:
        self._stop = True
        self.thread.join(timeout=1)
        if self._listener is not None:
            self._listener.close()
            if hasattr(self, "_conn"):
                self._conn.close()
        else:
            os.close(self.master)
            os.close(self._slave)


@pytest.fixture
def fake_elm():
    elm = FakeElm327()
    yield elm
    elm.close()


def test_elm327_discover(fake_elm: FakeElm327, capsys: pytest.CaptureFixture) -> None:
    assert can_capture.main(["elm327", "--port", fake_elm.port, "--discover"]) == 0
    out = capsys.readouterr().out
    assert "Supported Mode 01 PIDs: 0C 0D 49" in out
    assert "--pids 0C,0D,49" in out


def test_elm327_poll_capture(fake_elm: FakeElm327, tmp_path: Path, telemetry_router_bin: Path) -> None:
    stem = tmp_path / "pony"
    assert can_capture.main(["elm327", "--port", fake_elm.port, "--duration", "1.0", "--out", str(stem),
                             "--quiet"]) == 0
    for cmd in ("ATH1", "ATS1", "ATSP6", "010D1", "010C1", "01491"):
        assert cmd in fake_elm.commands
    meta = json.loads(stem.with_suffix(".meta.json").read_text())
    sig = meta["decoded_signals"]
    assert sig["vehicle_speed"]["max"] == 42.0
    assert sig["motor_rpm"]["max"] == 2955.0
    assert abs(sig["accel_pedal"]["max"] - 20.0) < 0.1
    assert meta["frames_per_can_id"]["0x7DF"] == meta["frames_per_can_id"]["0x7E8"]

    proc = subprocess.run([str(telemetry_router_bin), "--input", str(stem.with_suffix(".bin")), "--output", "-"],
                          capture_output=True, text=True, check=True)
    stats = json.loads(proc.stderr.strip().splitlines()[-1])
    assert stats["frames_parsed"] == meta["frames"] and stats["frames_rejected_parse"] == 0


def test_elm327_wifi_tcp_capture(tmp_path: Path) -> None:
    elm = FakeElm327(tcp=True)
    try:
        stem = tmp_path / "wifi"
        assert can_capture.main(["elm327", "--port", elm.port, "--duration", "0.5", "--out", str(stem), "--quiet"]) == 0
        meta = json.loads(stem.with_suffix(".meta.json").read_text())
        assert meta["decoded_signals"]["vehicle_speed"]["max"] == 42.0
    finally:
        elm.close()


def test_elm327_old_firmware_falls_back_to_plain_requests(tmp_path: Path) -> None:
    elm = FakeElm327(old_firmware=True)
    try:
        stem = tmp_path / "old"
        assert can_capture.main(["elm327", "--port", elm.port, "--duration", "0.5", "--out", str(stem), "--quiet"]) == 0
        assert "010D" in elm.commands  # switched to plain requests after the "?"
        meta = json.loads(stem.with_suffix(".meta.json").read_text())
        assert meta["decoded_signals"]["vehicle_speed"]["max"] == 42.0
    finally:
        elm.close()


def test_wall_clock_stepping_backwards_never_crashes(tmp_path: Path) -> None:
    writer = can_capture.CaptureWriter(tmp_path / "clk", {"type": "test"})
    for ts in (1000.0, 1000.5, 999.0, 1001.0):  # NTP step back by 1.5 s mid-capture
        writer.write(can.CanFrame(ts, 0x7E8, can.obd_response(can.PID_VEHICLE_SPEED, 30)))
    writer.close()
    frames = can.read_candump(tmp_path / "clk.candump")
    assert (tmp_path / "clk.bin").read_bytes() == can.candump_to_bin(frames)  # same rule test_captures.py relies on


def test_default_output_goes_to_repo_captures(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.chdir(tmp_path)  # run from somewhere else entirely
    monkeypatch.setattr(can_capture, "REPO_ROOT", tmp_path / "repo")
    assert can_capture.main(["candump", "--log", str(EXAMPLE), "--quiet"]) == 0
    assert len(list((tmp_path / "repo" / "captures").glob("candump_*.meta.json"))) == 1


def test_elm327_monitor_capture(fake_elm: FakeElm327, tmp_path: Path) -> None:
    stem = tmp_path / "sniff"
    assert can_capture.main(["elm327", "--port", fake_elm.port, "--monitor", "--duration", "0.5", "--out",
                             str(stem), "--quiet"]) == 0
    assert "ATCAF0" in fake_elm.commands and "ATMA" in fake_elm.commands
    frames = can.read_candump(stem.with_suffix(".candump"))
    ids = {f.can_id for f in frames}
    assert ids == {0x3A1, 0x1F0}
    assert next(f for f in frames if f.can_id == 0x3A1).data == bytes(range(1, 9))


def test_elm_line_parser() -> None:
    assert can_capture.parse_elm_line("7E8 03 41 0D 2A", False).data == bytes([3, 0x41, 0x0D, 0x2A])
    assert can_capture.parse_elm_line("18 DA F1 10 03 41 0D 2A", True).can_id == 0x18DAF110
    auto = can_capture.parse_elm_line("18 DA F1 10 03 41 0D 2A", False)  # --protocol 0 on a 29-bit car
    assert auto.extended and auto.can_id == 0x18DAF110 and auto.data[3] == 0x2A
    for noise in ("SEARCHING...", "NO DATA", "CAN ERROR", "BUFFER FULL", "ELM327 v1.5", "7E8 0", "7E8 ZZ"):
        assert can_capture.parse_elm_line(noise, False) is None
