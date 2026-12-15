"""Live monitor engine: the Python reference scanner must agree with the C++ core on every tick, faults included."""

from __future__ import annotations

import json
import random
import sys
import threading
import urllib.request
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "tools"))

import baw_pony_can as can  # noqa: E402
import live_monitor as lm  # noqa: E402

CALIB = REPO_ROOT / "configs" / "allview_cityzen.csv"
EXAMPLE = REPO_ROOT / "examples" / "baw_pony" / "obd_urban_drive.candump"


@pytest.fixture(scope="module")
def scenario():
    calib = lm.load_calibration(CALIB)
    return calib, lm.build_scenario(can.read_candump(EXAMPLE), calib)


def test_scenario_has_can_and_adas(scenario) -> None:
    _, ticks = scenario
    kinds = {w.kind for t in ticks for w in t.frames}
    assert kinds == {"can", "adas"}
    assert max(t.ego_v for t in ticks) * 3.6 == pytest.approx(55.0, abs=1.0)  # ego speed decoded from CAN rpm


@pytest.mark.parametrize("fault", sorted(lm.FAULTS))
def test_reference_matches_cpp_under_each_fault(scenario, fault: str, telemetry_router_bin: Path) -> None:
    calib, ticks = scenario
    engine = lm.Engine(ticks, calib, CALIB.resolve(), telemetry_router_bin, {}, 0.0)
    rejected_seen = 0
    for i in range(200, 260):  # ego moving, several sensors in view
        engine.idx = i
        if i % 10 == 0:
            engine.pending_faults.append(fault)
        ev = engine.step()
        assert ev["problems"] == [], (i, ev["problems"])
        rejected_seen += ev["tick_counts"]["frames_rejected_parse"]
    assert engine.totals["faults_injected"] == 6
    assert rejected_seen >= 6
    assert engine.totals["mismatch_ticks"] == 0


def test_random_faults_full_drive(scenario, telemetry_router_bin: Path) -> None:
    calib, ticks = scenario
    engine = lm.Engine(ticks, calib, CALIB.resolve(), telemetry_router_bin, {}, 0.03)
    engine.rng = random.Random(1234)
    for i in range(len(ticks)):
        engine.idx = i
        ev = engine.step()
        assert ev["problems"] == [], (i, ev["problems"])
    t = engine.totals
    assert t["faults_injected"] > 100 and t["mismatch_ticks"] == 0
    assert t["frames_unknown_sensor"] > 0 and t["frames_emitted"] > 0


def test_unsorted_log_and_rpm_fallback() -> None:
    calib = lm.load_calibration(CALIB)
    frames = can.read_candump(EXAMPLE)
    shuffled = frames[1000:] + frames[:1000]  # e.g. two interfaces merged out of order
    ticks = lm.build_scenario(shuffled, calib)
    assert all(w.ts_us > 0 for t in ticks for w in t.frames)
    # PID 0x0C that is NOT motor speed (here: x3) -> ego speed must fall back to PID 0x0D
    bad = [can.CanFrame(f.timestamp_s, f.can_id, can.obd_response(can.PID_ENGINE_RPM, 3 * d["value"]))
           if (d := can.decode_obd(f.can_id, f.data)) and d.get("pid") == can.PID_ENGINE_RPM and "value" in d else f
           for f in frames]
    series = lm.ego_speed_series(bad, bad[0].timestamp_s)
    assert max(v for _, v in series) * 3.6 == pytest.approx(55.0, abs=0.01)


def test_port_in_use_is_a_clean_error(telemetry_router_bin: Path) -> None:
    import socket
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    s.listen(1)
    try:
        assert lm.main(["--no-open", "--port", str(s.getsockname()[1])]) == 1
    finally:
        s.close()


def test_server_serves_ui_and_stream(scenario, telemetry_router_bin: Path) -> None:
    calib, ticks = scenario
    engine = lm.Engine(ticks, calib, CALIB.resolve(), telemetry_router_bin, {"candump": EXAMPLE.name}, 0.0)
    threading.Thread(target=engine.run, daemon=True).start()
    server = lm.ThreadingHTTPServer(("127.0.0.1", 0), lm.make_handler(engine, b"<!DOCTYPE html>ok"))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        assert urllib.request.urlopen(base + "/", timeout=5).read().startswith(b"<!DOCTYPE html>")
        req = urllib.request.Request(base + "/api/control", data=json.dumps({"action": "speed", "value": 4}).encode(),
                                     headers={"Content-Type": "application/json"})
        assert json.loads(urllib.request.urlopen(req, timeout=5).read())["speed"] == 4.0
        stream = urllib.request.urlopen(base + "/events", timeout=10)
        events = []
        while len(events) < 4:
            line = stream.readline().decode()
            if line.startswith("data: "):
                events.append(json.loads(line[6:]))
        stream.close()
        assert events[0]["type"] == "init"
        assert all(e["type"] == "tick" and e["problems"] == [] for e in events[1:])
    finally:
        server.shutdown()
