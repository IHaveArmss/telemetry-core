"""Regression tests over real vehicle captures (tools/can_capture.py output). See docs/capture.md.

Every `<name>.meta.json` found in `captures/` (local, gitignored) or `tests/fixtures/` (committed) is replayed
through the C++ black box. Skipped automatically when no captures exist.
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "tools"))

import baw_pony_can as can  # noqa: E402

META_FILES = sorted(list((REPO_ROOT / "captures").glob("**/*.meta.json")) +
                    list((REPO_ROOT / "tests" / "fixtures").glob("*.meta.json")))

pytestmark = pytest.mark.skipif(not META_FILES, reason="no captures in captures/ or tests/fixtures/ yet")


def _ids(paths):
    return [p.name.replace(".meta.json", "") for p in paths]


@pytest.mark.parametrize("meta_path", META_FILES, ids=_ids(META_FILES))
def test_capture_replays_cleanly(meta_path: Path, telemetry_router_bin: Path) -> None:
    meta = json.loads(meta_path.read_text())
    stem = meta_path.parent / meta_path.name.replace(".meta.json", "")
    bin_path, log_path = stem.with_suffix(".bin"), stem.with_suffix(".candump")
    frames = can.read_candump(log_path)
    assert len(frames) == meta["frames"], "candump and meta.json disagree (capture interrupted mid-write?)"
    assert bin_path.read_bytes() == can.candump_to_bin(frames), ".bin is not the envelope encoding of the .candump"

    proc = subprocess.run([str(telemetry_router_bin), "--input", str(bin_path), "--output", "-"],
                          capture_output=True, text=True, check=True)
    stats = json.loads(proc.stderr.strip().splitlines()[-1])
    assert stats["frames_parsed"] == meta["frames"]
    assert stats["frames_rejected_parse"] == 0
    assert stats["frames_unknown_sensor"] == meta["frames"]


@pytest.mark.parametrize("meta_path", META_FILES, ids=_ids(META_FILES))
def test_capture_signals_physically_plausible(meta_path: Path) -> None:
    """BAW Pony homologation limits. A failure here is a finding about the car/adapter, not necessarily a bug."""
    sig = json.loads(meta_path.read_text())["decoded_signals"]
    if "vehicle_speed" in sig:
        assert sig["vehicle_speed"]["max"] <= can.GOVERNOR_KMH + 5, "above the 90 km/h governor"
    if "motor_rpm" in sig and "vehicle_speed" in sig:
        expected = can.kmh_to_motor_rpm(sig["vehicle_speed"]["max"])
        assert abs(sig["motor_rpm"]["max"] - expected) <= 150 + 0.10 * expected, (
            f"max rpm {sig['motor_rpm']['max']:.0f} vs {expected:.0f} predicted from max speed via 6.957:1 and "
            "1.671 m tyre: PID 0x0C may report something other than motor speed on this ECU")
