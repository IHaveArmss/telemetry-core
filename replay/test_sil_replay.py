"""Offline SIL replay verification: trajectory accuracy, corruption resync, and p99 latency."""

from __future__ import annotations

import json
import math
import subprocess
from pathlib import Path

import pytest

from packet_gen import (
    SENSOR_FRONT_CAMERA,
    SENSOR_FRONT_LEFT_CORNER,
    SENSOR_FRONT_RADAR,
    SENSOR_FRONT_RIGHT_CORNER,
    SENSOR_ROOF_LIDAR,
    DetectionSpec,
    crc16_ccitt,
    pack_detection_frame,
    reference_transform_iso8855,
)


def run_blackbox(binary: Path, bin_path: Path, out_path: Path) -> tuple[list[dict], dict]:
    proc = subprocess.run(
        [str(binary), "--input", str(bin_path), "--output", str(out_path)],
        capture_output=True,
        text=True,
        check=True,
    )
    detections = [json.loads(line) for line in out_path.read_text().splitlines() if line.strip()]
    summary = json.loads(proc.stderr.strip().splitlines()[-1])
    return detections, summary


def test_python_crc_vector() -> None:
    assert crc16_ccitt(b"123456789") == 0x29B1


def test_multi_sensor_trajectory_accuracy(telemetry_router_bin: Path, tmp_path: Path) -> None:
    sensors = [
        SENSOR_FRONT_RADAR,
        SENSOR_FRONT_CAMERA,
        SENSOR_FRONT_LEFT_CORNER,
        SENSOR_FRONT_RIGHT_CORNER,
        SENSOR_ROOF_LIDAR,
    ]
    specs: list[DetectionSpec] = []
    stream = bytearray()

    for step in range(100):
        sensor_id = sensors[step % len(sensors)]
        det = DetectionSpec(
            timestamp_us=10_000 * (step + 1),
            sensor_id=sensor_id,
            track_id=(step % 8) + 1,
            x_m=30.0 - 0.25 * step,
            y_m=2.0 * math.sin(step * 0.1),
            z_m=0.2,
            vx_m_s=-5.0,
            vy_m_s=0.4 * math.cos(step * 0.1),
            confidence_4bit=14,
            object_class=2,
        )
        specs.append(det)
        stream.extend(pack_detection_frame(det))

    bin_path = tmp_path / "trajectory.bin"
    out_path = tmp_path / "detections.jsonl"
    bin_path.write_bytes(bytes(stream))

    detections, summary = run_blackbox(telemetry_router_bin, bin_path, out_path)
    assert summary["frames_emitted"] == len(specs)
    assert summary["frames_rejected_parse"] == 0
    assert len(detections) == len(specs)

    for det, got in zip(specs, detections):
        ex, ey, ez, evx, evy = reference_transform_iso8855(
            det.sensor_id, det.x_m, det.y_m, det.z_m, det.vx_m_s, det.vy_m_s
        )
        assert got["ts_us"] == det.timestamp_us
        assert got["sensor_id"] == det.sensor_id
        assert got["track_id"] == det.track_id
        assert got["x"] == pytest.approx(ex, abs=1e-4)
        assert got["y"] == pytest.approx(ey, abs=1e-4)
        assert got["z"] == pytest.approx(ez, abs=1e-4)
        assert got["vx"] == pytest.approx(evx, abs=1e-4)
        assert got["vy"] == pytest.approx(evy, abs=1e-4)


def test_corrupted_frames_rejected_and_stream_resyncs(
    telemetry_router_bin: Path, tmp_path: Path
) -> None:
    good_1 = DetectionSpec(1000, SENSOR_FRONT_RADAR, 1, 15.0, 0.0, 0.0, -2.0, 0.0)
    corrupted = bytearray(
        pack_detection_frame(DetectionSpec(2000, SENSOR_FRONT_RADAR, 2, 14.0, 0.0, 0.0, -2.0, 0.0))
    )
    corrupted[-3] ^= 0x55  # Corrupt payload byte -> CRC mismatch
    good_2 = DetectionSpec(3000, SENSOR_FRONT_LEFT_CORNER, 3, 12.0, 1.0, 0.0, -1.5, 0.2)

    stream = bytearray()
    stream.extend(pack_detection_frame(good_1))
    stream.extend(bytes(corrupted))
    stream.extend(b"\xde\xad\xbe\xef\x00\xff")
    stream.extend(pack_detection_frame(good_2))

    bin_path = tmp_path / "corrupted.bin"
    out_path = tmp_path / "out.jsonl"
    bin_path.write_bytes(bytes(stream))

    detections, summary = run_blackbox(telemetry_router_bin, bin_path, out_path)
    assert [d["track_id"] for d in detections] == [1, 3]
    assert summary["frames_emitted"] == 2
    assert summary["frames_rejected_parse"] > 0


def test_high_volume_burst_p99_latency_gate(telemetry_router_bin: Path, tmp_path: Path) -> None:
    num_frames = 5000
    stream = bytearray()
    for i in range(num_frames):
        det = DetectionSpec(
            timestamp_us=1000 * (i + 1),
            sensor_id=SENSOR_FRONT_RADAR,
            track_id=i % 32,
            x_m=20.0,
            y_m=0.5,
            z_m=0.1,
            vx_m_s=-3.0,
            vy_m_s=0.0,
        )
        stream.extend(pack_detection_frame(det))

    bin_path = tmp_path / "burst_5000.bin"
    out_path = tmp_path / "burst_out.jsonl"
    bin_path.write_bytes(bytes(stream))

    detections, summary = run_blackbox(telemetry_router_bin, bin_path, out_path)
    assert len(detections) == num_frames
    assert summary["frames_emitted"] == num_frames
    assert summary["frames_dropped_full"] == 0

    latencies_ns = sorted(d["latency_ns"] for d in detections)
    p99_ns = latencies_ns[int(0.99 * len(latencies_ns))]
    assert p99_ns < 2_000_000, f"p99 latency {p99_ns} ns exceeded 2,000,000 ns (2 ms) gate"


def test_blackbox_shell_entrypoint(tmp_path: Path) -> None:
    repo_root = Path(__file__).resolve().parent.parent
    blackbox = repo_root / "bin" / "telemetry-blackbox"
    bin_path = tmp_path / "blackbox_input.bin"
    bin_path.write_bytes(
        pack_detection_frame(
            DetectionSpec(42_000, SENSOR_FRONT_RADAR, 7, 10.0, 0.0, 0.0, -2.5, 0.0)
        )
    )

    proc = subprocess.run(
        [str(blackbox), str(bin_path)],
        capture_output=True,
        text=True,
        check=True,
    )
    out = json.loads(proc.stdout.strip())
    summary = json.loads(proc.stderr.strip())
    assert out["x"] == pytest.approx(12.55, abs=1e-4)
    assert out["z"] == pytest.approx(0.48, abs=1e-4)
    assert summary["frames_emitted"] == 1


def test_blackbox_custom_vehicle_calibration(tmp_path: Path) -> None:
    repo_root = Path(__file__).resolve().parent.parent
    blackbox = repo_root / "bin" / "telemetry-blackbox"
    sedan_cfg = repo_root / "configs" / "generic_sedan.csv"

    bin_path = tmp_path / "sedan_input.bin"
    bin_path.write_bytes(
        pack_detection_frame(
            DetectionSpec(50_000, SENSOR_FRONT_RADAR, 9, 10.0, 0.0, 0.0, -3.0, 0.0)
        )
    )

    proc = subprocess.run(
        [str(blackbox), str(bin_path), "--calibration", str(sedan_cfg)],
        capture_output=True,
        text=True,
        check=True,
    )
    out = json.loads(proc.stdout.strip())
    # Generic sedan front radar is mounted at (+3.70, 0.00, +0.52)
    assert out["x"] == pytest.approx(13.70, abs=1e-4)
    assert out["y"] == pytest.approx(0.00, abs=1e-4)
    assert out["z"] == pytest.approx(0.52, abs=1e-4)


def test_bev_visualizer_generates_standalone_html(tmp_path: Path) -> None:
    repo_root = Path(__file__).resolve().parent.parent
    script = repo_root / "tools" / "visualize_sil.py"
    out_html = tmp_path / "bev_test.html"

    proc = subprocess.run(
        ["python3", str(script), "--no-open", "--output", str(out_html)],
        capture_output=True,
        text=True,
        check=True,
    )
    assert out_html.exists()
    html = out_html.read_text()
    assert "BAW7000UL47BEV" in html
    assert '"frames_emitted":' in html
    assert "BEV visualizer ready:" in proc.stdout
