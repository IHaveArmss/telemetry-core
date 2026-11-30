# 06 — Black-Box Interface Contract (`input -> blackbox -> output`)

## 1. Black-Box Abstraction

Once built, `telemetry-core` exposes a single deterministic **black-box** boundary for UTAC 2027 SIL benches, CI pipelines, and AI workflows:

```text
  ┌─────────────────────────┐       ┌─────────────────────────────────┐       ┌──────────────────────────────────┐
  │         INPUT           │       │            BLACKBOX             │       │              OUTPUT              │
  │                         │       │        telemetry-core           │       │                                  │
  │  Raw CAN/Sensor .bin    │──────▶│  ./bin/telemetry-blackbox       │──────▶│  stdout / file: ISO 8855 JSONL   │
  │  (0xAA55 + payload +    │       │  (CRC-16 -> RingBuf -> Unpack   │       │  stderr: Health & p99 JSON stats │
  │   CRC-16-CCITT frames)  │       │   -> 4x4 Allview Extrinsics)    │       │  exit code: 0=OK, !=0=IO/Arg err │
  └─────────────────────────┘       └─────────────────────────────────┘       └──────────────────────────────────┘
```

Consumers and AI agents treating `telemetry-core` as a black box MUST NOT depend on internal C++ headers, thread layout, or ring-buffer capacity. They interact strictly through the Input/Output contract below.

## 2. Invocation

```bash
# Default vehicle (Allview CityZEN / BAW Pony) -> stdout
./bin/telemetry-blackbox path/to/recording.bin

# Any vehicle via runtime calibration CSV -> stdout or file
./bin/telemetry-blackbox path/to/recording.bin - --calibration configs/generic_sedan.csv
./bin/telemetry-blackbox path/to/recording.bin path/to/detections.jsonl --calibration configs/allview_cityzen.csv
```

## 3. Contract Guarantees

| Boundary | Format | Guarantee |
| :--- | :--- | :--- |
| **Input** | Binary stream (`specs/01-binary-protocol.md`) | Corrupted/truncated/unknown frames never crash the box; stream resynchronizes deterministically. |
| **Output (Data)** | JSONL (`ts_us`, `sensor_id`, `track_id`, `x`, `y`, `z`, `vx`, `vy`, `conf`, `cls`, `latency_ns`) | All positions (m) and velocities (m/s) are in ISO 8855 (`+X` forward, `+Y` left, `+Z` up). |
| **Output (Telemetry)** | Single-line JSON on `stderr` | Reports `frames_parsed`, `frames_rejected_parse`, `frames_dropped_full`, `frames_unknown_sensor`, `frames_emitted`, `p99_latency_us`. |
| **Exit Codes** | `0` (success), `1` (I/O error), `2` (usage error) | Deterministic process exit for CI and `subprocess` harnesses. |
