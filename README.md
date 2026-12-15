# telemetry-core

**ADAS Sensor Frame Router & SIL Test Harness** — a deterministic, multithreaded Modern C++20 ingestion and 3D coordinate-transformation engine, built with Bazel, verified with GoogleTest/GMock under AddressSanitizer, and automated via a Python `pytest` replay suite.

## Purpose

1. **UTAC 2027 SIL Bench**: Offline Software-in-the-Loop (SIL) replay and validation harness for the Allview CityZEN / BAW Pony autonomous electric micro-car. Replays recorded raw CAN/sensor binary packets on Linux and verifies that obstacle detections decode and align into the ISO 8855 vehicle coordinate frame (`+X` forward, `+Y` left, `+Z` up).
2. **Production-Grade Engineering Proof**: ~900 lines of clean, zero-allocation hot-path C++20 demonstrating deterministic binary parsing (`std::span` + CRC-16), lock-synchronized bounded ring buffering (`std::jthread`), 4×4 extrinsic calibration math, hardware-decoupled `IFrameSink` interfaces, Bazel builds, ASan unit tests, and automated latency/accuracy regression testing.

## Architecture Overview

```text
  Raw .bin / Stream
         │
         ▼
  ┌─────────────────────────┐
  │ Binary Frame Parser     │  std::span<const std::byte>, CRC-16-CCITT, zero heap allocs
  └────────────┬────────────┘
               │ Validated RawFrame
               ▼
  ┌─────────────────────────┐
  │ Bounded Ring Buffer     │  Fixed capacity, std::mutex + std::condition_variable
  └────────────┬────────────┘
               │ std::jthread consumer (stop_token clean drain)
               ▼
  ┌─────────────────────────┐
  │ Signal Unpacker & 3D    │  Bit unpacking + 4×4 extrinsic matrix -> ISO 8855 frame
  │ Extrinsic Transformer   │  (Allview CityZEN / BAW Pony mounting offsets)
  └────────────┬────────────┘
               │ VehicleDetectedObject
               ▼
  ┌─────────────────────────┐
  │ IFrameSink (Interface)  │  Production JSONL/CSV Logger or GMock Stub in unit tests
  └─────────────────────────┘
```

## Spec-Driven Development Workflow

This repository follows a strict **Spec-Driven Development (SDD)** workflow designed for AI coding agents and human contributors alike.

- **Agent Instructions**: [AGENTS.md](AGENTS.md) (and [CLAUDE.md](CLAUDE.md))
- **Workflow Protocol**: [specs/WORKFLOW.md](specs/WORKFLOW.md)
- **Current Progress**: [specs/STATUS.md](specs/STATUS.md)

### Specification Index

| Document | Scope |
| :--- | :--- |
| [specs/00-architecture.md](specs/00-architecture.md) | System architecture, module boundaries, directory layout, LOC budget |
| [specs/01-binary-protocol.md](specs/01-binary-protocol.md) | Wire format, bit-packing, endianness, CRC-16-CCITT, rejection rules |
| [specs/02-concurrency-and-buffering.md](specs/02-concurrency-and-buffering.md) | Fixed-capacity ring buffer, backpressure, `std::jthread` shutdown |
| [specs/03-math-and-calibration.md](specs/03-math-and-calibration.md) | ISO 8855 3D transforms, `Mat4`, Allview CityZEN mounting offsets, `IFrameSink` |
| [specs/04-verification-and-sil.md](specs/04-verification-and-sil.md) | Bazel/ASan config, GTest/GMock matrix, Python `pytest` SIL replay & `p99` gate |
| [specs/05-milestones.md](specs/05-milestones.md) | Atomic implementation milestones (`M0`–`M6`) with acceptance criteria |
| [specs/06-blackbox-contract.md](specs/06-blackbox-contract.md) | Black-box `input -> blackbox -> output` CLI & stream contract |

## Live Validation Monitor (BAW Pony CAN + ADAS)

```bash
./bin/live-monitor                                      # bundled BAW Pony OBD-II drive -> http://127.0.0.1:8765
./bin/live-monitor --candump captures/pony.candump      # replay your own car capture
```

Streams a drive through the **real C++ core** in 50 ms ticks. You can watch every frame go through sync → length →
CRC-16 → routing → ISO 8855 transform, with the hex bytes colour-coded by field. A Python reference scanner re-checks
every tick and must match the C++ counters and positions exactly. Buttons inject CRC, sync, truncation and length
faults live. Charts show vehicle speed, motor rpm against the `6.957:1` gear-ratio prediction, the lead-vehicle gap
and the accept/reject rate over time. Example data: [examples/baw_pony/](examples/baw_pony/).
Spec: [specs/changes/live-can-monitor.md](specs/changes/live-can-monitor.md).

## Capturing Real Vehicle CAN

```bash
./bin/can-capture elm327 --port /dev/cu.usbserial-XXXX --discover                 # what PIDs does the car answer?
./bin/can-capture elm327 --port /dev/cu.usbserial-XXXX --out captures/pony_01     # record (Ctrl-C to stop)
./bin/can-capture socketcan --iface can0 --out captures/pony_raw                   # Linux / Raspberry Pi, full bus rate
./bin/can-capture simulate --duration 10                                           # no hardware: pipeline self-test
```

Writes `.candump` (Linux `candump -l`), `.bin` (this repo's wire format) and `.meta.json`. Every capture in `captures/`
is picked up automatically by `pytest replay/test_captures.py`.
Full guide and car-day checklist: **[docs/capture.md](docs/capture.md)**.

## 1-Command Interactive BEV Visualizer

```bash
# Generates a multi-sensor BAW Pony drive, runs the C++20 black box, and opens the Bird's-Eye-View UI
./bin/demo-bev

# Or replay your own .bin recording with any vehicle calibration CSV
./bin/demo-bev recording.bin --calibration configs/allview_cityzen.csv
```

## Black-Box Usage (`input -> blackbox -> output`)

```bash
# Default vehicle (Allview CityZEN / BAW Pony)
./bin/telemetry-blackbox path/to/recording.bin > detections.jsonl

# Any vehicle via runtime calibration CSV (no recompile needed)
./bin/telemetry-blackbox path/to/recording.bin --calibration configs/generic_sedan.csv > detections.jsonl
```

- **Input**: Raw `.bin` stream (`0xAA55` sync + header + 12-byte packed detection + CRC-16-CCITT) + optional `--calibration <vehicle.csv>` ([configs/allview_cityzen.csv](configs/allview_cityzen.csv), [configs/generic_sedan.csv](configs/generic_sedan.csv))
- **Blackbox**: `./bin/telemetry-blackbox` (zero-alloc C++20 hot path, ~995 LOC in `src/`)
- **Output**: ISO 8855 (`+X` forward, `+Y` left, `+Z` up) JSONL detections on `stdout` + structured telemetry & `p99` latency JSON on `stderr`

## Build & Verification Commands

```bash
# Build all C++ targets (C++20, -Wall -Wextra -Wpedantic -Werror)
bazel build //...

# Run all GoogleTest/GMock unit tests under AddressSanitizer
bazel test --config=asan //...

# Run Python SIL replay, trajectory accuracy, corruption resync & p99 latency suite
uv run --with pytest pytest -v replay/
```
