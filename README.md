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

## Planned Commands (Enabled Starting at M0)

```bash
# Build all C++ targets
bazel build //...

# Run unit tests with AddressSanitizer
bazel test --config=asan //...

# Run Python SIL replay and p99 latency regression suite
pytest replay/
```
