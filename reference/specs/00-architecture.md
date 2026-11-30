# 00 — System Architecture & Repository Layout

## 1. System Overview

`telemetry-core` is an offline Software-in-the-Loop (SIL) ADAS sensor frame router and validation engine written in Modern C++20. It ingests raw binary CAN/sensor packet streams, validates framing and CRC-16 checksums without heap allocations, buffers frames across a producer/consumer boundary, unpacks physical signals, transforms detections into the ISO 8855 vehicle frame using 4×4 extrinsic calibration matrices (configured for the UTAC 2027 Allview CityZEN / BAW Pony micro-car), and emits strongly typed `VehicleDetectedObject` records through a hardware-decoupled `IFrameSink` interface.

## 2. Target Repository Layout

```text
telemetry-core/
├── AGENTS.md                        # Universal AI agent rules & invariants
├── CLAUDE.md                        # Claude Code pointer to AGENTS.md
├── README.md                        # Project overview & quickstart
├── MODULE.bazel                     # Bazel Bzlmod workspace (C++20 + googletest)
├── .bazelrc                         # Compiler flags, --config=asan
├── specs/                           # Single source of truth (SDD)
│   ├── WORKFLOW.md
│   ├── STATUS.md
│   ├── 00-architecture.md
│   ├── 01-binary-protocol.md
│   ├── 02-concurrency-and-buffering.md
│   ├── 03-math-and-calibration.md
│   ├── 04-verification-and-sil.md
│   ├── 05-milestones.md
│   └── templates/change-spec.md
├── src/
│   ├── BUILD.bazel
│   ├── crc16.hpp                    # constexpr CRC-16-CCITT lookup/compute
│   ├── frame_types.hpp              # RawFrame, ParseError, ParseResult, VehicleDetectedObject
│   ├── frame_parser.hpp / .cpp      # std::span<const std::byte> zero-alloc parser
│   ├── ring_buffer.hpp              # Fixed-capacity thread-safe BoundedRingBuffer<T, N>
│   ├── math_3d.hpp                  # Vec3, Mat4, Euler ZYX -> Mat4, ISO 8855 transform
│   ├── calibration.hpp              # SensorId enum & Allview CityZEN default extrinsics
│   ├── signal_unpacker.hpp / .cpp   # Bit-level payload unpacking -> sensor-local detection
│   ├── frame_sink.hpp               # Pure virtual IFrameSink + JsonlFrameSink
│   ├── router.hpp / .cpp            # std::jthread pipeline tying buffer -> unpack -> transform -> sink
│   └── main.cpp                     # CLI SIL replay runner (reads .bin, emits JSONL + latency stats)
├── tests/
│   ├── BUILD.bazel
│   ├── frame_parser_test.cpp        # TEST_F: valid frames, CRC corruption, truncation, bad sync
│   ├── ring_buffer_test.cpp         # TEST_F: wrap-around, full/empty, concurrent shutdown/drain
│   ├── math_3d_test.cpp             # TEST_F: identity, 90°/180°/-90° boundary rotations, offsets
│   └── router_test.cpp              # TEST_F + GMock MockFrameSink: end-to-end async pipeline
├── replay/
│   ├── packet_gen.py                # Synthetic .bin recording generator (exact wire format)
│   ├── test_sil_replay.py           # pytest + subprocess: trajectory accuracy & p99 latency gate
│   └── conftest.py                  # Locates Bazel-compiled binary or builds it
└── .github/
    └── workflows/ci.yml             # Bazel build, ASan GTest, and pytest SIL replay
```

## 3. Production C++20 LOC Budget (~900 Lines)

To keep the codebase crisp, auditable, and portfolio-ready, production C++ code in `src/` targets **~900 lines total** (excluding blank lines/comments or ~900–1,050 raw lines):

| Module | Target LOC | Responsibility |
| :--- | :---: | :--- |
| `crc16.hpp` | ~45 | CRC-16-CCITT (`0x1021`, init `0xFFFF`) over `std::span<const std::byte>` |
| `frame_types.hpp` | ~85 | POD/value structs, `ParseError`, `RouterStats`, `VehicleDetectedObject` |
| `frame_parser.hpp/.cpp` | ~110 | Zero-alloc binary framing, bounds checks, CRC validation |
| `ring_buffer.hpp` | ~125 | Fixed-capacity `std::array` ring buffer with `mutex` + `condition_variable` |
| `math_3d.hpp` | ~120 | `Vec3`, `Mat4`, homogeneous point/velocity transforms, ZYX Euler builder |
| `calibration.hpp` | ~70 | Sensor IDs + Allview CityZEN / BAW Pony extrinsic calibration table |
| `signal_unpacker.hpp/.cpp` | ~95 | Raw payload bit unpacking to physical SI units |
| `frame_sink.hpp` | ~70 | Pure virtual `IFrameSink` + lightweight `JsonlFrameSink` |
| `router.hpp/.cpp` | ~110 | `std::jthread` consumer loop, stats tracking, deterministic shutdown |
| `main.cpp` | ~90 | CLI binary: ingests `.bin` file, drives `FrameRouter`, reports latency stats |
| **Total (`src/`)** | **~920** | **Complete deterministic C++20 SIL engine** |

## 4. Namespace & Style Conventions

- Root namespace: `telemetry` (no deep nesting).
- Header guards: `#pragma once`.
- Formatting: 2-space indent, `snake_case` files/functions/variables, `PascalCase` types/enums, `kConstantName` for `constexpr` constants, trailing underscore `member_` for private class fields.
- Ownership: Value semantics and `std::span` everywhere on the hot path; `IFrameSink&` injected by reference or non-owning pointer (caller owns sink lifetime, which outlives `FrameRouter`).
