# 05 — Implementation Milestones

Execute milestones strictly in order (`M0` → `M6`). Each milestone is atomic, independently testable, and maps directly to the specifications.

---

## M0 — Bazel Workspace & Toolchain Bootstrap
- **Read Specs**: `00-architecture.md`, `04-verification-and-sil.md`
- **Deliverables**:
  - `MODULE.bazel` (Bzlmod with `rules_cc` and `googletest`)
  - `.bazelrc` (C++20, `-Wall -Wextra -Wpedantic -Werror`, `--config=asan`)
  - `src/BUILD.bazel`, `tests/BUILD.bazel` (minimal smoke test target)
- **Acceptance Criteria**:
  - `bazel build //...` succeeds cleanly.
  - `bazel test --config=asan //...` passes the smoke test.

## M1 — Zero-Allocation Binary Parser & CRC-16-CCITT
- **Read Specs**: `01-binary-protocol.md`, `04-verification-and-sil.md`
- **Deliverables**:
  - `src/crc16.hpp`
  - `src/frame_types.hpp`
  - `src/frame_parser.hpp`, `src/frame_parser.cpp`
  - `tests/frame_parser_test.cpp` (`FrameParserTest` `TEST_F` suite)
- **Acceptance Criteria**:
  - CRC-16 of `"123456789"` == `0x29B1`.
  - All 5 `ParseError` paths verified deterministically.
  - Zero heap allocations in `ParseFrame`.
  - `bazel test --config=asan //tests:frame_parser_test` passes.

## M2 — Thread-Safe Bounded Ring Buffer
- **Read Specs**: `02-concurrency-and-buffering.md`, `04-verification-and-sil.md`
- **Deliverables**:
  - `src/ring_buffer.hpp`
  - `tests/ring_buffer_test.cpp` (`RingBufferTest` `TEST_F` suite)
- **Acceptance Criteria**:
  - Wrap-around, full-buffer rejection (`TryPush`), blocking backpressure (`PushBlocking`), and clean `Close()` drain verified.
  - 10,000-item concurrent `std::jthread` stress test passes with zero races/leaks under ASan.
  - `bazel test --config=asan //tests:ring_buffer_test` passes.

## M3 — 3D Math, ISO 8855 Calibration & Signal Unpacker
- **Read Specs**: `01-binary-protocol.md`, `03-math-and-calibration.md`, `04-verification-and-sil.md`
- **Deliverables**:
  - `src/math_3d.hpp`
  - `src/calibration.hpp` (Allview CityZEN / BAW Pony mounting offsets)
  - `src/signal_unpacker.hpp`, `src/signal_unpacker.cpp`
  - `tests/math_3d_test.cpp` (`Math3DTest` `TEST_F` suite)
- **Acceptance Criteria**:
  - Boundary rotations (`±90°`, `±180°`, `±45°`), velocity translation-invariance, and bit-level signal unpacking verified.
  - `bazel test --config=asan //tests:math_3d_test` passes.

## M4 — `IFrameSink`, `FrameRouter` & GMock Pipeline Tests
- **Read Specs**: `02-concurrency-and-buffering.md`, `03-math-and-calibration.md`, `04-verification-and-sil.md`
- **Deliverables**:
  - `src/frame_sink.hpp` (`IFrameSink` + `JsonlFrameSink`)
  - `src/router.hpp`, `src/router.cpp` (`FrameRouter` with `std::jthread`)
  - `tests/router_test.cpp` (`RouterTest` with GMock `MockFrameSink`)
- **Acceptance Criteria**:
  - End-to-end ingestion → CRC check → ring buffer → unpack → transform → `MockFrameSink` verified.
  - Corrupted frames and unknown sensors increment stats without invoking sink.
  - `bazel test --config=asan //...` passes all C++ suites.

## M5 — CLI SIL Runner & Python `pytest` Replay Harness
- **Read Specs**: `01-binary-protocol.md`, `04-verification-and-sil.md`
- **Deliverables**:
  - `src/main.cpp` (`telemetry_router` binary)
  - `replay/packet_gen.py`
  - `replay/conftest.py`
  - `replay/test_sil_replay.py`
- **Acceptance Criteria**:
  - Synthetic `.bin` replay verifies multi-sensor trajectory accuracy against Python ground truth.
  - Stream resynchronizes after injected CRC/sync corruption.
  - `p99` processing latency assertion passes on 5,000-frame burst.
  - `pytest -v replay/` passes cleanly.

## M6 — CI Automation & Portfolio Polish
- **Read Specs**: `00-architecture.md`, `04-verification-and-sil.md`
- **Deliverables**:
  - `.github/workflows/ci.yml`
  - Final `README.md` update with verified build/test/benchmark output
  - LOC audit of `src/` against ~900-line budget
- **Acceptance Criteria**:
  - All Bazel, ASan, and `pytest` gates pass locally.
  - `specs/STATUS.md` reflects 100% completion.
