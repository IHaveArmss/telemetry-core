# Project Status & Spec Sync Log

> **Active Milestone**: `M2 — Thread-Safe Bounded Ring Buffer`
> **Last Updated**: 2026-11-30

## Milestone Tracker

| ID | Milestone | Status | Verification Gate |
| :---: | :--- | :---: | :--- |
| `M0` | Bazel Workspace & Toolchain Bootstrap | `[x]` Done | `bazel build //...` + ASan smoke test |
| `M1` | Zero-Allocation Binary Parser & CRC-16-CCITT | `[x]` Done | `bazel test --config=asan //tests:frame_parser_test` |
| `M2` | Thread-Safe Bounded Ring Buffer | `[ ]` Pending | `bazel test --config=asan //tests:ring_buffer_test` |
| `M3` | 3D Math, ISO 8855 Calibration & Signal Unpacker | `[ ]` Pending | `bazel test --config=asan //tests:math_3d_test` |
| `M4` | `IFrameSink`, `FrameRouter` & GMock Pipeline Tests | `[ ]` Pending | `bazel test --config=asan //...` |
| `M5` | CLI SIL Runner & Python `pytest` Replay Harness | `[ ]` Pending | `pytest -v replay/` |
| `M6` | CI Automation & Portfolio Polish | `[ ]` Pending | Full CI + LOC Audit |

## Production LOC Tracker (`src/`)

- **Target Budget**: ~900 lines
- **Current Total**: `252` lines (raw lines including comments across `src/`)

## Architectural Decision Log (ADR)

| Date | ID | Decision | Rationale |
| :--- | :---: | :--- | :--- |
| 2026-11-30 | `ADR-001` | Use CRC-16/CCITT-FALSE (`0x1021`, init `0xFFFF`, check `0x29B1`) | Industry-standard automotive/embedded checksum with canonical test vector |
| 2026-11-30 | `ADR-002` | Fixed-point `int16_t` cm / `uint8_t` bitfield payload encoding | Mirrors real CAN/DBC signal packing and guarantees endian/ABI portability |
| 2026-11-30 | `ADR-003` | Dual push API (`TryPush` non-blocking + `PushBlocking` SIL replay) | Supports both real-time drop-newest semantics and lossless offline SIL replay |
| 2026-11-30 | `ADR-004` | Pin Bazel `8.4.2`, `rules_cc@0.2.17`, `apple_support@1.24.5`, `googletest@1.17.0` | Resolves macOS Xcode SDK inclusion checks while staying clean on Linux CI |
