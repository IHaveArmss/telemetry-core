# Project Status & Spec Sync Log

> **Active Milestone**: `Complete (M0–M6 Verified + Black-Box Contract)`
> **Last Updated**: 2026-12-15

## Milestone Tracker

| ID | Milestone | Status | Verification Gate |
| :---: | :--- | :---: | :--- |
| `M0` | Bazel Workspace & Toolchain Bootstrap | `[x]` Done | `bazel build //...` + ASan smoke test |
| `M1` | Zero-Allocation Binary Parser & CRC-16-CCITT | `[x]` Done | `bazel test --config=asan //tests:frame_parser_test` |
| `M2` | Thread-Safe Bounded Ring Buffer | `[x]` Done | `bazel test --config=asan //tests:ring_buffer_test` |
| `M3` | 3D Math, ISO 8855 Calibration & Signal Unpacker | `[x]` Done | `bazel test --config=asan //tests:math_3d_test` |
| `M4` | `IFrameSink`, `FrameRouter` & GMock Pipeline Tests | `[x]` Done | `bazel test --config=asan //...` |
| `M5` | CLI SIL Runner & Python `pytest` Replay Harness | `[x]` Done | `pytest -v replay/` |
| `M6` | CI Automation, Black-Box Wrapper & Portfolio Polish | `[x]` Done | Full ASan + `pytest` + 881 LOC Audit |

## Production LOC Tracker (`src/`)

- **Target Budget**: ~900 lines
- **Current Total**: `881` lines (within budget)

## Architectural Decision Log (ADR)

| Date | ID | Decision | Rationale |
| :--- | :---: | :--- | :--- |
| 2026-11-30 | `ADR-001` | Use CRC-16/CCITT-FALSE (`0x1021`, init `0xFFFF`, check `0x29B1`) | Industry-standard automotive/embedded checksum with canonical test vector |
| 2026-11-30 | `ADR-002` | Fixed-point `int16_t` cm / `uint8_t` bitfield payload encoding | Mirrors real CAN/DBC signal packing and guarantees endian/ABI portability |
| 2026-11-30 | `ADR-003` | Dual push API (`TryPush` non-blocking + `PushBlocking` SIL replay) | Supports both real-time drop-newest semantics and lossless offline SIL replay |
| 2026-11-30 | `ADR-004` | Pin Bazel `8.4.2`, `rules_cc@0.2.17`, `apple_support@1.24.5`, `googletest@1.17.0` | Resolves macOS Xcode SDK inclusion checks while staying clean on Linux CI |
| 2026-11-30 | `ADR-005` | Runtime CSV calibration loader (`--calibration <vehicle.csv>`) | Enables multi-vehicle portability without adding third-party C++ dependencies or hot-path allocations |
| 2026-11-30 | `ADR-006` | Consume `@frame_router//:crc` and `@frame_router//:ring_buffer` via Bazel Bzlmod `git_override` | Eliminates duplicated concurrency/checksum code by reusing `IHaveArmss/frame-router` as a pinned Bazel dependency |
| 2026-12-08 | `ADR-007` | Align Allview CityZEN / BAW Pony geometry & CAN metadata to EU homologation `e13*168/2013*01547*05` (`BAW7000UL47BEV`) | Replaces estimated envelope with exact `3060x1480x1585 mm`, `2050 mm` wheelbase, `500 mm` front overhang, `Lcg/Hcg`, and `41 p/rev` odometry specs |
| 2026-12-15 | `ADR-008` | Vehicle CAN carried in the wire envelope as reserved `sensor_id 0x0200`; live monitor + capture tool are Python-stdlib tooling only (`specs/changes/live-can-monitor.md`) | Adds BAW Pony OBD-II (ISO 15765-4) data, live C++⇄reference validation UI and real-car capture without touching `src/` or the 900 LOC budget |
