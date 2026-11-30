# AGENTS.md — Spec-Driven Engineering Rules for `telemetry-core`

You are working on **telemetry-core**, a deterministic, multithreaded Modern C++20 ADAS Sensor Frame Router & SIL Test Harness built with Bazel, GoogleTest/GMock, and Python `pytest`.

## The Golden Rules

1. **Specs Are the Single Source of Truth**: Never write production code or tests that contradict `specs/`. If a requirement is ambiguous or needs to change, update the relevant spec file in `specs/` *first* (and log it in `specs/STATUS.md`), then implement.
2. **One Milestone at a Time**: Follow `specs/05-milestones.md` strictly in order (`M0` → `M6`). Do not skip ahead or mix multiple milestones into a single unverified batch.
3. **No Done Without Green Gates**: A milestone is only complete when every acceptance criterion in `specs/05-milestones.md` passes — including `bazel test --config=asan //...` (once Bazel is initialized) and `pytest` (once `M5` is reached).
4. **Stay Within the Portfolio LOC Budget**: Target ~900 lines of clean, readable production C++20 code across `src/` (excluding tests, Bazel files, and Python replay scripts). Avoid bloat, unnecessary abstractions, or third-party dependencies outside the spec.

## Mandatory AI Execution Loop

Before making any code edits, follow `specs/WORKFLOW.md`:

1. **Orient**: Read `specs/STATUS.md` and the current milestone in `specs/05-milestones.md`.
2. **Load Relevant Specs**: Read only the spec documents (`specs/00-*.md` through `specs/04-*.md`) referenced by the current milestone.
3. **Plan**: State the exact files you will create/modify and which tests will prove correctness. If you uncover a spec gap, stop and resolve it in `specs/` first.
4. **Implement**: Write clean, idiomatic C++20 / Bazel / Python strictly adhering to the invariants below.
5. **Verify**: Run all verification commands required by the milestone. Fix any compiler warnings, ASan errors, or test failures before proceeding.
6. **Sync**: Update `specs/STATUS.md` to mark the milestone complete and record any architectural decisions.

## Non-Negotiable Engineering Invariants

- **C++ Standard & Warnings**: C++20 (`-std=c++20`), compiled with `-Wall -Wextra -Wpedantic -Werror`. Zero warnings allowed.
- **Zero Heap Allocations on the Hot Path**:
  - Binary ingestion uses `std::span<const std::byte>` (non-owning views).
  - The ring buffer uses fixed-capacity `std::array<T, Capacity>` storage — no `std::vector`, `std::queue`, or `new`/`malloc` on frame arrival or dispatch.
- **Deterministic Error Handling**:
  - Never throw exceptions on the hot path. Use `std::optional`, `enum class ParseError`, and atomic/structured telemetry counters.
  - Truncated, malformed, or CRC-corrupted frames must be rejected deterministically before entering the ring buffer.
- **Concurrency & Shutdown**:
  - Use `std::jthread` with `std::stop_token`, `std::mutex`, and `std::condition_variable`.
  - Destroying or stopping the router must cleanly drain or abort without deadlocks, data races, or leaks under `--config=asan`.
- **Coordinate System & Units**:
  - Strictly **ISO 8855** vehicle frame: `+X` forward, `+Y` left, `+Z` up (right-handed).
  - SI units everywhere in decoded structs: meters (`m`), meters/second (`m/s`), radians (`rad`), microseconds (`uint64_t` µs).
- **Hardware Decoupling**:
  - All downstream consumers implement pure virtual `IFrameSink`. Production sinks and GMock test stubs share the exact same interface.
- **No Unspecified Dependencies**:
  - C++ build: Bazel (`MODULE.bazel` with Bzlmod) + `googletest` only.
  - Python replay: standard library (`struct`, `subprocess`, `json`, `statistics`, `pathlib`) + `pytest` only.
