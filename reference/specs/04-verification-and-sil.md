# 04 — Verification, Bazel/ASan & Python SIL Replay Harness

## 1. Bazel Workspace Configuration (`MODULE.bazel` & `.bazelrc`)

- Use modern **Bzlmod** (`MODULE.bazel`), pinning `rules_cc` and `googletest`.
- `.bazelrc` MUST define:
  - `build --cxxopt=-std=c++20`
  - `build --cxxopt=-Wall --cxxopt=-Wextra --cxxopt=-Wpedantic --cxxopt=-Werror`
  - `build:asan --copt=-fsanitize=address --copt=-fno-omit-frame-pointer --linkopt=-fsanitize=address --copt=-O1 --copt=-g`
  - `test:asan --test_env=ASAN_OPTIONS=detect_leaks=1:halt_on_error=1` (note: on macOS, LeakSanitizer is unsupported by Apple Clang; `.bazelrc` should allow macOS ASan runs cleanly without failing on `detect_leaks=1`, or set `detect_leaks=1` on Linux CI only).

## 2. C++ Unit Test Matrix (GoogleTest & GoogleMock)

All test suites use `TEST_F` fixtures and MUST pass under both standard `bazel test //...` and `bazel test --config=asan //...`:

1. **`tests/frame_parser_test.cpp`** (`FrameParserTest`):
   - CRC-16-CCITT standard vector `"123456789"` == `0x29B1`.
   - Valid 12-byte detection frame parses with `ParseError::kNone` and exact field values.
   - Single-bit flip in header or payload returns `ParseError::kCrcMismatch`.
   - Truncated header (`< 16` bytes) returns `ParseError::kTruncatedHeader`.
   - Wrong sync bytes return `ParseError::kInvalidSync`.
   - `payload_len == 0` or `payload_len > 64` returns `ParseError::kInvalidPayloadLength`.
   - Truncated payload/CRC returns `ParseError::kTruncatedFrame`.

2. **`tests/ring_buffer_test.cpp`** (`RingBufferTest`):
   - FIFO ordering and exact wrap-around across multiple full capacity cycles.
   - `TryPush` returns `false` when full and does not overwrite unread items.
   - Multi-threaded stress test (producer + consumer `std::jthread`, 10,000 items) preserves exact sequence with zero drops in blocking mode.
   - `Close()` unblocks both waiting producers and waiting consumers cleanly; remaining items drain completely before `PopBlocking()` returns `std::nullopt`.

3. **`tests/math_3d_test.cpp`** (`Math3DTest`):
   - Identity matrix leaves point and velocity unchanged.
   - Boundary rotations: Yaw `+90°`, `-90°`, `±180°`; Pitch `+90°`; Roll `+90°` verified against analytical ISO 8855 results (tolerance `1e-5f`).
   - Translation affects `TransformPoint` but does NOT affect `TransformVector` (velocity invariance under mounting offset).
   - Allview CityZEN corner radar (`±45°` yaw + mounting offset) maps sensor-forward target accurately to vehicle frame.

4. **`tests/router_test.cpp`** (`RouterTest` with `MockFrameSink`):
   - Valid frames routed through `FrameRouter` trigger `EXPECT_CALL(mock_sink, OnObjectDetected(...))` with transformed ISO 8855 coordinates.
   - Corrupted CRC frames never invoke `OnObjectDetected` and increment `frames_rejected_parse`.
   - Unknown `sensor_id` increments `frames_unknown_sensor` without crashing.
   - `StopAndDrain()` ensures all queued frames are emitted before returning.

## 3. CLI SIL Runner Contract (`src/main.cpp`)

Invocation:
```bash
telemetry_router --input <path/to/recording.bin> --output <path/to/detections.jsonl>
```

Behavior:
- Reads `<recording.bin>` sequentially, feeds frames into `FrameRouter` in blocking SIL mode, and calls `StopAndDrain()`.
- Writes one JSON object per line to `--output` (or `stdout` if `--output -`):
  ```json
  {"ts_us":1000,"sensor_id":256,"track_id":7,"x":12.55,"y":0.0,"z":0.48,"vx":-2.5,"vy":0.0,"conf":1.0,"cls":1,"latency_ns":4200}
  ```
- Prints a final single-line JSON summary to `stderr` with `frames_parsed`, `frames_rejected_parse`, `frames_emitted`, and `p99_latency_us`.
- Exits `0` on success, non-zero on invalid arguments or unreadable input file.

## 4. Python SIL Replay Suite (`replay/`)

- **`replay/packet_gen.py`**:
  - Pure-Python generator matching `specs/01-binary-protocol.md` bit-for-bit (same little-endian packing + CRC-16-CCITT).
  - Generates deterministic synthetic `.bin` recordings:
    1. Multi-sensor straight-line & curved vehicle approach trajectories (Front Radar + Corner Radars).
    2. Noise-injected stream containing intentional CRC corruption and garbage sync bytes interspersed with valid frames.
    3. High-volume throughput burst (e.g., 5,000 frames) for latency benchmarking.
- **`replay/test_sil_replay.py`**:
  - Invokes the Bazel-built `telemetry_router` binary via `subprocess.run(..., check=True)`.
  - **Trajectory Accuracy Assertion**: Compares every emitted `(x, y, z, vx, vy)` against Python reference 4×4 matrix ground truth within tolerance `abs_tol <= 0.015` m (accounting for `int16_t` 1 cm quantization on the wire, or `< 1e-4` m against quantized sensor-local ground truth).
  - **Corruption Rejection Assertion**: Verifies corrupted frames are rejected and valid frames after garbage bytes resynchronize cleanly.
  - **Latency Regression Gate**: Computes `p99` of `latency_ns` across the 5,000-frame burst and asserts `p99 < 2_000_000` ns (2.0 ms; 5× tighter than a 100 Hz / 10 ms radar cycle while absorbing 256-slot queue residency and shared CI runner jitter).

## 5. CI Pipeline (`.github/workflows/ci.yml`)

Runs on Linux (`ubuntu-latest`) on every push and pull request:
1. `bazel build //...`
2. `bazel test --test_output=errors //...`
3. `bazel test --config=asan --test_output=errors //...`
4. `pytest -v replay/`
