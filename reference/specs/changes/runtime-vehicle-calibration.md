# Change Spec: Runtime Multi-Vehicle Calibration Loader

- **Status**: Implemented
- **Author**: AI Agent (per user request for multi-vehicle support)
- **Affected Specs**: `specs/03-math-and-calibration.md`, `specs/06-blackbox-contract.md`

## 1. Motivation
`telemetry-core` ships with compiled-in defaults for the UTAC 2027 Allview CityZEN / BAW Pony micro-car, but SIL benches and engineers need to swap vehicle geometries (e.g., different sensor mounts, sedans, shuttles, or updated Allview brackets) without recompiling C++.

## 2. Specification Delta
- **Zero New Dependencies**: Use a simple, human-readable CSV calibration format (no external JSON/YAML parser).
- **Format (`configs/*.csv`)**:
  - Lines starting with `#` and blank lines are ignored.
  - Each data row has 7 comma-separated fields:
    `sensor_id, tx_m, ty_m, tz_m, roll_deg, pitch_deg, yaw_deg`
  - `sensor_id` accepts hexadecimal (`0x0100`) or decimal (`256`).
  - Angles are in degrees (converted to radians via `DegToRad`); translations are in meters (ISO 8855).
- **Hot-Path Invariant Preserved**: Calibration is parsed once at startup into the fixed-capacity `CalibrationRegistry` (`std::array<SensorExtrinsics, 16>`) before `FrameRouter` starts. Zero heap allocations on the hot path.
- **CLI & Black-Box Interface**:
  - `telemetry_router --input <file.bin> [--output <file.jsonl | ->] [--calibration <file.csv>]`
  - `./bin/telemetry-blackbox <input.bin> [output.jsonl | -] [--calibration <file.csv>]`
  - If `--calibration` is omitted, `CalibrationRegistry::AllviewCityZenDefaults()` is used.
  - Invalid or unreadable calibration files exit with code `1` and an error message on `stderr`.

## 3. Acceptance Criteria & Verification Plan
- [x] `configs/allview_cityzen.csv` and `configs/generic_sedan.csv` presets added
- [x] Unit tests (`TEST_F`) verify CSV parsing (hex/dec IDs, comments, error handling)
- [x] `bazel test --config=asan //...` passes with zero warnings/errors
- [x] `pytest -v replay/` verifies custom vehicle calibration end-to-end through `./bin/telemetry-blackbox`
- [x] `specs/STATUS.md` updated with `ADR-005`
