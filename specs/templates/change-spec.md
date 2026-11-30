# Change Spec: <Short Descriptive Title>

- **Status**: Draft | Approved | Implemented
- **Author**: <Human or AI Model>
- **Affected Specs**: <e.g., `specs/01-binary-protocol.md`, `specs/03-math-and-calibration.md`>

## 1. Motivation
Why is this change needed? What problem or UTAC 2027 SIL requirement does it solve?

## 2. Specification Delta
Describe exact changes to:
- Wire format / data structures
- Concurrency / memory invariants (confirm zero heap allocations on hot path)
- Public C++ interfaces or CLI flags

## 3. Acceptance Criteria & Verification Plan
- [ ] Unit tests (`TEST_F` / GMock) covering normal + failure paths
- [ ] `bazel test --config=asan //...` passes with zero warnings/errors
- [ ] `pytest -v replay/` passes (if CLI or wire format is affected)
- [ ] `specs/STATUS.md` updated
