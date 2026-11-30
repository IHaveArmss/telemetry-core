# Spec-Driven Development (SDD) Workflow for AI Models

This document defines the repeatable, model-agnostic workflow for building and evolving `telemetry-core`. Any AI coding agent (Antigravity, Claude Code, Codex, Cursor, etc.) must execute these phases in order.

---

## Workflow Phases

```text
  [1. Intake] ──▶ [2. Spec Check] ──▶ [3. Plan] ──▶ [4. Build & Test] ──▶ [5. Gate] ──▶ [6. Sync]
       │                 │                                                     │
       │                 └── Gap found? Update specs/*.md first ───────────────┘
       └── Read specs/STATUS.md & specs/05-milestones.md
```

### Phase 1: Context & Milestone Intake
1. Read `AGENTS.md` (engineering invariants) and `specs/STATUS.md` (current progress & decisions).
2. Identify the next incomplete milestone in `specs/05-milestones.md`.
3. Read **only** the spec files linked by that milestone (`specs/00-*.md` – `specs/04-*.md`) to keep context focused and accurate.

### Phase 2: Spec Verification & Gap Resolution
Before writing code, check whether the spec fully specifies:
- Exact data types, byte offsets, endianness, and units
- Error/edge-case behavior (e.g., buffer full, CRC mismatch, zero-length payload, shutdown while blocked)
- File paths, Bazel targets, and public interfaces

If any detail is missing or contradictory:
- **Do not guess silently in code.**
- Update the relevant `specs/*.md` file (or draft a short change spec using `specs/templates/change-spec.md`) and record the decision in `specs/STATUS.md`.

### Phase 3: Concrete Implementation Plan
Produce a brief checklist listing:
- Exact files to create or edit
- Estimated LOC impact (checking against `specs/00-architecture.md` budget)
- Exact GTest / `pytest` cases that will verify each acceptance criterion

### Phase 4: Contract-First Implementation
- Define headers, structs, interfaces (`IFrameSink`), and Bazel targets first.
- Write unit tests (`TEST_F`) directly mapped to the spec's requirements and edge cases.
- Implement the production C++20 / Python code to satisfy the contract and tests.

### Phase 5: Mandatory Verification Gates
Run the verification commands for the milestone and confirm zero failures and zero warnings:

| Gate | Command | Required From |
| :--- | :--- | :--- |
| Build (strict warnings) | `bazel build //...` | `M0`+ |
| Unit Tests | `bazel test --test_output=errors //...` | `M1`+ |
| AddressSanitizer | `bazel test --config=asan --test_output=errors //...` | `M1`+ |
| SIL Replay & `p99` Latency | `pytest -v replay/` | `M5`+ |

### Phase 6: Spec Sync & Commit
1. Update `specs/STATUS.md`: check off the milestone, update LOC counts, and log any ADRs.
2. Commit with a Conventional Commit message tied to the milestone, e.g.:
   - `feat(m1): implement span binary frame parser and CRC-16-CCITT`
   - `feat(m2): add fixed-capacity ring buffer with jthread shutdown`
   - `test(m5): add pytest SIL replay harness and p99 latency gate`

---

## Copy-Paste Prompt Template for AI Models

Use this prompt when starting a new session with any AI model:

```text
Follow AGENTS.md and specs/WORKFLOW.md.
Read specs/STATUS.md and execute the next incomplete milestone from specs/05-milestones.md.
Do not skip ahead to later milestones. Run all required verification gates (including ASan)
and update specs/STATUS.md when all acceptance criteria pass.
```

## Proposing Changes After `M6`

For any new feature, sensor type, or refactor not covered in `specs/00`–`05`:
1. Copy `specs/templates/change-spec.md` to `specs/changes/<short-name>.md`.
2. Fill in motivation, exact interface/wire-format delta, and test plan.
3. Get approval (or self-review against `AGENTS.md` invariants) before editing `src/`.
