# Stage 0.3 Progress Summary (Historical)

> **Superseded.** This document predates retained live runs and still says a live test is awaiting approval. Preserve it as history; the current evidence ledger is [BASELINE_CLOSEOUT_STAGE_0.4.md](BASELINE_CLOSEOUT_STAGE_0.4.md).

**Date**: 2026-01-26  
**Commit**: `3ad4eff` - Stage 0.3: Add dynamic clearance diagnostic  
**Status**: Implementation committed; awaiting live test approval

## Completed Actions

1. ✓ Implemented `--measure-startup-clearance` CLI flag
2. ✓ Implemented `--compare-scene` CLI flag with validation
3. ✓ Implemented `Cell.measure_startup_clearance()` method
4. ✓ Implemented main() entry point for diagnostic mode
5. ✓ Created `docs/STAGE_0.3_IMPLEMENTATION.md` with test procedure
6. ✓ Created `STAGE_0.3_READY_FOR_TEST.md` checklist
7. ✓ Created `test_stage_0_3_args.py` offline test skeleton
8. ✓ Verified Python syntax
9. ✓ Git commit `3ad4eff`

## Implementation Details

**Lines Modified in src/pick_and_place.py:**
- ~200-225: CLI argument parser additions
- ~720-825: `Cell.measure_startup_clearance()` method (~100 lines)
- ~1910-1975: Main entry point for clearance diagnostic mode (~65 lines)

**Total Lines Added**: ~165 lines of diagnostic code

**Design Compliance:**
- NO production code path modifications
- NO configuration changes
- NO scene file modifications
- Read-only diagnostic mode
- Evidence-first logging
- Fail-safe behavior

## What the Diagnostic Does

1. Locates `/UR5/joint/link/joint/link/link3_visible` and `/Table` objects
2. Measures initial clearance before any simulation steps
3. Steps through `hold_joints_until_stable()` one step at a time
4. For each step:
   - Executes one simulation step
   - Measures link3_min_z and table_max_z from bounding boxes
   - Calculates clearance = link3_min_z - table_max_z (mm precision)
   - Checks collision count from monitor
   - Logs all measurements to stdout
   - Reports when clearance becomes negative
   - Reports when collision is detected
   - Checks joint stability
5. Returns stabilized joint configuration or raises RuntimeError

## Live Test Procedure (Requires Owner Approval)

**Prerequisites:**
- CoppeliaSim Edu 4.11 running on port 24020
- Empty scene loaded
- Python venv activated

**Test 1: Single Scene (LabForge_1.ttt)**

```bash
python src/pick_and_place.py \
  --measure-startup-clearance \
  --scene-file simulation/scenes/LabForge_1.ttt \
  > results/clearance_LabForge_1_$(date +%Y%m%d_%H%M%S).log 2>&1
```

**Test 2: Comparison (phase1-validation.ttt vs LabForge_1.ttt)**

```bash
python src/pick_and_place.py \
  --measure-startup-clearance \
  --scene-file results/phase1-validation.ttt \
  --compare-scene simulation/scenes/LabForge_1.ttt \
  > results/clearance_comparison_$(date +%Y%m%d_%H%M%S).log 2>&1
```

## Expected Output Format

```
[clearance-diagnostic] Starting link3/table clearance measurement
[clearance-diagnostic] Target objects: /UR5/joint/link/joint/link/link3_visible and /Table
[clearance-diagnostic] link3_visible handle: 23
[clearance-diagnostic] Table handle: 85
[clearance-diagnostic] Initial state (before steps):
[clearance-diagnostic]   link3_min_z: XXX.XXXXXX mm
[clearance-diagnostic]   table_max_z: XXX.XXXXXX mm
[clearance-diagnostic]   clearance: XXX.XXXXXX mm
[clearance-diagnostic] Beginning stepped hold_joints_until_stable...
[clearance-diagnostic] Step 1:
[clearance-diagnostic]   link3_min_z: XXX.XXXXXX mm
[clearance-diagnostic]   table_max_z: XXX.XXXXXX mm
[clearance-diagnostic]   clearance: XXX.XXXXXX mm
[clearance-diagnostic]   collision_count: 0
[clearance-diagnostic] Step 2:
...
[clearance-diagnostic] NEGATIVE CLEARANCE detected at step N
[clearance-diagnostic] COLLISION detected at step N
```

## Analysis Questions for Live Test Results

1. What is the initial clearance in LabForge_1.ttt?
2. What is the initial clearance in phase1-validation.ttt?
3. Does clearance decrease during steps in LabForge_1.ttt?
4. At which step does clearance become negative in LabForge_1.ttt (if any)?
5. At which step does collision occur in LabForge_1.ttt (step 3 expected)?
6. How much time passes between negative clearance and collision?
7. Does clearance remain positive throughout in phase1-validation.ttt?
8. Is the physics settling hypothesis verified or refuted?

## Post-Test Actions

After collecting live test logs under `results/`:

1. Analyze measurements and answer analysis questions
2. Create `docs/BASELINE_AUDIT_STAGE_0.3.md` with findings
3. If physics settling verified:
   - Document exact clearance timeline (initial → step N → collision)
   - Confirm that link3 moves during simulation startup
   - Update root cause in AGENTS.md from UNCONFIRMED to VERIFIED
4. If physics settling refuted:
   - Document alternative hypothesis
   - Determine Stage 1 investigation direction
5. Update PROGRESS.md with Stage 0.3 completion status
6. Determine Stage 1 approach based on verified root cause

## Branch Status

- Current branch: `wp/05-rebuild-scene-collision-free`
- Last commit: `3ad4eff` - Stage 0.3: Add dynamic clearance diagnostic
- Files modified: 1 (src/pick_and_place.py)
- Files created: 3 (docs + test skeleton)
- Lines added: ~509 total

## Next Immediate Action

**AWAITING OWNER APPROVAL** to execute Test 1 with live CoppeliaSim.

Owner should:
1. Review implementation in git commit `3ad4eff`
2. Review test procedure in `docs/STAGE_0.3_IMPLEMENTATION.md`
3. Confirm CoppeliaSim is ready
4. Approve Test 1 execution

---

**Stage 0.3 implementation is complete and committed. Ready for live test.**
