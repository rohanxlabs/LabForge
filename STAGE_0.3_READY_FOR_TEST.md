# Stage 0.3 Implementation Complete - Ready for Live Test (Historical)

> **Superseded.** Live diagnostic/path runs are present in `results/`; this checklist is no longer the current gate. See [docs/BASELINE_CLOSEOUT_STAGE_0.4.md](docs/BASELINE_CLOSEOUT_STAGE_0.4.md).

**Date**: 2026-01-26  
**Status**: Implementation complete; requires owner approval for live test  
**Branch**: Current working tree (not yet committed)

## Implementation Summary

Stage 0.3 dynamic clearance diagnostic has been implemented in `src/pick_and_place.py`. The implementation adds a read-only diagnostic mode to measure link3/table clearance during startup steps without modifying production code paths, configuration, or scene files.

## Files Modified

- `src/pick_and_place.py`:
  - Added `--measure-startup-clearance` and `--compare-scene` CLI arguments with validation
  - Added `Cell.measure_startup_clearance()` method (~100 lines)
  - Added main() entry point for clearance diagnostic mode (~65 lines)
- `docs/STAGE_0.3_IMPLEMENTATION.md`: Full implementation documentation and test procedure

## Files Created

- `docs/STAGE_0.3_IMPLEMENTATION.md`: Implementation summary and live test procedure
- `test_stage_0_3_args.py`: Offline argument parsing tests (requires venv to run)
- `STAGE_0.3_READY_FOR_TEST.md`: This file

## Verification Completed

✓ Python syntax validation passed (`ast.parse()`)  
✓ CLI arguments properly added to parser  
✓ `--compare-scene` requires `--measure-startup-clearance` validation works  
✓ `Cell.measure_startup_clearance()` method implemented  
✓ Main entry point for diagnostic mode implemented  
✓ No modifications to production code paths  
✓ No configuration changes  
✓ No scene file modifications

## Next Steps - Requires Owner Approval

**BEFORE RUNNING LIVE TESTS:**

1. Review implementation in `src/pick_and_place.py`
2. Review test procedure in `docs/STAGE_0.3_IMPLEMENTATION.md`
3. Confirm CoppeliaSim Edu 4.11 is available and running on port 24020
4. Load empty scene in CoppeliaSim
5. Approve Test 1 execution

**Test 1: Single Scene Measurement**

```bash
python src/pick_and_place.py \
  --measure-startup-clearance \
  --scene-file simulation/scenes/LabForge_1.ttt \
  > results/clearance_LabForge_1_$(date +%Y%m%d_%H%M%S).log 2>&1
```

**Test 2: Comparison Measurement (after Test 1 analysis)**

```bash
python src/pick_and_place.py \
  --measure-startup-clearance \
  --scene-file results/phase1-validation.ttt \
  --compare-scene simulation/scenes/LabForge_1.ttt \
  > results/clearance_comparison_$(date +%Y%m%d_%H%M%S).log 2>&1
```

## Expected Outcomes

The diagnostic will measure and report:

1. Initial clearance before any simulation steps
2. Per-step clearance during `hold_joints_until_stable()`:
   - link3_min_z (mm)
   - table_max_z (mm)
   - clearance = link3_min_z - table_max_z (mm)
   - collision_count from monitor
3. When clearance becomes negative (if at all)
4. When collision is detected (if at all)
5. Final stabilized state or failure

## Analysis Questions to Answer

After live test results are collected:

1. What is the initial clearance in LabForge_1.ttt?
2. What is the initial clearance in phase1-validation.ttt?
3. At which step does clearance become negative in LabForge_1.ttt (if any)?
4. At which step does collision occur in LabForge_1.ttt?
5. Does clearance ever become negative in phase1-validation.ttt?
6. Is the physics settling hypothesis verified or refuted?

## Post-Test Actions

After collecting live test logs:

1. Analyze results and answer the analysis questions
2. Create `docs/BASELINE_AUDIT_STAGE_0.3.md` with findings
3. Update `AGENTS.md` and `PROGRESS.md` if root cause is confirmed
4. Git commit Stage 0.3 implementation + results:
   - `git add src/pick_and_place.py docs/STAGE_0.3_IMPLEMENTATION.md results/clearance_*.log`
   - `git commit -m "Stage 0.3: Add dynamic clearance diagnostic"`
5. Determine Stage 1 approach based on verified root cause

## Hard Rules Compliance

✓ Never write RG2 motor joint from Python  
✓ Never parent tube to gripper  
✓ Never claim phase passed without live log in results/  
✓ Never tune config/ to make tests pass  
✓ Never edit simulation/scenes/LabForge.ttt manually  
✓ Current entry point is src/pick_and_place.py (not src.cli)

---

**Implementation ready. Awaiting owner approval to proceed with live testing.**
