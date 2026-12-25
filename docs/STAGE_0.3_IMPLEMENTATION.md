# Stage 0.3 Implementation: Dynamic Clearance Diagnostic

**Status**: Implementation complete; awaiting live test approval  
**Date**: 2026-01-26  
**Objective**: Measure link3/table clearance during startup steps to determine if/when clearance becomes negative

## Implementation Summary

Added `--measure-startup-clearance` diagnostic mode to `src/pick_and_place.py` to measure the minimum Z clearance between `/UR5/joint/link/joint/link/link3_visible` and `/Table` bounding boxes at each step of `hold_joints_until_stable()`.

### Changes Made

1. **CLI Arguments** (lines ~200-225):
   - `--measure-startup-clearance`: Enable clearance measurement mode
   - `--compare-scene PATH`: Optional second scene for comparison (requires `--measure-startup-clearance`)
   - Validation: `--compare-scene` without `--measure-startup-clearance` raises parser error

2. **Cell.measure_startup_clearance() Method** (lines ~720-825):
   - Locates `/UR5/joint/link/joint/link/link3_visible` (handle 23) and `/Table` (handle 85)
   - Measures initial clearance before any simulation steps
   - Steps through `hold_joints_until_stable()` with per-step measurements:
     - Clearance = link3_min_z - table_max_z (mm precision)
     - Collision count from monitor
     - Joint stability check
   - Reports when clearance becomes negative
   - Reports when collision is detected
   - Returns stabilized joint configuration or raises RuntimeError

3. **Main Entry Point** (lines ~1910-1975):
   - Loads scene
   - Disables robot script
   - Enables stepping mode
   - Starts simulation
   - Binds collision monitor
   - Calls `measure_startup_clearance()`
   - If `--compare-scene` provided:
     - Stops simulation
     - Loads comparison scene
     - Rebinds Cell instance
     - Restarts simulation
     - Calls `measure_startup_clearance()` again
   - Returns 0 on success, 1 on failure

### Design Principles

- **NO modifications** to production code paths, configuration, or scene files
- **Read-only diagnostic**: measures state without changing it
- **Evidence-first**: logs every measurement to stdout
- **Fail-safe**: stops immediately on collision or measurement failure
- **Comparison support**: optional side-by-side scene comparison

## Live Test Procedure

**Prerequisites**:
- CoppeliaSim Edu 4.11 running on port 24020
- Empty scene loaded
- Python environment with LabForge dependencies

**Test 1: Single Scene Measurement (LabForge_1.ttt)**

```bash
python src/pick_and_place.py --measure-startup-clearance --scene-file simulation/scenes/LabForge_1.ttt > results/clearance_LabForge_1_$(date +%Y%m%d_%H%M%S).log 2>&1
```

Expected output format:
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
...
[clearance-diagnostic] NEGATIVE CLEARANCE detected at step N
[clearance-diagnostic] COLLISION detected at step N
```

**Test 2: Comparison Measurement (phase1-validation.ttt vs LabForge_1.ttt)**

```bash
python src/pick_and_place.py --measure-startup-clearance --scene-file results/phase1-validation.ttt --compare-scene simulation/scenes/LabForge_1.ttt > results/clearance_comparison_$(date +%Y%m%d_%H%M%S).log 2>&1
```

Expected output: clearance measurements for both scenes in sequence

**Analysis Questions**:
1. What is the initial clearance in each scene?
2. At which step does clearance become negative (if any)?
3. At which step does collision occur (if any)?
4. Is there a gap between negative clearance and collision detection?
5. How do phase1-validation.ttt and LabForge_1.ttt differ?

## Approval Required

This implementation requires human operator approval before live testing:
- Load the target scene in CoppeliaSim
- Confirm simulator state is stopped
- Execute Test 1 with explicit approval
- Analyze results before proceeding to Test 2

## Next Steps After Live Test

1. Collect both test logs under `results/`
2. Create `docs/BASELINE_AUDIT_STAGE_0.3.md` with findings
3. Determine if physics settling hypothesis is verified or refuted
4. If negative clearance confirmed: document timeline (which step, how much)
5. If clearance remains positive: investigate alternative root causes
6. Git commit Stage 0.3 implementation + results

## Git Commit Message

```
Stage 0.3: Add dynamic clearance diagnostic

Add --measure-startup-clearance mode to measure link3/table clearance
during startup steps. Diagnostic measures bounding box clearance at each
hold_joints_until_stable() step to determine if/when clearance becomes
negative (collision condition).

NO modifications to production code paths, configuration, or scene files.

Supports optional --compare-scene for side-by-side scene comparison.

Changes:
- src/pick_and_place.py: Add CLI args, Cell.measure_startup_clearance(), main() entry
- docs/STAGE_0.3_IMPLEMENTATION.md: Implementation summary and test procedure

Related: Stage 0.2 scene investigation (docs/BASELINE_AUDIT_STAGE_0.2.md)
Next: Live test with owner approval
```
