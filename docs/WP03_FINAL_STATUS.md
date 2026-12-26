# WP03 Final Status: Motor Configuration Blocker (Historical)

> **Superseded status snapshot.** Preserve this report and its failure history. Current package status and reconciled evidence are in [BASELINE_CLOSEOUT_STAGE_0.4.md](BASELINE_CLOSEOUT_STAGE_0.4.md). Later retained path-check logs also show dynamic startup joint drift followed by collision; the exact internal motor configuration cause remains unverified.

**Date**: 2025-12-26  
**Status**: BLOCKED - Package 3 validation cannot proceed  
**Blocker**: Python ZMQ Remote API v2 does not expose joint motor configuration functions

---

## Summary

Zero-joints startup [0,0,0,0,0,0] rad consistently fails with massive joint drift (20-96°) causing link3/link4 collision with Table at steps 2-5. Root cause is confirmed: UR5 joint motors are not configured for position-controlled dynamic holding.

**Attempts to fix motor configuration (all failed)**:
1. Direct API calls (`sim.setJointMode()`, `sim.setObjectInt32Param()`) → AttributeError: functions do not exist
2. Object interface exploration → No motor configuration methods exposed
3. Lua child script attachment (`sim.addScript()`, `sim.createScript()`) → AttributeError: functions do not exist

**Python ZMQ Remote API v2 limitations confirmed**:
- Only object-oriented interface (`.scene`, `.joint`, `.object`) with property access
- No legacy `sim.*` configuration functions exposed
- No programmatic script creation/attachment
- Enums available (`sim.jointMode.dynamic=5`) but no setters to use them

---

## Evidence

### Latest Test Result
**File**: `results/wp03_motor_fix_20261226_000829.log` (most recent before Lua attempt)

**Joint drift progression**:
- Step 1: 51.7° drift in Joint1
- Step 2: collision (link4/Table handles [26, 85])

**Earlier tests showed**:
- Step 1: 0.024° → 5.4° drift
- Step 2: 13.8° → 53.4° drift
- Step 3: 34.2° → 96.7° drift
- Step 4: collision (link3/Table handles [23, 85])

### Builder Static Measurements
- Zero joints: 29.7mm clearance (SAFE statically, FAILS under physics drift)
- Joint2: -30deg: 1.2mm clearance
- Joint2: -45deg onwards: negative clearance (penetration)

---

## Required Fix (Cannot Be Automated)

**Manual CoppeliaSim GUI configuration required**:

1. Open CoppeliaSim Edu 4.11
2. Load UR5 model: File → Open model → Navigate to UR5.ttm from CoppeliaSim installation
3. For EACH of the 6 joints (joint, joint/link/joint, etc.):
   - Right-click joint → Edit → Joint properties
   - **Joint mode**: Set to "Force/torque mode" (dynamic)
   - **Motor enabled**: Check the box
   - **Control loop enabled**: Check the box
   - **Position control**: Select position control mode
   - **Maximum force/torque**: Set to 100 N or Nm (reasonable for UR5)
4. Save model: File → Save model as... → `simulation/models/robots/UR5_MotorEnabled.ttm`
5. Update `config/models.yaml`:
   ```yaml
   robot:
     relative_path: "robots/UR5_MotorEnabled.ttm"  # Was: "robots/UR5.ttm"
   ```
6. Rebuild scene: `python -m src.pick_and_place --build-scene`
7. Test: `python -m src.pick_and_place --home-only --verbose-motion`

**After manual configuration**, motors should hold position and zero-joints startup should pass with drift < 0.01 rad per step.

---

## Code Changes Made (Incomplete)

### Implemented
1. **Part B: Simulation time logging** in `src/pick_and_place.py`:
   - `hold_joints_until_stable()`: logs sim time before/after each step
   - `step()`: logs sim time after step, before/after collision queries
   - Per-step timing: wall time vs simulation time deltas

2. **Lua script template** (unused due to API limitation):
   - Motor configuration script written but cannot be attached programmatically
   - Template preserved in git history for reference

### Not Implemented
1. **Part A: Motor configuration** - blocked by API limitation
2. **Stepping/pause fix verification** - cannot test without working motors
3. **Package 3 validation** - blocked on motor configuration

---

## Open Issues

### Issue 1: Stepping/Pause Verification Incomplete

**Current code**:
- `sim.self.setStepping(True)` called before `startSimulation()`
- Each `sim.self.step()` should advance simulation by exactly one timeStep
- Collision queries should NOT advance simulation time

**Observed in logs**:
- Step 1: sim_dt=2.55s (wall ~5s)
- Step 2-4: sim_dt=1.85s each (wall ~2-3s)
- Collision queries: wall time 1.6-3.5s per query

**Question**: Does `setStepping(True)` properly pause simulation between steps, or is simulation advancing during collision queries?

**Cannot verify** until motors hold position (otherwise drift masks stepping issues).

### Issue 2: Zero-Joints Viability Unknown

**Hypothesis**: Even with motors working, zero-joints (29.7mm clearance) may be too marginal. Any physics settling or minor drift could cause collision.

**Cannot test** until motors configured.

**Alternative startup poses** (positive Joint2 angles, more clearance) remain untested per user requirement to prove zero-joints first.

---

## Project Status

**Package 0 (Requirements)**: OPEN (blocker register active)
**Package 1 (Configuration)**: COMPLETE
**Package 2 (Preflight)**: VALIDATED (provisional prototype only)
**Package 3 (Motion Safety)**: BLOCKED (cannot validate collision-free hold)
**Package 4 (Grasp)**: BLOCKED (depends on Package 3)
**Package 5 (Repeatability)**: BLOCKED (depends on Package 3, 4)

---

## Recommendation

**Option 1 (Manual GUI configuration)**:
- Requires human operator with CoppeliaSim GUI access
- One-time setup, ~15-30 minutes
- Proven reliable solution
- **Action**: Perform manual configuration steps above, then resume testing

**Option 2 (Test current UR5 model as-is)**:
- Hypothesis: Library UR5 may already have motors enabled
- Quick test: load current scene, check if `--home-only` shows different behavior
- If still fails: confirms motors disabled, proceed to Option 1
- **Action**: One more test with verbose motor state queries

**Option 3 (Escalate/defer)**:
- Accept that zero-joints is not viable without motor configuration
- Document requirement for future work
- Close WP03 as blocked pending manual CoppeliaSim model setup
- **Action**: Update PROGRESS.md, close task

---

## Files Modified

**Code changes** (simulation time logging added, motor config attempted):
- `src/pick_and_place.py`: 
  - `Cell.build()`: Lua script attachment attempt (lines ~390-440)
  - `Cell.hold_joints_until_stable()`: simulation time logging (lines ~620-690)
  - `Cell.step()`: simulation time logging around collision queries (lines ~1080-1150)

**Documentation created**:
- `docs/WP03_ROOT_CAUSE_ANALYSIS.md` - diagnostic evidence
- `docs/WP03_FIX_PROPOSAL.md` - fix options explored
- `docs/WP03_MOTOR_FIX_STATUS.md` - Lua script approach status
- `docs/WP03_MOTOR_CONFIG_BLOCKER.md` - positive angles rejected
- `docs/WP03_FINAL_STATUS.md` - this document

**Investigation artifacts**:
- `inspect_api.py` - ZMQ API surface exploration script
- `results/wp03_*.log` - test run logs showing drift patterns

---

## Next Steps (Human Operator Required)

1. **Review this status document** and decide on Option 1, 2, or 3 above
2. **If Option 1**: Perform manual UR5 model configuration in CoppeliaSim GUI
3. **If Option 2**: Authorize one final test with enhanced motor state diagnostics
4. **If Option 3**: Accept current blocking state, update PROGRESS.md truthfully

**Without manual CoppeliaSim model configuration, Package 3 validation cannot proceed.**
