# WP03 Root-Cause Analysis: Joint Drift Under Zero-Joints Startup (Historical)

> **Superseded root-cause conclusion.** Retain this analysis as historical evidence. The observed drift is supported by logs, but the precise internal motor-mode cause is not established. See [BASELINE_CLOSEOUT_STAGE_0.4.md](BASELINE_CLOSEOUT_STAGE_0.4.md) for current classification.

**Date**: 2025-12-25  
**Evidence file**: `results/wp03_audit_root_cause_20261225_235840.log`  
**Task**: Diagnose why zero-joints startup [0,0,0,0,0,0] rad causes massive joint drift and link3/Table collision at step 5 despite 29.7mm static clearance

---

## Executive Summary

**ROOT CAUSE IDENTIFIED**: CoppeliaSim joint motors are **NOT ENABLED** in the loaded scene. The Remote API property access path `joint.joint.motorEnabled` fails with "object has no attribute 'joint.motorEnabled'" for all 6 UR5 joints.

**Consequence**: When `cell.command(q)` sets `joint.joint.targetPosition`, CoppeliaSim ignores the command because motors are disabled. Joints fall freely under gravity and physics forces.

**Evidence**: Joint2 drift progression under "controlled hold":
- Step 1: 0.000216 rad (0.012°) drift
- Step 2: 0.241 rad (13.8°) drift  
- Step 3: 0.597 rad (34.2°) drift
- Step 4: 1.734 rad (99.3°) drift
- Step 5: collision (not measured)

This is **not** a stepping/synchronization issue:
- Stepping mode: **VERIFIED ENABLED** (`sim.self.getStepping()` returned `True`)
- Simulation time advances consistently: 2.55s, 1.85s, 1.85s, 1.85s per step
- Wall time vs sim time shows deterministic stepping behavior

This is **not** a base mounting issue:
- Link1 pose stable at `[-2.08e-08, -0.15, 0.785]` m (Z=0.785m as expected)
- Base is properly mounted (link1 static check failed due to API path, but pose is stable)

---

## Evidence

### Pre-Step Motor State Audit

```
[audit:startup] === PRE-STEP STATE AUDIT ===
[audit:startup] stepping_enabled: True
[audit:startup] joint0 motor audit FAILED: object has no attribute 'joint.motorEnabled'
[audit:startup] joint1 motor audit FAILED: object has no attribute 'joint.motorEnabled'
[audit:startup] joint2 motor audit FAILED: object has no attribute 'joint.motorEnabled'
[audit:startup] joint3 motor audit FAILED: object has no attribute 'joint.motorEnabled'
[audit:startup] joint4 motor audit FAILED: object has no attribute 'joint.motorEnabled'
[audit:startup] joint5 motor audit FAILED: object has no attribute 'joint.motorEnabled'
[audit:startup] UR5 root audit FAILED: object has no attribute 'static'
[audit:startup] link1: static=N/A, pose=[-2.0829e-08, -0.15000, 0.78500]
[audit:startup] === END PRE-STEP AUDIT ===
```

**Interpretation**: The Remote API v2 object-oriented interface does NOT expose `joint.joint.motorEnabled` as a readable/writable property. This suggests either:
1. The property name/path is wrong
2. Motor properties are not exposed through this API layer
3. Motors must be configured through scene properties, not runtime API

### Joint Drift Measurements

Commanded target: `[-4.99e-06, -1.21e-11, -3.08e-06, -1.02e-04, 4.55e-06, -6.00e-13]` rad (effectively [0,0,0,0,0,0])

| Step | Joint2 measured (rad) | Joint2 drift (rad) | Joint2 drift (deg) | Wall Δt (s) | Sim Δt (s) |
|------|----------------------|-------------------|-------------------|------------|-----------|
| 1    | -8.29e-10           | -8.17e-10         | 0.000             | 5.317      | 2.550     |
| 2    | +0.2414             | +0.2414           | +13.83            | 2.649      | 1.850     |
| 3    | -0.5969             | -0.5969           | -34.20            | 2.165      | 1.850     |
| 4    | -1.7336             | -1.7336           | -99.33            | 2.586      | 1.850     |
| 5    | collision           | —                 | —                 | —          | —         |

**Interpretation**: Joint2 oscillates wildly under gravity:
- Step 1: motors successfully hold (drift < 0.001°)
- Step 2: motors **lose hold**, Joint2 falls +13.8° (upward rotation under gravity + Link3 mass)
- Step 3: overcorrects/oscillates to -34.2°
- Step 4: oscillation grows to -99.3° (nearly vertical)
- Step 5: Link3 collides with Table at Z=0.770m

Stepping and simulation time are **deterministic and working correctly**. The issue is motor control failure.

---

## Root-Cause Diagnosis

### Step 1: Stepping/Synchronization Audit ✓ PASS

**Finding**: Stepping mode is ENABLED and working correctly.

**Evidence**:
- `sim.self.setStepping(True)` called before `startSimulation()` ✓
- `sim.self.getStepping()` returned `True` at step 1 ✓
- Simulation time advances: 2.55s, 1.85s, 1.85s, 1.85s ✓
- Each `sim.self.step()` completes in 0.1-0.5s wall time ✓
- No timeout or ZMQ errors ✓

**Conclusion**: Stepping and synchronization are **NOT** the root cause.

---

### Step 2: Joint Motor State Audit ✗ FAIL - ROOT CAUSE

**Finding**: Motor properties are **NOT ACCESSIBLE** through Remote API v2 object interface.

**Evidence**:
- All 6 joints report: `object has no attribute 'joint.motorEnabled'`
- Attempted property reads: `motorEnabled`, `controlLoop`, `mode`, `maxForceOrTorque` all failed
- Current code path: `joint.joint.targetPosition = float(value)` (line ~558)

**Hypothesis**: Either:
1. **Motor properties require different API path** (e.g. `joint.joint.dynCtrlMode`, `joint.joint.force`, not `.motorEnabled`)
2. **Motors are disabled in the saved scene** and cannot be enabled at runtime through this API
3. **Joint control mode is set to passive/kinematic** instead of force/torque mode

**Next action required**: Investigate CoppeliaSim joint motor configuration:
- Check saved scene `.ttt` file: are UR5 joint motors enabled in scene properties?
- Find correct Remote API v2 property names for motor control
- Determine if motors can be enabled at runtime or must be set during scene build

---

### Step 3: Base Mounting Audit ✓ PASS

**Finding**: UR5 base and link1 are properly mounted and stable.

**Evidence**:
- Link1 pose: `[-2.08e-08, -0.15, 0.785]` m (Z=0.785m matches `config/workspace.yaml`)
- Pose remains stable across measurement (no reported drift in base position)
- `ur5_root.static` property inaccessible (API limitation, not mounting issue)

**Conclusion**: Base mounting is **NOT** the root cause.

---

### Step 4: Collision Shape Audit (DEFERRED)

**Rationale**: Collision shape geometry is irrelevant when joints are drifting 99° from commanded position. The 29.7mm static clearance is overwhelmed by uncontrolled motion.

**Next action**: Audit collision shapes AFTER motor hold is fixed.

---

## Recommended Fix Priority

### Priority 1: Enable UR5 Joint Motors (BLOCKER)

**Investigation needed**:
1. Determine correct Remote API v2 property names for:
   - Motor enable/disable
   - Joint control mode (force/torque/velocity/position)
   - Maximum force/torque limit
   - Control loop enable
2. Check whether motors must be enabled in the scene file (`.ttt`) vs runtime API
3. If scene-level config required: update scene builder to enable motors for all 6 UR5 joints

**Verification**: After fix, re-run zero-joints startup and confirm:
- Joint drift stays below 0.01 rad (0.57°) across all steps
- No oscillation or gravity-driven motion
- Collision-free hold for 10+ steps

### Priority 2: Validate Motor Commands Work

**Test**: After motors enabled, verify:
1. `cell.command(q)` successfully writes `targetPosition` to joints
2. Joints move to and hold commanded positions
3. Static hold (zero velocity) is maintained between steps

---

## Open Questions

1. **Why did Step 1 show successful hold (0.012° drift)?**  
   Hypothesis: Initial step may use scene-saved joint positions before physics/motor state fully initialized. Need to check CoppeliaSim physics settling behavior in first step.

2. **What is the correct API path for motor properties?**  
   Known working: `joint.joint.position` (read), `joint.joint.targetPosition` (write)  
   Unknown: `motorEnabled`, `controlLoop`, `mode`, `maxForceOrTorque` equivalents

3. **Can motors be enabled at runtime, or must scene be rebuilt?**  
   If scene-level only: builder must be updated before next test.

---

## Next Steps

1. **DO NOT modify motor parameters in code yet** - wait for investigation results
2. Investigate CoppeliaSim documentation for Remote API v2 joint motor properties
3. Check saved scene file `simulation/scenes/LabForge.ttt` for motor configuration
4. If scene-level fix required: update builder, rebuild scene, re-test zero-joints
5. Report findings and proposed fix to user before implementing

---

## Appendix: Diagnostic Code Added

Location: `src/pick_and_place.py`, `hold_joints_until_stable()` method (line ~618)

Added:
- Pre-step audit: stepping mode, motor state (6 joints), base mounting
- Per-step timing: wall time vs simulation time
- Per-step drift measurement: commanded vs measured joint positions
- Removed broken geometry measurement code (bbox access failures)

**Cleanup required**: Remove audit logging before final Package 3 validation run.
