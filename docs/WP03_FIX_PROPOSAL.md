# WP03 Fix Proposal: Enable UR5 Joint Motor Control

**Date**: 2025-12-25  
**Root cause**: CoppeliaSim UR5 joint motors not enabled or not in correct control mode  
**Reference**: `docs/WP03_ROOT_CAUSE_ANALYSIS.md`, `results/wp03_audit_root_cause_20261225_235840.log`

---

## Problem Summary

Zero-joints startup [0,0,0,0,0,0] rad causes massive joint drift (up to 99.3° in Joint2 by step 4) despite:
- ✓ Stepping mode enabled and working
- ✓ Deterministic simulation time progression
- ✓ Stable base mounting
- ✓ Code setting `joint.joint.targetPosition` correctly

**Root cause**: Remote API v2 property access `joint.joint.motorEnabled` fails for all 6 UR5 joints → motors either disabled or property name wrong → joints fall freely under gravity.

---

## CoppeliaSim Joint Control Background

CoppeliaSim joints have multiple control modes:
1. **Force/torque mode** (dynamic): Motor applies force to reach target position/velocity
2. **Passive mode** (kinematic): Joint moves freely, no motor control
3. **Inverse kinematics mode**: Controlled by IK group, not individual target
4. **Dependent mode**: Follows another joint

For position control via `targetPosition`, joints must be:
- In **force/torque mode** (not passive)
- Motor **enabled**
- Control loop **enabled** (PID control)
- Maximum force/torque **set to non-zero value**

---

## Investigation Steps Completed

### Step 1: Stepping/Synchronization ✓ VERIFIED WORKING

Evidence:
- `sim.self.setStepping(True)` called before `startSimulation()` ✓
- `sim.self.getStepping()` returned `True` ✓  
- Simulation time advances consistently: 2.55s, 1.85s, 1.85s, 1.85s per step ✓
- No ZMQ timeout or API errors ✓

**Conclusion**: Not the root cause.

### Step 2: Joint Motor State ✗ ROOT CAUSE IDENTIFIED

Evidence:
- All 6 joints report: `object has no attribute 'joint.motorEnabled'`
- Property access failures for: `motorEnabled`, `controlLoop`, `mode`, `maxForceOrTorque`
- Current code path: `joint.joint.targetPosition = float(value)` (writes target but motor doesn't respond)

**Findings**:
1. Remote API v2 object interface does **NOT** expose motor properties with names `motorEnabled`, `controlLoop`, `maxForceOrTorque`
2. Either property names are wrong OR properties are scene-level only (not runtime-accessible)
3. UR5 model from CoppeliaSim library may have joints in passive/kinematic mode by default

### Step 3: Base Mounting ✓ VERIFIED STABLE

Evidence:
- Link1 pose stable at `[-2.08e-08, -0.15, 0.785]` m ✓
- No base drift observed across steps ✓

**Conclusion**: Not the root cause.

---

## Proposed Fix Options

### Option A: Find Correct Remote API v2 Property Names (PREFERRED IF POSSIBLE)

**Hypothesis**: Motor properties exist but use different names than v1 API.

**Investigation needed**:
1. Check CoppeliaSim Remote API v2 documentation for joint motor properties
2. Try alternative property names:
   - `joint.joint.dynCtrlMode` or `joint.joint.controlMode`
   - `joint.joint.targetForce` or `joint.joint.force`
   - `joint.joint.motorLock` or `joint.joint.motorMode`
3. If found, enable motors at runtime in `Cell.bind()` or before first `command()`

**Pros**:
- No scene rebuild required
- Runtime control over motor state
- Faster iteration

**Cons**:
- May not work if UR5 library model has passive joints by default
- Property names may not be exposed through object interface

---

### Option B: Configure Motors in Scene Builder (LIKELY REQUIRED)

**Hypothesis**: UR5 library model has joints in passive mode; must be changed during scene build.

**Investigation needed**:
1. After loading UR5 model in `Cell.build()`, explicitly configure each joint:
   ```python
   for joint in self.joints:
       joint.joint.position = 0.0  # Already done
       # ADD: Enable motor and set control mode
       joint.joint.???MotorEnabled = True  # Property name TBD
       joint.joint.???ControlMode = ???ForceMode  # Property name TBD
       joint.joint.???MaxForce = 100.0  # Reasonable default for UR5
   ```
2. Rebuild scene with motor configuration
3. Test zero-joints startup again

**Pros**:
- Scene-level config is permanent
- More explicit control over motor parameters
- Matches CoppeliaSim best practice (configure once at build time)

**Cons**:
- Requires scene rebuild and re-test
- Must find correct property names first

---

### Option C: Use Alternative Control Method

**Hypothesis**: `targetPosition` requires force/torque mode; use `position` directly for kinematic control.

**Investigation needed**:
1. Instead of `joint.joint.targetPosition = value`, try `joint.joint.position = value`
2. This bypasses motor control and directly sets joint angle (kinematic mode)
3. Test zero-joints startup

**Pros**:
- Simpler - no motor config needed
- May work immediately with existing code

**Cons**:
- Kinematic control ignores physics (may cause unrealistic motion or penetration)
- Not suitable for contact-based grasp validation (Package 4)
- May fail collision checks if joints "teleport" through obstacles

**Decision**: Only use if Options A/B fail. Package 4 (grasp with relative-pose drift check) requires physics-based motor control.

---

## Recommended Action Plan

### Phase 1: Property Name Investigation (1 attempt)

1. **Search CoppeliaSim documentation** for Remote API v2 joint motor properties
2. **Check UR5 model source** (if accessible) for joint configuration
3. **Try common property name variations**:
   ```python
   # In audit code, try:
   joint.joint.dynCtrlMode
   joint.joint.controlMode  
   joint.joint.motorMode
   joint.joint.targetForce
   joint.joint.force
   ```
4. **Report findings** to user before modifying builder

**Time estimate**: 15 minutes investigation + 5 minutes test run

---

### Phase 2: Scene Builder Motor Configuration (if Phase 1 fails)

1. **Update `Cell.build()`** to enable motors after loading UR5 model
2. **Use discovered property names** from Phase 1 OR fallback to scene scripting
3. **Rebuild scene** from empty CoppeliaSim scene
4. **Re-run zero-joints --home-only** test
5. **Verify**:
   - Joint drift < 0.01 rad (0.57°) across all steps
   - No oscillation or gravity-driven motion
   - Collision-free hold for 10+ steps

**Time estimate**: 10 minutes code + 5 minutes rebuild + 5 minutes test

---

### Phase 3: Fallback to Kinematic Control (ONLY if Phases 1-2 fail)

1. **Change `Cell.command()`** to use `joint.joint.position` instead of `targetPosition`
2. **Document limitation**: Physics-based grasp validation may not work
3. **Re-test Package 3** (path check only, defer grasp)

**Time estimate**: 5 minutes code + 5 minutes test

---

## Success Criteria

After fix applied, zero-joints startup must show:
- ✓ Stepping enabled: `True`
- ✓ All 6 joints: drift < 0.01 rad (0.57°) per step
- ✓ No oscillation or runaway motion
- ✓ Collision-free hold for 10+ consecutive steps
- ✓ Measured joint positions match commanded targets within tolerance

**Gate**: Only after success → clean up audit code → commit → proceed to Package 4.

---

## Open Questions for User

1. **Should I investigate property names (Phase 1) now, or rebuild scene with explicit motor config (Phase 2 directly)?**
2. **Is kinematic control (Option C) acceptable if motor control fails, or is physics-based grasp validation mandatory?**
3. **What is the maximum acceptable joint drift during static hold?** (Current proposal: 0.01 rad = 0.57°)

---

## Files Modified (Diagnostic Only - Revert Before Final Run)

- `src/pick_and_place.py`: Added audit logging in `hold_joints_until_stable()` (line ~618)
  - Pre-step motor/stepping/base audit
  - Per-step timing (wall vs sim time)
  - Per-step joint drift measurement
  - **Cleanup required**: Remove all audit logging before Package 3 validation

**Diagnostic code preserved for investigation only. Do not commit.**

---

## Next Actions (AWAITING USER DECISION)

1. ☐ User approves investigation approach (Phase 1, 2, or 3?)
2. ☐ Investigate CoppeliaSim motor property names
3. ☐ Update scene builder if needed
4. ☐ Rebuild scene
5. ☐ Re-test zero-joints startup
6. ☐ Clean up audit code
7. ☐ Run final Package 3 validation
8. ☐ Commit with truthful PROGRESS.md update
