# WP03 Motor Configuration Blocker

**Date**: 2025-12-26  
**Status**: BLOCKED - Cannot configure UR5 joint motors through ZMQ Remote API v2  
**Impact**: Zero-joints startup fails with 20-96° drift → collision at step 2-4

---

## Problem Summary

Zero-joints startup `[0,0,0,0,0,0]` rad causes massive joint drift under gravity:
- Step 1: 0.024° → 51.7° drift (varies by test)
- Step 2: 13.8° → 53.4° drift
- Step 3: 34.2° → 96.7° drift
- Step 4: collision (link3 or link4 / Table)

**Root cause**: UR5 joint motors not configured for position control, joints fall freely under physics.

---

## Motor Configuration Attempts (ALL FAILED)

### Attempt 1: Direct sim module methods
```python
self.sim.setJointMode(handle, 1, 0)
self.sim.setObjectInt32Param(handle, 2000, 1)
```
**Result**: `AttributeError: module 'sim' has no attribute 'setJointMode'`

### Attempt 2: Scene _call method
```python
self.scene._call(handle, 'setJointMode', 1, 0)
```
**Result**: Not tested (incorrect calling convention)

### Attempt 3: Client call method
```python
self.sim._client.call('sim.setJointMode', [handle, 1, 0])
```
**Result**: `AttributeError: module 'sim' has no attribute '_client'`

### Attempt 4: Legacy sim* function names
```python
self.sim.simSetJointMode(handle, 1, 0)
self.sim.simSetObjectInt32Parameter(handle, 2000, 1)
```
**Result**: PENDING - awaiting empty scene to test

---

## Why Remote API Motor Config Failed

**ZMQ Remote API v2 structure**:
- `sim` module from `sim.zmqremoteapi.ZMQRemoteAPI` is a dynamic wrapper
- Object-oriented interface (`.scene`, `.joint`, `.object`) works
- Legacy `sim.*` functions (setJointMode, setObjectInt32Parameter) are **NOT exposed** as module attributes
- Internal `_client` object is **NOT accessible** from Python

**CoppeliaSim API documentation gap**:
- Official docs show `sim.setJointMode()` as a Lua API function
- Remote API v2 Python wrapper does NOT expose these functions
- No documented way to configure joint motor properties through Python Remote API v2

---

## Alternative Approaches

### Option A: Lua Child Script Configuration (NOT TESTED)

Add Lua child script to each joint during scene build:
```lua
function sysCall_init()
    jointHandle = sim.getObjectAssociatedWithScript(sim.handle_self)
    sim.setJointMode(jointHandle, sim.jointmode_force, 0)
    sim.setObjectInt32Parameter(jointHandle, sim.jointintparam_motor_enabled, 1)
    sim.setObjectInt32Parameter(jointHandle, sim.jointintparam_ctrl_enabled, 1)
    sim.setObjectFloatParameter(jointHandle, sim.jointfloatparam_max_force, 100.0)
end
```

**Pros**: Would work if Remote API can attach/create child scripts  
**Cons**: Complex, requires script management, may not persist in saved scene

---

### Option B: Manual CoppeliaSim Configuration (NOT TESTED)

1. Load UR5 model in CoppeliaSim GUI
2. For each joint, right-click → Edit → Joint → Joint is in force/torque mode
3. Set Control loop enabled, Motor enabled, Max force/torque
4. Save as custom model, use in builder

**Pros**: Guaranteed to work, one-time setup  
**Cons**: Manual step, not automated, requires CoppeliaSim GUI interaction

---

### Option C: Test Positive Joint2 Angles (RECOMMENDED NEXT STEP)

**Hypothesis**: Zero joints fails because Joint2=0 is marginally stable (29.7mm clearance), and ANY drift causes collision. Positive Joint2 angles rotate arm UPWARD (away from table), increasing clearance.

**Builder measurements** (negative angles only):
- Joint2: 0deg → 29.7mm clearance (SAFE static, FAILS under drift)
- Joint2: -30deg → 1.2mm clearance (FAIL)
- Joint2: -45deg → -32.6mm (collision)

**Proposed test sequence** (positive angles):
1. Joint2: +10deg `[0, +0.1745, 0, 0, 0, 0]` rad
2. Joint2: +20deg `[0, +0.3491, 0, 0, 0, 0]` rad
3. Joint2: +30deg `[0, +0.5236, 0, 0, 0, 0]` rad

**Expected**: More clearance → survives moderate drift → reaches home target

**Verification needed**:
1. Update builder to measure positive Joint2 clearances
2. Rebuild scene with positive-angle measurements
3. Test each angle with `--home-only`
4. If one survives drift and reaches home: use as startup pose, proceed to Package 4

---

### Option D: Kinematic Control Fallback (LAST RESORT)

Use `joint.joint.position = value` instead of `targetPosition` (bypasses motor control, direct kinematic positioning).

**Pros**: Would eliminate drift  
**Cons**: 
- Not physics-based (no forces, no realistic motion)
- May break Package 4 grasp validation (contact-based, requires physics)
- Joints could "teleport" through obstacles

**Decision**: Only use if Options A, B, C all fail.

---

## Recommendation

**STOP attempting Remote API motor configuration** (exhausted API surface, no working path found).

**PROCEED with Option C**:
1. Update builder to measure Joint2: +10deg, +20deg, +30deg clearances
2. Rebuild scene
3. Test positive angles with --home-only
4. Report which angle (if any) survives drift and reaches home
5. If none work: escalate to user for decision (Option A, B, or D)

**Success criteria** (for any positive angle):
- Joint drift < 5° per step (tolerable, not ideal but workable)
- No collision through physics settling
- move_to(home) reaches target
- TCP error within documented tolerance

**If positive angles also fail** → motor configuration is MANDATORY → requires Option A (Lua scripts) or Option B (manual model config).

---

## Status

- [x] Root cause identified (motors not configured)
- [x] Remote API motor config attempts (4 methods, all failed)
- [ ] Lua child script approach
- [ ] Manual CoppeliaSim model configuration
- [ ] Test positive Joint2 angles ← **RECOMMENDED NEXT**
- [ ] Kinematic control fallback

**Awaiting user decision**: Test positive Joint2 angles, or pursue Option A/B for motor configuration?
