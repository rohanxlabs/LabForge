# WP03 Motor Configuration Fix Status — Historical

> **Superseded status and procedure.** This report preserves earlier motor-configuration attempts and proposed steps. Do not treat the old “fix applied” wording or suggested physical values as validated. Current evidence and gates are in [BASELINE_CLOSEOUT_STAGE_0.4.md](BASELINE_CLOSEOUT_STAGE_0.4.md).

**Date**: 2025-12-25  
**Issue**: Zero-joints startup causes massive joint drift (up to 96.7° by step 3) → collision  
**Root cause**: UR5 joint motors not configured for position control in loaded scene

---

## Fix Applied

**Location**: `src/pick_and_place.py`, `Cell.build()` method (after line ~390)

**Changes**:
Added motor configuration immediately after loading UR5 joints:

```python
# Configure joints for motor control (force/torque mode with position control)
print("[scene-build] Configuring UR5 joint motors for position control")
for idx, joint in enumerate(self.joints):
    handle = int(joint.handle)
    try:
        # Set joint to force/torque mode (1) and enable position control
        self.sim.setJointMode(handle, 1, 0)  # mode=1 (force/torque), options=0
        self.sim.setObjectInt32Param(handle, 2000, 1)  # sim_jointintparam_motor_enabled
        self.sim.setObjectInt32Param(handle, 2001, 1)  # sim_jointintparam_ctrl_enabled  
        self.sim.setObjectFloatParam(handle, 2004, 100.0)  # sim_jointfloatparam_max_force (100 N or Nm)
        print(f"[scene-build] joint{idx} handle={handle}: motor configured for position control")
    except Exception as e:
        print(f"[scene-build] joint{idx} handle={handle}: motor config WARNING: {e}")
```

**CoppeliaSim API constants used**:
- `sim.setJointMode(handle, 1, 0)`: Force/torque mode (dynamic joint)
- Parameter 2000: `sim_jointintparam_motor_enabled` = 1 (enable motor)
- Parameter 2001: `sim_jointintparam_ctrl_enabled` = 1 (enable control loop)
- Parameter 2004: `sim_jointfloatparam_max_force` = 100.0 N/Nm (UR5 reasonable default)

---

## Next Steps (AWAITING USER ACTION)

### 1. Rebuild Scene

**Required**:
1. Open CoppeliaSim Edu 4.11
2. Create a **completely empty scene** (File → New Scene or Ctrl+N)
3. **Verify scene is empty** (no objects in scene hierarchy)
4. Run:
   ```powershell
   cd e:\Projects\LabForge
   .\.venv\Scripts\python.exe -m src.pick_and_place --build-scene
   ```
5. Wait for "Built and saved the LabForge scene to..." message
6. Close CoppeliaSim (scene is saved to `simulation/scenes/LabForge.ttt`)

**Expected console output during build**:
```
[scene-build] Configuring UR5 joint motors for position control
[scene-build] joint0 handle=18: motor configured for position control
[scene-build] joint1 handle=21: motor configured for position control
[scene-build] joint2 handle=24: motor configured for position control
[scene-build] joint3 handle=27: motor configured for position control
[scene-build] joint4 handle=30: motor configured for position control
[scene-build] joint5 handle=32: motor configured for position control
...
Built and saved the LabForge scene to simulation/scenes/LabForge.ttt
```

If any joint shows "WARNING" instead of "motor configured", **report the error** before proceeding.

---

### 2. Test Zero-Joints with Motor Control Enabled

**After** successful scene rebuild, run:
```powershell
cd e:\Projects\LabForge
.\.venv\Scripts\python.exe -m src.pick_and_place --home-only --verbose-motion 2>&1 | Tee-Object -FilePath "results/wp03_motor_enabled_$(Get-Date -Format 'yyyyMMdd_HHmmss').log"
```

**Success criteria**:
- ✓ All 6 joints: drift < 0.01 rad (0.57°) per step
- ✓ No oscillation or multi-degree swings
- ✓ Collision checks active from step 1
- ✓ Zero link3/link4/table collisions through physics settling
- ✓ `move_to()` home target reached
- ✓ Home TCP error within documented tolerance (< 1 mm position, < 1° orientation)

**If test fails**:
- Check log for joint drift measurements at each step
- Report exact collision (which link, which step)
- Do NOT test positive Joint2 angles yet - wait for approval

---

### 3. Clean Up Diagnostic Code (AFTER test passes)

**Files to clean**:
- `src/pick_and_place.py`: Remove motor audit logging from `hold_joints_until_stable()` (lines ~630-720)
  - Keep only essential drift monitoring for production use
  - Remove "=== PRE-STEP MOTOR STATE AUDIT ===" block
  - Keep simple per-step drift reporting for validation

---

## Evidence Required

After successful test:
1. ✓ Build log showing motor configuration for all 6 joints
2. ✓ Test log showing:
   - Collision checks from step 1
   - Joint drift < 0.57° across all steps
   - No collision through settling
   - Home reached with acceptable TCP error
3. ✓ Scene file SHA256 (new hash after rebuild)
4. ✓ Git status (should show modified `src/pick_and_place.py` only, no config changes)

---

## Rollback Plan (if fix fails)

If motor configuration causes build errors or runtime failures:
1. Revert `src/pick_and_place.py` changes:
   ```powershell
   git checkout HEAD -- src/pick_and_place.py
   ```
2. Report exact error message and CoppeliaSim build version
3. Consider alternative approaches:
   - Kinematic control (not suitable for Package 4 grasp validation)
   - Scene-level Lua script configuration
   - Different UR5 model source with pre-configured motors

---

## Open Questions

1. **Are CoppeliaSim API constant values (2000, 2001, 2004) correct for Edu 4.11?**  
   These are documented legacy constants; Remote API v2 may use different identifiers.

2. **Is 100 N/Nm a reasonable max force for UR5 joints?**  
   UR5 joint torque limits vary by joint (28-150 Nm); 100 Nm is conservative for all joints.

3. **Should motor config be applied at build time or runtime?**  
   Current fix: build time (scene-level configuration, permanent in saved `.ttt`)  
   Alternative: runtime in `bind()` or `initialize_runtime_motion()` (not tested yet)

---

## Status

- [x] Root cause diagnosed (motors not enabled/configured)
- [x] Fix implemented in scene builder
- [ ] Scene rebuilt with motor configuration ← **BLOCKED on user action**
- [ ] Zero-joints test with motors enabled
- [ ] Diagnostic code cleanup
- [ ] Package 3 validation complete
- [ ] PROGRESS.md updated truthfully
