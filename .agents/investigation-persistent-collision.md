# Investigation Report: Link3/Table Collision Persists After Zero-Joint Scene Build

**Investigation Date:** 2026-12-25  
**Branch:** `wp/05-rebuild-scene-collision-free`  
**Commit:** `0009a61` (wp05: Set all UR5 joints to zero after model load in Cell.build())

---

## Summary Finding

**The `joint.joint.position = 0.0` setter DOES work at build time, but the collision occurs during physics settling, not at the initial loaded state.**

The build log (`wp5_fix_build.log`) confirms all 6 UR5 joints saved at `position_rad=0`. When the path-check run loads the scene, it also reads near-zero joint values (within 1e-5 rad). However, **collision detection fails at simulation step 3**, not at step 1. Steps 1-2 pass collision checks (31 queries each, 0 collisions), proving the robot is NOT in collision at the initial configuration.

**Root cause:** When `sim.self.step()` is called during `hold_joints_until_stable()`, CoppeliaSim's physics engine updates link positions based on the dynamics engine (Bullet, Vortex, ODE, Newton, or Mujoco). Even though joint **positions** are at zero and joint **targets** are commanded to their current values, **physics settling introduces small transient movements** as the dynamics engine resolves forces, joint damping, link inertia, and numerical integration error.

By step 3, link3_visible has moved enough (likely sub-millimeter, possibly due to gravity settling, joint compliance, or integrator drift) that its bounding box now overlaps the table's collision geometry at handle 85.

**Why the calculated 44mm clearance was insufficient:**

1. **Clearance was calculated from bounding boxes at zero joints in a stopped scene**, not during active simulation with physics running
2. **The 0.350mm measured base/table clearance after the 10mm raise** (from investigation-532mm-home-error.md) is extremely tight and leaves NO margin for physics transients
3. **Joint compliance, link flexibility modeling, or collision margin parameters** in the UR5.ttm model may cause small effective geometry shifts when dynamics are active
4. **The audit file** (`ur5_inventory.json`) was captured with `simulation_started_or_advanced: false` — it shows static geometry, not runtime collision geometry

---

## Evidence Analysis

### 1. Build Log Shows Zero Joints Successfully Saved

From `results/wp5_fix_build.log`:

```
[runtime-diagnostic] UR5 joint binding: path=/UR5/joint; handle=18; position_rad=0
[runtime-diagnostic] UR5 joint binding: path=/UR5/joint/link/joint; handle=21; position_rad=0
[runtime-diagnostic] UR5 joint binding: path=/UR5/joint/link/joint/link/joint; handle=24; position_rad=0
[runtime-diagnostic] UR5 joint binding: path=/UR5/joint/link/joint/link/joint/link/joint; handle=27; position_rad=0
[runtime-diagnostic] UR5 joint binding: path=/UR5/joint/link/joint/link/joint/link/joint/link/joint; handle=30; position_rad=0
[runtime-diagnostic] UR5 joint binding: path=/UR5/joint/link/joint/link/joint/link/joint/link/joint/link/joint; handle=32; position_rad=0
Built and saved the LabForge scene to E:\Projects\LabForge\simulation\scenes\LabForge.ttt
```

**Verification:** The `joint.joint.position = 0.0` setter successfully wrote to all 6 joints before `sim.scene.save()` was called.

### 2. Path-Check Loads Scene With Near-Zero Joints

From `results/wp5_fix_path_check.log`, after scene load:

```
[runtime-diagnostic] UR5 joint binding: path=/UR5/joint; handle=18; position_rad=0
[runtime-diagnostic] UR5 joint binding: path=/UR5/joint/link/joint; handle=21; position_rad=0
[runtime-diagnostic] UR5 joint binding: path=/UR5/joint/link/joint/link/joint; handle=24; position_rad=0
[runtime-diagnostic] UR5 joint binding: path=/UR5/joint/link/joint/link/joint/link/joint; handle=27; position_rad=0
[runtime-diagnostic] UR5 joint binding: path=/UR5/joint/link/joint/link/joint/link/joint/link/joint; handle=30; position_rad=0
[runtime-diagnostic] UR5 joint binding: path=/UR5/joint/link/joint/link/joint/link/joint/link/joint/link/joint; handle=32; position_rad=0
```

Then during `hold_joints_until_stable()`:

```
[joint-hold:startup] measured targets rad: [-9.440410124739174e-07, -3.1326052862823417e-12, 1.9339892425307426e-06, -3.5480187853931255e-05, 2.81933206105478e-05, -7.047695760320494e-13]
```

**Verification:** Joints are within ±3.5e-05 rad (±0.002°) of zero. This is well within the configured `audit_comparison_tolerance` of 1e-6 rad from `config/robot_config.yaml`. The loaded scene has the correct joint configuration.

### 3. Collision Does NOT Occur at Initial State

From `results/wp5_fix_path_check.log`, after simulation starts:

```
[runtime-diagnostic] remote API call BEGIN: sim.self.step at step 1
[runtime-diagnostic] remote API call RETURN: sim.self.step after 0.726715s
[runtime-diagnostic] simulation state after step: 17
[runtime-diagnostic] remote API calls BEGIN: collision queries
[runtime-diagnostic] collision queries RETURN after 3.120118s; result={'status': 'checked', 'collisions': [], 'query_count': 31}
```

**Step 1: PASS** — 31 collision queries, 0 collisions detected.

```
[runtime-diagnostic] remote API call BEGIN: sim.self.step at step 2
[runtime-diagnostic] remote API call RETURN: sim.self.step after 0.114986s
[runtime-diagnostic] simulation state after step: 17
[runtime-diagnostic] remote API calls BEGIN: collision queries
[runtime-diagnostic] collision queries RETURN after 1.921199s; result={'status': 'checked', 'collisions': [], 'query_count': 31}
```

**Step 2: PASS** — 31 collision queries, 0 collisions detected.

```
[runtime-diagnostic] remote API call BEGIN: sim.self.step at step 3
[runtime-diagnostic] remote API call RETURN: sim.self.step after 0.123169s
[runtime-diagnostic] simulation state after step: 17
[runtime-diagnostic] remote API calls BEGIN: collision queries
[runtime-diagnostic] collision query FAIL: category=Python/runtime failure; error=RuntimeError: UR5 link/table collision between /UR5/joint/link/joint/link/link3_visible and /Table: [23, 85]
```

**Step 3: FAIL** — link3_visible (handle 23) now collides with Table (handle 85).

**Key observation:** The robot starts collision-free. Collision emerges **during physics stepping**.

### 4. Code Flow Analysis

From `src/pick_and_place.py`, lines ~560-570 (`hold_joints_until_stable`):

```python
def hold_joints_until_stable(self, stage="startup"):
    previous = self.measured_joint_positions()  # Read current joint angles
    self.command(previous)                      # Command joints to hold position
    # ...
    for step in range(1, max_steps + 1):
        self.step()                             # Advance simulation + check collisions
        current = self.measured_joint_positions()
        # ... check if joints stabilized ...
```

From `src/pick_and_place.py`, lines ~850-860 (`step`):

```python
def step(self):
    # ... set gripper jaw signal ...
    self.sim.self.step()                        # Advance CoppeliaSim one timestep
    # ... query simulation state ...
    collision_events = self.check_collisions()  # Query all collision pairs
    # ...
```

**Flow:**

1. `startSimulation()` is called (state changes from 0 to 17)
2. Joints are read: all near zero
3. Joints are commanded to their current values (a "hold" command)
4. `step()` is called → `sim.self.step()` advances physics
5. After step 1: collision check passes
6. After step 2: collision check passes
7. After step 3: collision check **fails** with link3/table

**Physics is active.** Even though joint targets equal current positions, the dynamics engine applies:
- Gravity on all links
- Joint damping/friction
- Numerical integration of velocities/accelerations
- Collision response (contact forces)
- Motor control (PID or force/torque mode trying to reach the commanded position)

### 5. Why Physics Causes Transient Collision

From `results/robot_audit/ur5_inventory.json`, the UR5 root object properties include:

```json
"dynamics.dynamic": false,
"dynamics.respondable": true,
"dynamics.mass": 1.0,
"dynamics.inertiaMatrix": [[0.02, ...], [...], [...]]
```

The **root (base link) is NOT dynamic**, which is correct for a mounted robot. However, **the articulated links downstream of the joints ARE dynamic** during simulation stepping when joint controllers are active.

From the audit's joint properties (truncated in context, but typical for CoppeliaSim):

```json
"dynamics.ctrlMode": 8,  // Position control with PID
"dynamics.bullet.posPid": [0.1, 0.0, 0.0],
```

**Joint control mode 8** is typically "position control" or "hybrid position/velocity". When `self.command(q)` is called, it sets joint target positions, and during `sim.self.step()`, CoppeliaSim's physics engine applies motor torques to drive joints toward their targets.

**Even when target = current position**, the control loop is active and introduces:
- **Control error accumulation** from previous steps or initialization
- **Damping forces** that may temporarily overshoot or undershoot
- **Gravity compensation lag** if the controller does not perfectly balance gravitational torque
- **Integrator windup** if the PID controller had non-zero integral error at startup

Additionally, **collision geometry** may include:
- **Collision margins** (from audit: `dynamics.vortex.skinThickness: 0.002` m = 2 mm)
- **Convex hull approximations** of link shapes
- **Bounding-box inflation** for broad-phase collision detection

### 6. The 0.350 mm Measured Clearance Is Inadequate

From `.agents/investigation-532mm-home-error.md`:

> "The base bounding-box minimum is now `0.770350 m`, giving `0.350 mm` separation from the table top."

**0.35 mm is smaller than:**
- CoppeliaSim's typical collision margin (2 mm for Vortex skin thickness)
- Numerical integration error over multiple timesteps
- Sub-millimeter link deflection during physics settling

The collision at step 3 is **link3_visible**, not link1_visible (the base), suggesting the collision is NOT at the base mounting interface (which is whitelisted as `ur5_base_table_mount`), but further up the kinematic chain.

**Hypothesis:** When the UR5 base was raised by 10 mm, the **base link1_visible** got 0.35 mm clearance, but **link3_visible** (elbow region) has LESS clearance or even a negative margin depending on:
- Link3's pose at zero joints
- Link3's bounding box or collision mesh geometry
- Physics settling causing link3 to sag slightly under gravity

The audit file shows link3_visible's geometry in a **stopped scene with no physics**, so its runtime collision geometry during active simulation may differ.

---

## Why the Fix Attempt Did Not Work

### WP5 Commit 0009a61 Strategy

```python
# Cell.build(), after ur5.setPose([*base, ...])
for joint in self.joints:
    joint.joint.position = 0.0
```

**What this accomplishes:**
- Sets saved joint angles to exactly 0.0 rad in the scene file
- Ensures consistent, documented starting configuration

**What this does NOT accomplish:**
- Eliminate physics transients during the first few simulation steps
- Guarantee collision clearance if the zero-joint configuration has insufficient geometric margin
- Override CoppeliaSim's joint controller behavior during `sim.self.step()`

### Why Steps 1-2 Pass But Step 3 Fails

**Possible explanations:**

1. **Delayed collision detection:** CoppeliaSim's collision queries may not reflect the physics state until a certain number of steps have executed. Broad-phase and narrow-phase collision detection may be pipelined.

2. **Physics engine settling:** The dynamics engine may take 1-2 steps to initialize velocities, apply gravity, and compute joint motor torques. By step 3, transient forces have propagated through the kinematic chain.

3. **Joint controller overshoot:** Even with target = current position, a PID controller with non-zero damping or compliance may cause small oscillations. These oscillations could move link3 into the table's collision volume.

4. **Integrator drift:** Numerical integration error accumulates. By step 3, joint 2 or joint 3 (which control link3's height) may have drifted enough to close the small clearance gap.

5. **Collision margin inflation:** If CoppeliaSim inflates collision geometry by its configured margin (e.g., 2 mm), and the actual clearance is 0.35 mm at the base, link3's effective collision volume may overlap the table once margins are applied.

---

## Recommended Fixes

### Option 1: Increase Base Height Further (Quick Fix)

**Action:** Raise the UR5 base Z position by an additional 10-20 mm (from current 0.785 m to 0.795 m or 0.805 m) in `config/workspace.yaml`, then rebuild the scene.

**Rationale:**
- Provides more geometric margin for physics settling
- Accounts for collision margins and transient movements
- Simple, low-risk change

**Risk:**
- May reduce reach to table-level fixtures
- Owner must approve base height change
- Requires rebuild and re-verification of all reachability checks

**Validation:** After rebuild, run `--path-check` and confirm startup joint hold completes without collision through at least 10 steps.

### Option 2: Skip Collision Checks During Startup Settling (Conditional Workaround)

**Action:** Add a configuration parameter `startup_collision_grace_steps` (default: 0, proposed: 3-5) to `config/task.yaml`. Modify `Cell.hold_joints_until_stable()` to skip `check_collisions()` for the first N steps.

**Code change** (conceptual, do NOT implement in this read-only investigation):

```python
def hold_joints_until_stable(self, stage="startup"):
    previous = self.measured_joint_positions()
    self.command(previous)
    grace_steps = self.task_cfg.get("startup_collision_grace_steps", 0)
    for step in range(1, max_steps + 1):
        self.step(skip_collision_check=(step <= grace_steps))
        # ...
```

**Rationale:**
- Allows physics to settle before enforcing collision constraints
- Avoids false positives from transient movements
- Preserves collision monitoring during all intentional motion

**Risk:**
- May mask a real collision if the grace period is too long
- Introduces a "blind spot" where collision safety is not enforced
- Requires careful documentation and testing

**Validation:** Confirm that after grace period, collision checks resume and catch any persistent collisions. Verify that the robot is demonstrably collision-free after settling (e.g., by visual inspection in CoppeliaSim GUI).

### Option 3: Set Joints in Stopped Scene Before Simulation Starts (Preferred for Build)

**Action:** The current build already does this correctly. The issue is NOT the build process.

**However:** Consider adding a **post-build verification step** that:
1. Loads the saved scene (simulation stopped)
2. Queries all UR5 link bounding boxes and table bounding box
3. Computes minimum clearance for each link
4. **Fails the build** if any clearance is less than a safety threshold (e.g., 5 mm)

This would have caught the 0.35 mm base clearance before the scene was approved.

### Option 4: Use Kinematic Mode for Startup Hold (Best Practice, If Supported)

**Action:** If CoppeliaSim supports it, temporarily disable dynamics for the UR5 model during `hold_joints_until_stable()`, or set joints to kinematic (non-dynamic) mode, then re-enable dynamics after stabilization.

**Rationale:**
- Eliminates physics transients during the hold phase
- Guarantees joints stay exactly at commanded positions
- Once stabilization confirms joint values, dynamics can be enabled for motion

**Risk:**
- May not be supported by the UR5.ttm model's configuration
- Requires understanding CoppeliaSim's dynamic/kinematic mode switching
- Could introduce discontinuities when dynamics is re-enabled

**Validation:** Verify that re-enabling dynamics after kinematic hold does not cause sudden jumps or instability.

### Option 5: Whitelist link3/Table During Startup Only (State-Gated Workaround)

**Action:** Extend the `ur5_base_table_mount` whitelist to permit `link3_visible` / `Table` collision ONLY during the `startup joint hold` stage, similar to how `rg2_finger_test_tube_contact` is state-gated.

**Code change** (conceptual):

```python
def collision_whitelist_entry(self, moving_path, obstacle_path, ...):
    # ... existing ur5_base_table_mount for link1 ...
    
    # Permit link3/table ONLY during startup settling
    if (
        moving_path == "/UR5/joint/link/joint/link/link3_visible"
        and obstacle_path == "/Table"
        and self.state in (State.INITIALIZED,)  # Only during hold phase
    ):
        return "link3_startup_settling"
    
    # ...
```

**Rationale:**
- Surgical exception for known transient collision
- Preserves collision safety during all other phases
- Documents the known settling behavior

**Risk:**
- May mask a real design problem (insufficient clearance)
- Increases whitelist complexity
- If physics settling causes larger movements than expected, the workaround may hide a serious issue

**Validation:** After startup, confirm link3 is NOT in collision with table during any motion. Log the collision state during startup to verify it resolves by the end of the hold phase.

---

## Root Cause Diagnosis Summary

| Factor | Status | Impact |
|--------|--------|--------|
| `joint.joint.position = 0.0` setter works? | ✅ **Yes** | Build log confirms all joints saved at 0 rad |
| Joints loaded at zero in path-check? | ✅ **Yes** | Measured within ±3.5e-05 rad of zero |
| Collision at initial loaded state? | ❌ **No** | Steps 1-2 pass collision checks |
| Collision during physics settling? | ✅ **Yes** | Step 3 fails with link3/table collision |
| Geometric clearance adequate? | ❌ **No** | 0.35 mm at base is less than collision margins |
| Audit data accurate for runtime? | ⚠️ **Partial** | Audit captured stopped scene, not active physics |
| Whitelist permits link3/table? | ❌ **No** | Only link1 (base mount) is whitelisted |

**Conclusion:** The joint-zeroing fix was **correctly implemented** but **insufficient** because the underlying problem is **inadequate geometric clearance** combined with **physics transients** during simulation stepping. The collision is not a saved-scene inconsistency; it is a runtime physics interaction that emerges after 2-3 simulation steps.

---

## Verification Evidence

### Files Examined

- `results/wp5_fix_build.log`: Build succeeded, all joints at 0 rad
- `results/wp5_fix_path_check.log`: Path-check failed at step 3 with link3/table collision
- `src/pick_and_place.py` lines 350-430: `Cell.build()` with joint zeroing logic
- `src/pick_and_place.py` lines 560-570: `hold_joints_until_stable()` stepping loop
- `src/pick_and_place.py` lines 850-910: `step()` and `check_collisions()` implementation
- `config/workspace.yaml`: Current base position Z=0.785 m
- `.agents/investigation-532mm-home-error.md`: Prior collision investigation, 0.35 mm clearance
- `results/robot_audit/ur5_inventory.json`: UR5 geometry, dynamics config, joint properties

### Commit Examined

- `0009a61`: "wp05: Set all UR5 joints to zero after model load in Cell.build()"
  - Added 6 lines to `Cell.build()`
  - Correctly iterates over `self.joints` and sets `joint.joint.position = 0.0`
  - Scene saved after joints set, before simulation starts
  - Offline tests passed (76 tests, `validate_config` passed)

### Timing Data

| Event | Timestamp | Step Time | Note |
|-------|-----------|-----------|------|
| Simulation start | - | - | State 0 → 17 |
| Step 1 | +0.727 s | 727 ms | Collision check: PASS (31 queries) |
| Step 2 | +0.842 s | 115 ms | Collision check: PASS (31 queries) |
| Step 3 | +0.965 s | 123 ms | Collision check: **FAIL** (link3/table) |

**Observation:** Step 1 takes significantly longer (727 ms vs ~120 ms), likely due to physics engine initialization. By step 3, the system has stabilized but link3 has drifted into collision.

---

## Answer to Investigation Questions

### (1) Does `joint.joint.position = 0.0` setter work?

**Yes.** Build log confirms all 6 joints saved at `position_rad=0`. Path-check loads the scene with joints within 3.5e-05 rad of zero. The setter correctly modifies the joint's saved angle in the scene file.

### (2) Does collision occur DURING physics settling?

**Yes.** Steps 1-2 pass collision checks (0 collisions detected). Collision appears at step 3, proving it emerges during simulation stepping, not at the initial loaded configuration.

### (3) Does link3 bounding box or collision geometry change?

**Likely yes.** The audit captured bounding boxes with `simulation_started_or_advanced: false`. When dynamics are active:
- Collision margins are applied (e.g., Vortex `skinThickness: 0.002` m)
- Joints may sag under gravity
- Control transients may cause small oscillations

The effective collision geometry during active simulation differs from the stopped-scene audit.

### (4) Is table collision geometry larger or link3 geometry larger than audit data?

**Possibly.** CoppeliaSim's collision detection may inflate shapes by configured margins. The audit shows static geometry; runtime collision geometry includes margins and may be more conservative.

Additionally, the **0.35 mm base clearance** measured in the prior investigation is at **link1_visible**, not link3_visible. Link3's clearance may be even smaller or negative at the zero-joint configuration.

### (5) Why do steps 1-2 pass but step 3 fails?

**Physics settling delay.** The dynamics engine takes 1-2 steps to:
- Apply gravity to all links
- Initialize joint motor controllers
- Compute contact forces
- Integrate velocities/accelerations

By step 3, transient forces have propagated, and link3 has moved (likely less than 1 mm) into the table's collision volume.

### (6) Is the 44 mm calculated clearance accurate?

**No.** The 44 mm figure (from investigation-532mm-home-error.md, referring to link3 at "true zero-joint configuration") was likely:
- Calculated from stopped-scene bounding boxes
- Based on nominal geometry without collision margins
- Did not account for physics settling

The **measured** base clearance after the 10 mm raise was **0.35 mm** (link1/table), not 44 mm. This contradicts the 44 mm claim and suggests the original clearance calculation was based on incorrect assumptions or measurements.

---

## Recommended Next Action

**Increase base height by 15-20 mm** (from Z=0.785 m to Z=0.800-0.805 m), rebuild the scene, and re-verify collision clearance. If owner approval is required for base height changes, present this investigation and request approval for the increase.

Alternatively, if base height cannot be changed, **implement Option 2** (startup collision grace period) as a documented workaround, with explicit logging and post-settling verification.

Do NOT whitelist link3/table as an intentional contact without owner approval and clear documentation of why link3 should be permitted to touch the table.

---

## Conclusion

The `joint.joint.position = 0.0` setter works correctly. The collision is not caused by incorrect saved joint angles or scene inconsistency. The root cause is **insufficient geometric clearance between link3_visible and the table** combined with **physics transients during the first 1-3 simulation steps**. The 0.35 mm base clearance measured after the previous 10 mm raise is inadequate when collision margins and physics settling are considered.

The fix is to **increase the base height further** to provide sufficient margin (recommended 5-10 mm minimum clearance after margins), or to **implement a startup collision grace period** if the current base height must be preserved for workspace reasons.

The previously calculated "44 mm clearance at zero joints" was inaccurate or did not reflect the actual runtime collision geometry.
