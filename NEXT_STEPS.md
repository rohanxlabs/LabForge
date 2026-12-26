# LabForge Next Steps

**Updated:** 2026-12-26  
**Context:** Package 3 (Motion Safety) validated via kinematic probe; ready for Package 4 (Contact Grasp)  

---

## Immediate Next Steps

### 1. ✅ COMPLETE — Stage 0.3 Diagnostic and Package 3 Validation

**Status:** Successfully completed 2026-12-26

**Stage 0.3 Results:**
- Collision-free scene identified: `LabForge_1.ttt`
- Collision reproduced in: `LabForge_before_wp5.ttt`
- Root cause: Scene-internal collision data inconsistency (not physics settling or insufficient clearance)
- Fix applied: Copied `LabForge_1.ttt` to `LabForge.ttt` as default scene

**Package 3 Kinematic Probe Results:**
- 46 steps executed through full workspace
- 1,426 collision checks (46 steps × 31 checks each)
- **Zero collisions detected**
- TCP model error: 0.042 mm max, 0.015 mm mean
- Smooth joint interpolation through 3-4 radian changes

**Validation:**
- ✅ Startup collision eliminated
- ✅ Collision monitoring operational
- ✅ Forward kinematics accurate
- ✅ Joint interpolation validated
- ✅ 33-day blocker RESOLVED

**Evidence:**
- `results/clearance_LabForge_1_20261225_214344.log` — Clearance diagnostic
- `results/path_check_20261226_002807.log` — Kinematic probe success
- `docs/STAGE_0.3_DIAGNOSTIC_RESULTS.md` — Stage 0.3 findings
- `docs/PACKAGE_3_PATH_CHECK_FIX.md` — IK branch jump fix
- `docs/BASELINE_AUDIT_STAGE_0.1.md` — Updated with Package 3 validation

---

### 2. ⏭️ NEXT — Package 4: Contact Grasp Validation

**Purpose:** Validate RG2 signal-based grasp and relative-pose drift monitoring in live CoppeliaSim execution

**Prerequisites:** ✅ Package 3 validated

**Test Procedure:** See `docs/PACKAGE_4_GRASP_TEST.md` for complete instructions

**Quick Start:**
```powershell
# 1. Verify preflight passes
python -m src.pick_and_place --preflight

# 2. Start CoppeliaSim Edu 4.11 (ZeroMQ Remote API on port 24020)

# 3. Execute full pick-and-place task
python -m src.pick_and_place > results/package4_grasp_test_live_$(Get-Date -Format 'yyyyMMdd_HHmmss').log 2>&1
```

**What to Observe:**
1. RG2 fingers close when "RG2 signal: close" appears in log
2. Tube lifts with gripper during LIFT phase
3. Tube stays centered during DESTINATION_APPROACH (< 3 mm drift)
4. Tube lowers smoothly during LOWER phase
5. RG2 fingers open when "RG2 signal: open" appears in log

**Success Criteria:**
- ✅ RG2 actuation confirmed (fingers move on command)
- ✅ Tube grasped and held throughout LIFT, DESTINATION_APPROACH, LOWER
- ✅ Relative-pose drift < 3 mm translation, < 5 deg rotation
- ✅ All phases complete: HOME → SOURCE_APPROACH → GRASP → LIFT → DESTINATION_APPROACH → LOWER → RELEASE → HOME

**Expected Outcome:**
- **Best case:** Full task completion → Package 4 VALIDATED → proceed to Package 5
- **Partial success:** RG2 works but grasp fails → adjust grasp approach, verify tube properties, retest
- **Early failure:** Collision or path issue → review collision log, adjust targets

**Duration:** ~5-10 minutes

**Risk Level:** MEDIUM (live simulation, operator-supervised)

---

### 3. Package 5 — 30-Trial Repeatability

**Prerequisites:**
- ✅ Package 3 validated
- ⏸️ Package 4 validated (waiting for live test)
- 🚫 **BLOCKER:** Placement reference frame undefined

**Current Blocker:**

From `docs/requirements.md`:
> Tube pose reference at pick/place: Not defined  
> Blocker. Select the tube-local reference point and the world/task frame used for both poses.

**Required Owner Decisions:**

1. **Tube-local reference point:** Which point on the tube is measured for placement error?
   - Option A: Tube geometric center (most common)
   - Option B: Bottom face center (contact point with destination pad)
   - Option C: Top face center (cap center)
   - Option D: Custom point (specify Z-offset from base)

2. **World/task frame:** Which coordinate system measures placement error?
   - Option A: World origin [0, 0, 0] with +Z up (current workspace.yaml convention)
   - Option B: Destination pad local frame (placement error relative to target pad)
   - Option C: Robot base frame

3. **Placement tolerance confirmation:**
   - Translation: 5 mm target (confirmed in requirements)
   - Orientation: Is this part of acceptance?
     - If YES: specify tolerance (e.g., 5 degrees about Z-axis)
     - If NO: document that orientation is not scored

**Implementation After Decision:**

1. Add placement error calculation to `src/task_controller/grasp_monitor.py`:
   ```python
   def measure_placement_error(self, tube_handle, target_position):
       """Measure tube reference point error from target."""
       # Get tube pose
       tube_pose = self.scene.getObject(tube_handle).getPose()
       
       # Compute tube reference point (owner-defined)
       tube_ref_point = compute_reference_point(tube_pose, self.tube_config)
       
       # Compute translation error
       translation_error = euclidean_distance(tube_ref_point, target_position)
       
       # Compute orientation error (if required)
       orientation_error = compute_orientation_error(tube_pose, target_orientation)
       
       return translation_error, orientation_error
   ```

2. Update `--trials N` to score each trial:
   ```python
   for trial_num in range(1, num_trials + 1):
       result = execute_pick_and_place()
       if result.success:
           placement_error = measure_placement_error(tube, destination)
           results.append({
               'trial': trial_num,
               'success': True,
               'placement_error_mm': placement_error,
               'phases_completed': result.phases
           })
   ```

3. Run 30-trial batch:
   ```powershell
   python -m src.pick_and_place --trials 30 > results/package5_repeatability_30trials_$(Get-Date -Format 'yyyyMMdd_HHmmss').log 2>&1
   ```

4. Aggregate results:
   - Success count (target: ≥ 27/30)
   - Mean placement error
   - Max placement error
   - Standard deviation

**Gate:** At least 27/30 trials successful with placement error < 5 mm

**If Package 5 passes:** Phase 0 prototype acceptance COMPLETE

---

## Status Summary

| Package | Status | Blocker | Next Action |
|---|---|---|---|
| **Package 1: Configuration** | ✅ COMPLETE | — | — |
| **Package 2: Home Target** | ✅ COMPLETE | — | — |
| **Package 3: Motion Safety** | ✅ VALIDATED | — | — |
| **Package 4: Contact Grasp** | ⏭️ READY | — | **Owner runs live test (see docs/PACKAGE_4_GRASP_TEST.md)** |
| **Package 5: Repeatability** | 🚫 BLOCKED | Placement reference undefined | Owner defines reference frame and tolerance |

---

## Open Questions for Owner

### Critical (Blocks Package 5):

1. **Placement reference frame:**
   - Which tube-local point to measure? (geometric center / bottom face / top face / custom)
   - Which world/task frame to use? (world origin / destination pad / robot base)
   - Is orientation part of acceptance? If yes, what tolerance?

### Important (Affects Validation):

2. **Physical tube properties** (affects Package 4 grasp validation):
   - Actual mass? (config shows provisional 10 g)
   - Material and surface friction?
   - Cap type and permitted grasp region?

### Optional (Not Blocking):

3. **Cycle time:**
   - Is cycle time an acceptance criterion?
   - If yes, what is the target?

4. **Asset licensing** (affects distribution):
   - UR5 model from CoppeliaSim library — redistribution rights?
   - RG2 model from CoppeliaSim library — redistribution rights?

5. **Performance optimization:**
   - Collision checking is correct but slow (~0.7s per check)
   - Add `--fast-motion` flag to reduce check frequency during validated moves?
   - Estimated effort: 1 hour implementation + retest

---

## Recent Progress

**2026-12-26:**
- ✅ Package 3 (Motion Safety) VALIDATED
- ✅ Kinematic probe: 46 steps, 0 collisions, 0.042 mm TCP error
- ✅ Fixed IK branch jump error in path-check home move
- ✅ Updated documentation: BASELINE_AUDIT_STAGE_0.1.md, AGENTS.md
- ✅ Prepared Package 4 test instructions: docs/PACKAGE_4_GRASP_TEST.md

**2026-12-25:**
- ✅ Executed Stage 0.3 clearance diagnostic
- ✅ Identified collision-free scene (LabForge_1.ttt)
- ✅ Confirmed root cause: scene-internal collision data inconsistency
- ✅ Applied fix: collision-free scene now default
- ✅ 33-day startup collision blocker RESOLVED

**Next Milestone:** Package 4 validation (owner-executed live CoppeliaSim test)

---

## Performance Note

**Collision Checking Speed:**
- Current: ~0.7 seconds per collision check (31 checks per step)
- Impact: Large joint moves (3-4 rad) take 2-3 minutes
- Classification: Performance issue, NOT correctness issue
- Options:
  1. Accept current behavior (safe, thorough checking)
  2. Optimize: Add flag to reduce check frequency during validated moves
  
**Recommendation:** Accept current behavior for now. Optimize only if cycle time becomes an acceptance criterion.

---

**Document Status:** CURRENT  
**Next Update:** After Package 4 live test execution
