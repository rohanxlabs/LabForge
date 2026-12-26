# Package 4 — Contact Grasp Validation Test

**Date:** 2026-12-26  
**Purpose:** Validate RG2 signal-based grasp and relative-pose drift monitoring during live CoppeliaSim execution  
**Prerequisites:** Package 3 validated (collision monitoring, kinematics, motion control)  

---

## Test Overview

Package 4 validates that:
1. RG2 open/close signals reach the gripper Lua script and actuate fingers
2. Tube is grasped and held during LIFT, DESTINATION_APPROACH, and LOWER phases
3. Relative-pose drift monitor detects tube slip (3 mm translation / 5 deg rotation limits)
4. Grasp success/failure is correctly reported

**What This Test Does NOT Validate:**
- Placement accuracy (Package 5, blocked on reference frame definition)
- Repeatability (Package 5, requires 30-trial batch)
- Cycle time (not specified as acceptance criterion)

---

## Safety Reminders

Before running ANY live test:

1. ✅ CoppeliaSim window is visible and monitored throughout test
2. ✅ Emergency stop available (stop simulation button ready)
3. ✅ Scene file is the validated collision-free version (`LabForge.ttt` or `LabForge_1.ttt`)
4. ✅ Workspace is clear of unintended objects
5. ✅ You are prepared to observe and record:
   - Gripper finger motion during open/close signals
   - Tube behavior during grasp attempt
   - Any collision warnings
   - Any unexpected motion

---

## Test Procedure

### Step 1: Verify Scene and Configuration

**Before starting CoppeliaSim:**

```powershell
# Confirm collision-free scene is default
Get-Item simulation/scenes/LabForge.ttt

# Confirm configuration matches Package 3 validated state
python -m src.pick_and_place --preflight
```

**Expected preflight output:**
```
✓ Configuration validation passed
✓ All 27 required paths exist
✓ Base position error: 0.000 mm
✓ Configured targets reachable
```

**If preflight fails:** STOP. Do not proceed to live test until preflight passes.

### Step 2: Start CoppeliaSim

1. Open CoppeliaSim Edu 4.11
2. Verify ZeroMQ Remote API server is running (default port 24020)
3. Load blank/empty scene initially
4. Keep CoppeliaSim window visible

### Step 3: Execute Grasp Test

**Command:**
```powershell
python -m src.pick_and_place
```

**This executes the full pick-and-place task:**
1. Loads `simulation/scenes/LabForge.ttt`
2. Starts simulation
3. Moves to home
4. Approaches source
5. Opens gripper
6. Grasps tube (closes gripper)
7. Lifts tube
8. Moves to destination approach
9. Lowers tube
10. Releases (opens gripper)
11. Returns to home

**Duration:** ~5-10 minutes (depending on collision check frequency)

### Step 4: Observe and Record

**What to watch for during execution:**

| Phase | Key Observation | Success Indicator | Failure Indicator |
|---|---|---|---|
| **GRASP** | RG2 fingers close when signal sent | Fingers move inward, contact tube | Fingers don't move OR move but don't reach tube |
| **LIFT** | Tube moves with gripper | Tube rises with TCP, stays centered | Tube falls, slips, or rotates excessively |
| **DESTINATION_APPROACH** | Tube held during horizontal move | Tube maintains orientation | Tube slip triggers relative-pose alarm |
| **LOWER** | Tube descends with gripper | Tube lowers smoothly to destination pad | Tube falls prematurely |
| **RELEASE** | RG2 fingers open when signal sent | Fingers move outward, tube released | Fingers don't move OR tube stuck to gripper |

**Terminal Output to Capture:**

The script logs each phase transition, collision checks, and grasp monitor results:
```
[INFO] Phase: SOURCE_APPROACH
[INFO] Phase: GRASP
[INFO] RG2 signal: close
[INFO] Phase: LIFT
[INFO] Grasp monitor: tube drift 1.2 mm, 0.8 deg - OK
[INFO] Phase: DESTINATION_APPROACH
[INFO] Grasp monitor: tube drift 2.5 mm, 1.2 deg - OK
...
```

**Save complete output:**
```powershell
python -m src.pick_and_place > results/package4_grasp_test_live_$(Get-Date -Format 'yyyyMMdd_HHmmss').log 2>&1
```

### Step 5: Analyze Results

**After test completes or stops, review the log:**

```powershell
# View last 50 lines
Get-Content results/package4_grasp_test_live_*.log | Select-Object -Last 50
```

**Success Criteria:**

| Criterion | Evidence Required |
|---|---|
| **RG2 actuation** | Log shows "RG2 signal: close" and "RG2 signal: open" at correct phases |
| **Grasp success** | Tube lifts with gripper (visual) AND log shows no "tube lost" alarm |
| **Relative-pose monitoring** | Log shows grasp monitor drift measurements during LIFT, DESTINATION_APPROACH, LOWER |
| **Drift within limits** | All drift measurements show < 3 mm translation AND < 5 deg rotation |
| **Task completion** | Log shows all phases executed: HOME → SOURCE_APPROACH → GRASP → LIFT → DESTINATION_APPROACH → LOWER → RELEASE → HOME |

**Partial Success (Still Useful):**

If the task fails partway through, record:
- Which phase failed
- Last successful phase
- Error message or traceback
- CoppeliaSim visual state at failure

Even a failure provides validation data:
- If GRASP phase completes, RG2 signals are working
- If LIFT fails but gripper closed, we validate actuation but identify grasp strength issue
- If relative-pose alarm fires, we validate monitoring is operational

---

## Potential Issues and Diagnosis

### Issue 1: RG2 Fingers Don't Move

**Symptoms:**
- Log shows "RG2 signal: close" but fingers remain open in CoppeliaSim
- Tube falls during LIFT

**Diagnosis:**
1. Check RG2 Lua script is attached to gripper model in scene
2. Verify signal name matches: `sim.getStringSignal("rg2_control")` in Lua script
3. Confirm signal values: `"open"` and `"close"` (lowercase)

**Next Steps:**
- Run RG2 diagnostic: `simulation/scenes/rg2_functional_test.ttt`
- Check CoppeliaSim console for Lua script errors

### Issue 2: Tube Falls During LIFT

**Symptoms:**
- Gripper closes visually, but tube doesn't rise with TCP
- Log shows "tube lost" alarm or large relative-pose drift

**Diagnosis:**
1. Visual: Did fingers actually contact tube? (might be positioned incorrectly)
2. Check tube mass: `config/test_tube.yaml` shows 10 g (provisional)
3. Check grasp point: Currently 75 mm above tube base

**Root Causes:**
- Fingers not positioned to grip tube center-of-mass
- Tube too heavy for RG2 friction-based grasp
- Tube slips due to insufficient friction coefficient

**Next Steps:**
- Measure actual tube mass (if physical tube available)
- Adjust grasp approach position or orientation
- Consider tube material/surface for friction

### Issue 3: Relative-Pose Alarm Triggers

**Symptoms:**
- Log shows "Grasp monitor: tube drift 5.2 mm - ALARM"
- Task stops during LIFT or DESTINATION_APPROACH

**Diagnosis:**
This is CORRECT behavior if tube is slipping. The alarm prevents continuing with a failed grasp.

**Root Causes:**
- Tube not firmly grasped (see Issue 2)
- Tube geometry doesn't match configured dimensions
- Grasp point inappropriate for tube center-of-mass

**Next Steps:**
- Increase drift limits temporarily to observe HOW MUCH slip occurs (data gathering)
- Adjust grasp approach to better center-of-mass position
- Verify tube dimensions match `config/test_tube.yaml`

### Issue 4: Collision During Task Execution

**Symptoms:**
- Task stops with collision detected message
- Collision involves UR5 links or RG2 (not whitelisted pairs)

**Diagnosis:**
1. Check which handle pair collided in log
2. Verify collision occurred during unexpected phase (not GRASP/LIFT/DESTINATION_APPROACH/LOWER)

**Root Causes:**
- Path planning issue (target unreachable without collision)
- Tube/fixture geometry mismatch with configured positions
- Collision whitelist too restrictive

**Next Steps:**
- Review collision whitelist in `src/task_controller/collision_monitor.py`
- Adjust source/destination positions if fixtures are misplaced
- Consider adding tube/pad collision to whitelist during LOWER phase

---

## Expected Outcomes

### Best Case (Full Success)

```
✓ Task completed all phases
✓ RG2 actuation confirmed (fingers opened and closed on command)
✓ Tube grasped and held throughout LIFT, DESTINATION_APPROACH, LOWER
✓ Relative-pose drift stayed within limits (< 3 mm, < 5 deg)
✓ Tube placed at destination (placement accuracy measurement blocked on reference frame)
✓ Zero unintended collisions

Result: Package 4 VALIDATED
Next: Define placement reference frame, proceed to Package 5 (30-trial repeatability)
```

### Partial Success (Grasp Fails)

```
✓ Phases completed: HOME, SOURCE_APPROACH, GRASP, LIFT (partial)
✓ RG2 actuation confirmed (gripper closed)
✗ Tube fell during LIFT
✗ Relative-pose alarm triggered at 4.8 mm drift

Result: Package 4 PARTIAL — RG2 signals work, grasp strength insufficient
Next: Adjust grasp point, verify tube mass, increase friction, or redefine grasp approach
```

### Early Failure (Before Grasp)

```
✓ Phases completed: HOME, SOURCE_APPROACH (partial)
✗ Collision detected: UR5/tube before GRASP phase

Result: Path planning issue, NOT a Package 4 failure
Next: Review source approach target, adjust clearance, or verify tube position
```

---

## Post-Test Actions

### 1. Save Evidence

```powershell
# Log already saved with timestamp
# Verify file exists
Get-Item results/package4_grasp_test_live_*.log

# Optional: Save CoppeliaSim scene final state for review
# (Save scene manually in CoppeliaSim as results/package4_final_state_<timestamp>.ttt)
```

### 2. Update Documentation

**If Package 4 PASSES:**

Update `AGENTS.md` current status:
```
Package 4 is VALIDATED: live test on <date> confirmed RG2 signal-based grasp,
tube held during LIFT/DESTINATION_APPROACH/LOWER with drift within limits
(< 3 mm, < 5 deg).
```

Update `docs/BASELINE_AUDIT_STAGE_0.1.md` Section 15.2:
```
Package 4: ✅ VALIDATED | Live test <date>: RG2 actuation confirmed,
grasp successful, relative-pose monitoring operational | —
```

**If Package 4 PARTIAL or FAILS:**

Document findings:
- What worked (RG2 actuation? collision-free motion?)
- What failed (grasp strength? drift limits? positioning?)
- Root cause hypothesis
- Recommended fix

### 3. Decision Point

**If Package 4 passes:**
- Define placement reference frame (tube-local point, world frame)
- Implement placement error calculation
- Prepare for Package 5 (30-trial repeatability batch)

**If Package 4 fails:**
- Address grasp issue (adjust approach, verify tube properties, tune friction)
- Retest Package 4 until grasp is reliable
- Do NOT proceed to Package 5 until grasp is proven

---

## Test Approval

**Risk Level:** MEDIUM
- Motion executes in live simulator
- Collision monitoring is validated (Package 3), but task-specific collisions possible
- No physical robot involved (simulation only)

**Prerequisites Confirmed:**
- ✅ Package 3 validated (collision monitoring, kinematics, motion control)
- ✅ Collision-free scene available (LabForge.ttt = LabForge_1.ttt)
- ✅ Preflight passes
- ✅ Emergency stop available (CoppeliaSim stop simulation button)

**Human Supervision Required:**
- ✅ Operator monitors CoppeliaSim window throughout test
- ✅ Operator prepared to stop simulation if unexpected behavior occurs
- ✅ Operator records grasp success/failure and any anomalies

**Approval Status:** READY FOR OWNER EXECUTION

---

**Test Prepared By:** Kiro AI Agent  
**Test Approved By:** _(Owner to sign off before execution)_  
**Test Execution Date:** _(To be recorded)_  
**Test Result:** _(To be recorded after execution)_
