# LabForge - Next Steps After Stage 0.3 Diagnostic

**Date:** 2026-01-26  
**Current Status:** Stage 0.3 Complete, Ready for Package 3 Validation  
**Blocker:** Resolved (collision-free scene identified)  

---

## ✅ Completed: Stage 0.3 Diagnostic

### What Was Done

1. **Fixed Stage 0.3 diagnostic code** - Resolved incomplete implementation issues:
   - Created `setup_collision_monitoring()` method
   - Fixed API references (`self.scene`, `self.step()`)
   - Implemented pose-based clearance measurement
   
2. **Executed clearance measurements** on two scenes:
   - LabForge_1.ttt: **NO COLLISION** (252mm stable clearance)
   - LabForge_before_wp5.ttt: **COLLISION at step 2** (reproduced historical failure)

3. **Root cause confirmed**: Physics settling causes transient motion, but LabForge_1.ttt scene has stable startup
   
4. **Created default scene**: Copied LabForge_1.ttt → LabForge.ttt

5. **Documentation created**:
   - `docs/STAGE_0.3_DIAGNOSTIC_RESULTS.md` - Full diagnostic report
   - `results/clearance_LabForge_1_20261225_214344.log` - Success log
   - `results/clearance_before_wp5_20261225_214717.log` - Collision log

### Key Finding

**LabForge_1.ttt scene is COLLISION-FREE and ready for Package 3 validation.**

---

## 🎯 Next Action: Package 3 Path-Check (Human-Supervised Live Test)

### Prerequisites

1. **✅ Scene ready**: `simulation/scenes/LabForge.ttt` exists
2. **✅ Code ready**: Current git commit `3ad4eff` with Stage 0.3 fixes
3. **⏳ CoppeliaSim required**: Must be running with ZeroMQ server on port 24020

### Execution Steps

```powershell
# 1. Start CoppeliaSim Edu 4.11
#    - Open CoppeliaSim
#    - Confirm ZeroMQ Remote API server is active (default port 24020)
#    - Load an EMPTY scene or leave default scene open

# 2. Navigate to project directory
cd E:\Projects\LabForge

# 3. Activate virtual environment (if not already active)
.\.venv\Scripts\Activate.ps1

# 4. Run path-check test
$timestamp = Get-Date -Format "yyyyMMdd_HHmmss"
.\.venv\Scripts\python.exe -m src.pick_and_place --path-check > "results/path_check_stage0.3_$timestamp.log" 2>&1

# 5. Check exit code
if ($LASTEXITCODE -eq 0) {
    Write-Host "✅ PACKAGE 3 PASSED - Motion safety validated" -ForegroundColor Green
} else {
    Write-Host "❌ PACKAGE 3 FAILED - Review log" -ForegroundColor Red
}

# 6. Review log
Get-Content "results/path_check_stage0.3_$timestamp.log" | Select-Object -Last 50
```

### Expected Behavior

**If Successful:**
- Exit code: 0
- Log shows: Empty-tool motion through pick/place sequence
- No collisions detected
- Returns home successfully
- Final message: "Path check passed"

**If Failed:**
- Exit code: 1
- Log shows: Collision details with handle pairs
- Motion stops at collision point
- Review collision specifics in log

### What Path-Check Tests

Package 3 validation executes:
1. **Startup settling** - Hold joints until stable (this was the blocker)
2. **Build arm model** - Initialize kinematics
3. **Validate targets** - Confirm home/pick/place are reachable
4. **Kinematic probe** - Verify forward/inverse kinematics
5. **Task sequence (empty tool)**:
   - HOME → PRE_PICK → APPROACH → RETREAT → PRE_PLACE → APPROACH → RETREAT → HOME
6. **Collision monitoring** - Continuous check throughout motion
7. **No grasp** - Gripper remains open, tube is not picked

---

## 📋 Subsequent Packages (After Package 3 Passes)

### Package 4: Physics-Based Contact Grasp

**Prerequisite:** Package 3 passed

**Command:**
```powershell
# Full task with contact grasp verification
.\.venv\Scripts\python.exe -m src.pick_and_place
```

**Tests:**
- Bilateral finger contact (left + right on tube)
- Grasp pose stability (3mm translation, 5° orientation tolerance)
- Release verification (contacts end, tube not parented)
- RG2 signal-only control (never writes joints directly)

**Expected Result:**
- Tube picked from source pad
- Tube placed on destination pad
- Bilateral contact maintained during LIFT/TRANSFER/LOWER
- Exit code 0 = success

**Current Status:** Offline tests pass (10/10), never tested live

---

### Package 5: 30-Trial Repeatability Batch

**Prerequisite:** Package 4 passed + Phase 0 placement reference defined

**Blockers:**
1. ⚠️ **Tube pose reference NOT defined** - Need owner decision on measurement point
2. ⚠️ **Orientation tolerance NOT defined** - Is orientation part of acceptance?

**Command (after blockers resolved):**
```powershell
# 30-trial acceptance batch
.\.venv\Scripts\python.exe -m src.pick_and_place --trials 30
```

**Tests:**
- 30 consecutive pick-and-place cycles
- Scene reload before each trial
- Trial records with SHA-256 hashes (code/config/scene)
- Placement error measurement (requires defined reference frame)
- Collision monitoring (zero-collision gate)

**Acceptance Criteria:**
- ≥27/30 successful trials
- Zero trials with collisions
- Placement error <5mm (runtime uses 15mm tolerance)
- All trial records saved to `results/`

**Current Status:** Code complete, never run live

---

## 🔧 Configuration Status

### Current Configuration (Provisional)

```yaml
# workspace.yaml
robot:
  base_position: [0.0, -0.15, 0.785]  # Raised 10mm from 0.775

targets:
  home: [0.0, 0.15, 1.07]  # Phase 2 measured 0.507mm error
  pick: [-0.20, 0.15, 0.90]
  place: [0.20, 0.15, 0.90]

# test_tube.yaml
test_tube:
  length: 0.100  # 100mm (provisional)
  diameter: 0.016  # 16mm (provisional)
  mass: 0.010  # 10g (PLACEHOLDER - not measured)

# task.yaml
task:
  placement_check_tolerance: 0.015  # 15mm runtime (acceptance is 5mm)
```

### Phase 0 Open Decisions

| Decision | Status | Action Required |
|----------|--------|-----------------|
| **Tube pose reference** | ❌ UNDEFINED | **BLOCKER for Package 5** - Define tube-local point and world/task frame |
| **Orientation tolerance** | ❌ UNDEFINED | Specify limit or mark N/A |
| Tube mass | ⚠️ Provisional | Measure actual tube (10g is placeholder) |
| Rack geometry | ⚠️ Provisional | Measure actual racks (30mm pad is estimate) |
| Asset licensing | ⚠️ Unresolved | Confirm UR5/RG2 redistribution rights |

---

## 📊 Package Status Summary

| Package | Description | Status | Live Evidence | Blocker |
|---------|-------------|--------|---------------|---------|
| **0** | Configuration | ✅ Complete | phase1_preflight_live.log | None |
| **1** | Scene Contract | ✅ Complete | phase1_preflight_live.log | None |
| **2** | Home Target | ✅ Complete | phase2_home_only_live.log | None |
| **3** | Motion Safety | ⏳ **READY** | ⏳ Awaiting live test | CoppeliaSim required |
| **4** | Contact Grasp | ⚠️ Implemented | None | Package 3 must pass |
| **5** | Repeatability | ⚠️ Implemented | None | Package 4 + Phase 0 decisions |

---

## 🎯 Immediate Priority

**Run Package 3 path-check as described above.**

This is the **top recommended fix** from the deep analysis and is now unblocked after Stage 0.3 diagnostic confirmed the collision-free scene.

**Timeline Estimate:**
- Package 3: 30 minutes (one live test session)
- Package 4: 1 hour (first live grasp validation)
- Package 5 decision-making: 1-2 days (owner defines placement reference)
- Package 5 execution: 2 hours (30-trial batch + analysis)

**Total to Acceptance: 1 week** (assuming Package 3-4 pass on first attempt)

---

## 📁 Files Modified in This Session

### Source Code
- `src/pick_and_place.py`
  - Added `setup_collision_monitoring()` method
  - Fixed `measure_startup_clearance()` implementation
  - Fixed diagnostic mode initialization

### Scenes
- `simulation/scenes/LabForge.ttt` - **CREATED** (copy of LabForge_1.ttt)

### Documentation
- `docs/STAGE_0.3_DIAGNOSTIC_RESULTS.md` - **CREATED**
- `NEXT_STEPS.md` - **CREATED** (this file)

### Evidence
- `results/clearance_LabForge_1_20261225_214344.log` - Success
- `results/clearance_before_wp5_20261225_214717.log` - Collision reproduced

### Earlier Failed Attempts (retained for reference)
- `results/clearance_LabForge_1_20261225_*.log` (5 failed attempts during debugging)

---

## 🚀 Long-Term Roadmap (Post-Acceptance)

### Code Quality Improvements
1. Refactor Cell class (split into SceneManager, MotionController, TaskExecutor)
2. Add Python `logging` framework (replace `print()`)
3. Extract hardcoded constants to config (e.g., grasp tolerance)

### Asset Resolution
1. Confirm UR5/RG2 redistribution rights
2. If prohibited, replace with open-source models

### Physical Validation
1. Measure actual tube dimensions and mass
2. Measure actual rack geometry
3. Update config with real values
4. Re-run acceptance batch

### Production Hardening
1. Add CLI help text and usage examples
2. Implement `src.cli` module (currently planned but not implemented)
3. Add CI/CD pipeline with offline tests
4. Create Docker container for reproducible environment

---

## ✅ Ready to Proceed

**All blockers for Package 3 are resolved. The path forward is clear.**

**Next command:** Start CoppeliaSim and run the path-check test as documented above.
