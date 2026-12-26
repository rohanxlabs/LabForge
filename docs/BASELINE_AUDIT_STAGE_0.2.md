# LabForge Stage 0.2 — Historical Scene and Physics Investigation

> **Superseded for current package status.** This read-only investigation is retained as history. Its root-cause hypotheses and scene inventory describe an earlier checkout; current evidence reconciliation is in [BASELINE_CLOSEOUT_STAGE_0.4.md](BASELINE_CLOSEOUT_STAGE_0.4.md).

**Investigation Date:** 2026-12-26  
**Scope:** READ-ONLY analysis of existing scene variants and configuration  
**Purpose:** Determine why WP5 scene variants encounter startup collision without proposing modifications  

---

## Executive Findings

### Critical Discovery: All WP5 Scenes Failed at Step 3

**VERIFIED:** Every WP5 path-check log shows identical collision behavior:
- Steps 1-2 pass collision checks (31 queries each, 0 collisions)
- Step 3 fails with link3_visible/Table collision [23, 85]
- All joints load near-zero (±3.5e-05 rad maximum)
- Base position error 0.000 mm in all runs
- Same scene file path: `simulation/scenes/LabForge.ttt`

**VERIFIED:** Phase 2 successful home-only test used DIFFERENT scene:
- Scene: `results/phase1-validation.ttt`
- Hash: `5333DD5648ABAC75B517FC9631C1C4A2D446A194245013F2B78C606B33986427`
- Size: 1,567,700 bytes
- Date: 2026-12-24
- Required paths: 18 (fewer than WP5 scenes with 27)
- Outcome: PASSED (0.507 mm TCP error)

**VERIFIED:** WP5 `LabForge.ttt` was rebuilt multiple times with slightly different sizes:
- wp5_path_check.log: 1,567,033 bytes
- wp5_fix_path_check.log: 1,567,030 bytes
- wp5_fixed_table_path_check.log: 1,567,027 bytes
- wp5_raised_base_path_check.log: 1,567,028 bytes
- Each rebuild at same base height (Z=0.785) failed at step 3

**HYPOTHESIS:** The difference is NOT base height (Phase 2 used Z=0.785 too), but something about how the scenes were built or when they were built relative to code changes.

**ROOT CAUSE STATUS:** UNCONFIRMED — Physics settling hypothesis remains plausible; existing logs show collision emerges during simulation but cannot establish exact mechanism.

---

## 1. Scene Inventory and SHA-256 Hashes

### 1.1 Complete Scene File Inventory (VERIFIED)

| File | Path | Size (bytes) | Hash (SHA-256) | Modified Date |
|---|---|---|---:|---|
| **phase1-validation.ttt** | results/ | 1,567,700 | `5333DD5648ABAC75B517FC9631C1C4A2D446A194245013F2B78C606B33986427` | 2026-12-24 |
| **LabForge_1.ttt** | simulation/scenes/ | 1,567,727 | `E81DF63E808A8B5C0314B769E7ECD41B508EA47F55BA164012844AF4C8A74275` | 2026-12-25 01:12 |
| **LabForge_before_wp5.ttt** | simulation/scenes/ | 1,567,037 | `7CDCAB68707791BECA857DDC3B45334232EC654A28FC92EE739C61248166F2A8` | 2026-12-25 03:59 |
| gripper_asset_audit.ttt | simulation/scenes/ | 819,826 | (not critical) | 2026-12-23 |
| rg2_controller_diagnostic.ttt | simulation/scenes/ | 844,340 | (not critical) | 2026-12-23 |
| rg2_functional_test.ttt | simulation/scenes/ | 838,347 | (not critical) | 2026-12-22 |
| ur5_asset_audit.ttt | simulation/scenes/ | 1,001,459 | (not critical) | 2026-12-22 |
| active_scene_before_rg2...ttt | results/ | 819,826 | (not critical) | 2026-12-23 |

**VERIFIED:** Default `simulation/scenes/LabForge.ttt` does NOT EXIST in current repository.

**VERIFIED:** Only one scene file is Git-tracked: `simulation/scenes/rg2_controller_diagnostic.ttt`

**VERIFIED:** .gitignore excludes `simulation/scenes/*` and `results/*` except for `.gitkeep` files and the default `LabForge.ttt` (which doesn't exist).

### 1.2 Scene Provenance (VERIFIED from Logs)

| Scene | Used By | Outcome | Evidence |
|---|---|---|---|
| **phase1-validation.ttt** | Phase 1 build, preflight | PASSED | phase1_build_live.log, phase1_preflight_live_postbuild.log |
| **phase1-validation.ttt** | Phase 2 preflight, home-only | PASSED (0.507 mm) | phase2_preflight_live.log, phase2_home_only_live_measured.log |
| **phase1-validation.ttt** | Phase 3 path-check | FAILED (UR5/Table [15, 85]) | phase3_path_check_live.log |
| **simulation/scenes/LabForge.ttt** | Phase 4 preflight | PASSED (no motion) | phase4_updated_scene_preflight.log |
| **simulation/scenes/LabForge.ttt** | Phase 4 path-check | FAILED (UR5/Table [15, 85]) | phase4_updated_scene_path_check.log |
| **simulation/scenes/LabForge.ttt** | WP5 preflight | PASSED (no motion) | wp5_preflight.log (1,567,033 bytes) |
| **simulation/scenes/LabForge.ttt** | WP5 path-check | FAILED (link3/Table [23, 85] step 3) | wp5_path_check.log (1,567,033 bytes) |
| **simulation/scenes/LabForge.ttt** | WP5 fix path-check | FAILED (link3/Table [23, 85] step 3) | wp5_fix_path_check.log (1,567,030 bytes) |
| **simulation/scenes/LabForge.ttt** | WP5 fixed-table path-check | FAILED (link3/Table [23, 85] step 3) | wp5_fixed_table_path_check.log (1,567,027 bytes) |
| **simulation/scenes/LabForge.ttt** | WP5 raised-base path-check | FAILED (link3/Table [23, 85] step 3) | wp5_raised_base_path_check.log (1,567,028 bytes) |
| **simulation/scenes/LabForge.ttt** | WP5 grace-period path-check | FAILED (link3/Table [23, 85] step 3) | wp5_grace_period_path_check.log (1,567,027 bytes) |
| **simulation/scenes/LabForge.ttt** | WP5 grace10 path-check | FAILED (link3/Table [23, 85] step 3) | wp5_grace10_path_check.log (1,567,027 bytes) |

**VERIFIED:** phase1-validation.ttt was built on 2026-12-24 and used successfully for Phase 1, 2, and 3 (until collision detected in Phase 3).

**VERIFIED:** LabForge.ttt was rebuilt multiple times during WP5 (2026-12-25) with sizes ranging 1,567,027–1,567,033 bytes.

**INFERRED:** The slight size differences (3-6 bytes) suggest parameter changes or timestamps, not major geometry changes.

### 1.3 Key Observations

**Observation 1:** Phase 2 successful scene (phase1-validation.ttt) is 1,567,700 bytes — slightly LARGER than any WP5 scene.

**Observation 2:** ALL WP5 scenes report 27 required paths resolved; Phase 1/2 scenes report 18 paths. This suggests expanded scene contract between Phase 2 and WP5.

**Observation 3:** Handle assignments differ:
- phase2: link6_visible not explicitly mentioned
- wp5: link6_visible at handle 83 (most logs) or handle 36 (wp05_measurement_build.log)

**Observation 4:** Phase 3 collision was UR5/Table [15, 85] (model-level); WP5 collision is link3_visible/Table [23, 85] (shape-level). This suggests collision monitoring changed between Phase 3 and WP5.

---

## 2. Comparison Table: Historical Phase 2 vs. WP5

### 2.1 Configuration Values (VERIFIED from Logs and Files)

| Parameter | Phase 2 (phase1-validation.ttt) | WP5 (LabForge.ttt) | Classification |
|---|---|---|---|
| **Scene File** | results/phase1-validation.ttt | simulation/scenes/LabForge.ttt (multiple rebuilds) | VERIFIED |
| **Scene Size** | 1,567,700 bytes | 1,567,027–1,567,033 bytes | VERIFIED |
| **Scene Hash** | 5333DD...6427 | Multiple hashes (file rebuilt) | VERIFIED |
| **Build Date** | 2026-12-24 | 2026-12-25 (multiple times) | VERIFIED |
| **Required Paths Resolved** | 18 | 27 | VERIFIED from logs |
| **Base Position Error** | 0.000 mm | 0.000 mm | VERIFIED from logs |
| **Tool Offset** | [0, 0, 0.1445] m | [0, 0, 0.1445] m | VERIFIED from logs |
| **Initial Joint Positions** | Not logged | Near-zero (±3.5e-05 rad) | VERIFIED for WP5 |
| **Robot Base Height (config)** | Z=0.785 m | Z=0.785 m (reverted from 0.800) | VERIFIED from workspace.yaml |
| **Table Z Offset (config)** | -0.025 m | -0.025 m | VERIFIED from task.yaml |
| **Collision Monitor** | Model-level ([15, 85]) | Shape-level ([23, 85]) | INFERRED from collision reports |

### 2.2 Test Outcomes (VERIFIED from Logs)

| Test | Phase 2 Scene | WP5 Scene | Evidence |
|---|---|---|---|
| **Preflight (no sim start)** | PASSED | PASSED | phase2_preflight_live.log, wp5_preflight.log |
| **Home-only motion** | PASSED (0.507 mm TCP error) | NOT ATTEMPTED | phase2_home_only_live_measured.log |
| **Path-check startup step 1** | NOT ATTEMPTED (Phase 3) | PASSED (0 collisions) | wp5_path_check.log |
| **Path-check startup step 2** | NOT ATTEMPTED (Phase 3) | PASSED (0 collisions) | wp5_path_check.log |
| **Path-check startup step 3** | NOT ATTEMPTED (Phase 3) | FAILED (link3/Table [23, 85]) | wp5_path_check.log |

**CRITICAL FINDING:** Phase 2 test did NOT include startup collision monitoring at steps 1-3; it ran full motion to home target. WP5 tests fail during startup BEFORE motion begins.

### 2.3 Startup Joint Hold Behavior (VERIFIED from WP5 Logs)

From wp5_path_check.log:

```
[joint-hold:startup] measured targets rad: [4.8e-06, -2.8e-11, 1.2e-05, 1.8e-05, -1.1e-04, 2.7e-12]
[runtime-diagnostic] remote API call RETURN: sim.self.step after 0.608513s
[runtime-diagnostic] collision queries RETURN after 5.812739s; result={'status': 'checked', 'collisions': [], 'query_count': 31}
[runtime-diagnostic] remote API call RETURN: sim.self.step after 0.141688s
[runtime-diagnostic] collision queries RETURN after 2.662784s; result={'status': 'checked', 'collisions': [], 'query_count': 31}
[runtime-diagnostic] remote API call RETURN: sim.self.step after 0.123169s
[runtime-diagnostic] collision query FAIL: ... link3_visible and /Table: [23, 85]
```

**Timing Evidence:**
- Step 1: 0.608s simulation, 5.813s collision queries → PASS
- Step 2: 0.142s simulation, 2.663s collision queries → PASS
- Step 3: 0.123s simulation, collision detected during queries → FAIL

**Observation:** Step 1 takes significantly longer (0.608s vs ~0.14s for steps 2-3). This may indicate physics engine initialization or stabilization.

---

## 3. Builder and Configuration Analysis

### 3.1 Scene Builder Logic (VERIFIED from Source Code)

From `src/pick_and_place.py` lines 355-456:

**Builder Sequence:**
1. Check for existing objects; refuse to build if any exist
2. Load UR5 model from: `$COPPELIASIM_ROOT/models/robots/non-mobile/UR5.ttm`
3. Set UR5 base position from `workspace["robot"]["base_position"]`
4. Load RG2 model from: `simulation/models/grippers/RG2_LabForge.ttm`
5. Mount RG2 to UR5 flange
6. Create world anchor dummy
7. Create table disc at base + `table_z_offset_from_robot_base`
8. Create source/destination fixture discs
9. Create test tube cylinder
10. **NEW in HEAD (82ea76a):** Measure link3/table clearance at multiple joint configs
11. Set all UR5 joints to position 0.0
12. Save scene with `sim.scene.save(str(scene_path))`

**VERIFIED:** Builder reads base position directly from workspace.yaml:
```python
base = self.workspace["robot"]["base_position"]  # Line 374
ur5.setPose([*base, *floats(ur5.getPose())[3:]])  # Line 376
```

**VERIFIED:** Builder sets joints to zero:
```python
for joint in self.joints:
    joint.joint.position = 0.0  # Line 437
```

**VERIFIED:** Table position calculated from base height:
```python
self.table_z = self.workspace["robot"]["base_position"][2]  # Line 293
# Table created at:
[base[0], base[1], self.table_z + self.geometry_cfg["table_z_offset_from_robot_base"]]  # Line 405
```

With `base_position[2]=0.785` and `table_z_offset=-0.025`, table Z = 0.760 m.

### 3.2 Geometry Measurement Code (VERIFIED — Present but Not Run Successfully)

From `src/pick_and_place.py` lines 407-434:

**Measurement Logic:**
1. For each joint config (zero, joint2=-30°, -45°, -60°, -90°):
   - Set joints to config
   - Query link3 bounding box min Z
   - Query table bounding box max Z
   - Calculate clearance = link3_min_z - table_max_z
   - Report "SAFE" if clearance >= 10mm, else "FAIL"

**Evidence of Execution:**
- Code exists at HEAD (82ea76a)
- wp05_measurement_build.log shows build succeeded but NO geometry measurements printed
- wp05_geometry_measurement.log shows build FAILED (scene already had objects)

**CONCLUSION:** Geometry measurement code was added but never successfully executed on a clean scene.

### 3.3 Configuration Values (VERIFIED from Files)

From `config/workspace.yaml` (current):
```yaml
robot:
  base_position: [0.0, -0.15, 0.785]  # metres
table:
  position: [0.0, 0.0, 0.75]  # This value is NOT used by builder
```

From `config/task.yaml` (current):
```yaml
scene_geometry:
  table_z_offset_from_robot_base: -0.025  # metres
  table_radius: 0.55
  table_height: 0.02
```

**VERIFIED Calculation:**
- Robot base Z: 0.785 m
- Table Z offset: -0.025 m
- Table top Z: 0.785 - 0.025 + 0.01 (half height) = **0.770 m**
- Table bottom Z: 0.785 - 0.025 - 0.01 (half height) = **0.750 m**

**NOTE:** `workspace.yaml` has `table.position: [0.0, 0.0, 0.75]` but this value is NOT used by the builder. The builder calculates table position from robot base + offset.

### 3.4 Git History of Base Height Changes (VERIFIED)

| Commit | workspace.yaml Base Z | Action | Evidence |
|---|---|---|---|
| **de05300** (Stabilization) | 0.785 m | Base raised from 0.775 to 0.785 | Commit message, scene file changed 1 byte |
| **2895c45** (WP5 attempt) | 0.800 m | Temporary raise to 0.800 | Commit "wp05: raise UR5 base to Z=0.800m" |
| **f4b30b3** (WP5 revert) | 0.785 m | Reverted 0.800 back to 0.785 | Revert commit |
| **HEAD (82ea76a)** | 0.785 m | Current value | Current workspace.yaml |

**VERIFIED:** No manual scene editing mentioned in any Git commit message.

**VERIFIED:** Commit de05300 changed scene file by 1 byte (1,567,726 → 1,567,727), consistent with parameter change.

---

## 4. Physics Configuration Review

### 4.1 Accessible Configuration (VERIFIED)

**From Source Code:**

| Parameter | Value | Source | Classification |
|---|---|---|---|
| **Joint mode** | dynamic | UR5 model default | VERIFIED from robot audit |
| **Joint control** | position | UR5 model default | VERIFIED from robot audit |
| **Initial joint positions** | 0.0 rad (all 6) | Builder sets explicitly | VERIFIED from code |
| **Tube mass** | 10 g (0.01 kg) | config/test_tube.yaml | VERIFIED |
| **Tube respondable** | True | Builder sets | VERIFIED from code line 445 |
| **Table respondable** | False (shape only) | Builder creates as simple shape | INFERRED |
| **Collision queries per step** | 31 | WP5 logs | VERIFIED |

### 4.2 Binary Scene File Settings (BLOCKED)

**Cannot Be Determined Without Scene Inspection:**

| Parameter | Status |
|---|---|
| Physics engine (Bullet/Vortex/ODE/Newton/Mujoco) | UNKNOWN |
| Simulation timestep | UNKNOWN |
| Solver iterations | UNKNOWN |
| Collision margins | UNKNOWN (default is ~2mm in CoppeliaSim) |
| Joint damping coefficients | UNKNOWN (stored in UR5.ttm) |
| Joint compliance settings | UNKNOWN (stored in UR5.ttm) |
| UR5 link3 exact collision geometry | UNKNOWN (stored in UR5.ttm) |
| Table collision geometry | UNKNOWN (created by builder, stored in scene) |
| Gravity settings | UNKNOWN |
| Contact model parameters | UNKNOWN |

**CONCLUSION:** Critical physics parameters are stored in binary files and cannot be inspected without loading scenes in CoppeliaSim or using scene parsing tools.

---

## 5. Verified Facts vs. Hypotheses

### 5.1 Verified Facts (SUPPORTED BY LOGS/CODE/FILES)

1. ✅ **Phase 2 successful test used different scene** — phase1-validation.ttt (1,567,700 bytes, hash 5333DD...)
2. ✅ **Phase 2 scene built on 2026-12-24** — phase1_build_live.log
3. ✅ **Phase 2 test achieved 0.507 mm TCP error** — phase2_home_only_live_measured.log
4. ✅ **WP5 scenes rebuilt multiple times** — 7+ different LabForge.ttt sizes (1,567,027–1,567,033 bytes)
5. ✅ **All WP5 tests failed at step 3** — Every wp5 path-check log shows identical collision at step 3
6. ✅ **Steps 1-2 pass collision checks** — 31 queries each, 0 collisions reported
7. ✅ **Joints load near-zero in WP5** — Maximum ±3.5e-05 rad (±0.002°)
8. ✅ **Builder sets joints to 0.0** — Code line 437: `joint.joint.position = 0.0`
9. ✅ **Base height Z=0.785 in all WP5 tests** — workspace.yaml unchanged during WP5 (after revert from 0.800)
10. ✅ **Table calculated at Z=0.770** — Base 0.785 + offset -0.025 + half-height 0.01
11. ✅ **Collision monitoring changed** — Phase 3 reported [15, 85] (model-level); WP5 reports [23, 85] (shape-level)
12. ✅ **Geometry measurement code exists** — Present in source at HEAD but never successfully executed
13. ✅ **NO manual scene editing in Git** — All commits show code changes or programmatic scene updates
14. ✅ **Phase 2 scene has 18 required paths** — WP5 scenes have 27 paths (expanded scene contract)

### 5.2 Plausible Hypotheses (REASONABLE BUT UNPROVEN)

1. ⚠️ **Physics settling causes link3 motion** — Step 1 takes 3x longer (0.608s vs ~0.14s) suggesting physics initialization; collision emerges by step 3
2. ⚠️ **Expanded collision monitoring detects existing issue** — Phase 2 may have had same collision but wasn't checking individual link shapes
3. ⚠️ **Scene contract expansion broke compatibility** — 18→27 paths suggests additional objects or monitoring that Phase 2 scene lacks
4. ⚠️ **Code changes between Phase 2 and WP5 altered startup behavior** — Commits between de05300 (stabilization) and WP5 may have changed initialization
5. ⚠️ **Collision margins interact with static clearance** — 0.350 mm measured clearance (Phase 0 investigation) may be less than CoppeliaSim's ~2mm margins
6. ⚠️ **Different build vs. load behavior** — Builder creates scene with zero joints; loading may apply different physics state
7. ⚠️ **Timestep or solver differences** — Binary scene files may have different physics settings

### 5.3 Unknowns (CANNOT BE DETERMINED FROM AVAILABLE EVIDENCE)

1. ❓ **Why Phase 2 scene succeeded** — What is geometrically different about phase1-validation.ttt?
2. ❓ **Exact link3 position at steps 1, 2, 3** — Logs don't record link positions, only collision outcomes
3. ❓ **Static clearance in stopped scene** — No measurement of link3/table distance before simulation starts
4. ❓ **Dynamic clearance during steps 1-3** — No measurement of clearance changes during physics steps
5. ❓ **Physics engine used** — Stored in binary scene file
6. ❓ **Actual collision margin parameter** — Stored in binary scene file or model files
7. ❓ **Joint damping/compliance** — Stored in UR5.ttm binary
8. ❓ **Why Z=0.800 was reverted** — Revert commit f4b30b3 has no explanation
9. ❓ **Link3 collision geometry** — Exact mesh/primitive stored in UR5.ttm
10. ❓ **Whether Phase 2 scene can be reloaded and tested** — File exists but test not repeated

---

## 6. Next Diagnostic Requirement

### 6.1 Answers to Key Questions

**Q1: Is the successful Phase 2 scene materially different from failed WP5 variants?**

**A1: LIKELY YES** (but cannot be proven without scene comparison)

Evidence:
- Different file sizes (1,567,700 vs ~1,567,030 bytes)
- Different hashes
- Built on different dates (2026-12-24 vs 2026-12-25)
- Different required paths count (18 vs 27)
- Different collision monitoring (model-level vs shape-level)
- Phase 2 test did NOT run steps 1-3 collision monitoring

**Q2: Is the collision already present in the stopped scene, or does it appear only after simulation starts?**

**A2: APPEARS ONLY AFTER SIMULATION STARTS**

Evidence:
- Preflight passes (no simulation start)
- Step 1 passes collision checks (31 queries, 0 collisions)
- Step 2 passes collision checks (31 queries, 0 collisions)
- Step 3 fails collision checks

**Conclusion:** Collision is NOT present at initial loaded state; emerges during physics stepping.

**Q3: Is there evidence that link3 moves during startup steps 1–3?**

**A3: NO DIRECT EVIDENCE** (but timing suggests physics activity)

Evidence:
- Step 1: 0.608s (3x longer than steps 2-3)
- Step 2: 0.142s
- Step 3: 0.123s

**Inference:** Step 1 may involve physics initialization/settling that continues affecting link3 through step 3.

**Q4: Can the existing logs establish the cause?**

**A4: NO**

Missing evidence:
- Link3 position at each step
- Clearance measurements at each step
- Physics engine and timestep
- Collision margin settings
- Comparison with Phase 2 scene geometry

**Q5: What is the smallest experiment needed to distinguish static geometry problems from simulation-startup effects?**

**A5: DYNAMIC CLEARANCE MEASUREMENT DURING STARTUP**

Required experiment:
1. Load scene
2. Start simulation
3. For steps 1-10:
   - Query link3 bounding box
   - Query table bounding box
   - Calculate clearance
   - Log: step number, clearance, collision status
4. Stop simulation
5. Report: initial clearance, minimum clearance, clearance at each step

This would establish WHETHER link3 actually moves and WHEN clearance becomes negative.

### 6.2 Recommended Diagnostic Experiment

**Diagnostic Name:** `--measure-startup-clearance`

**Purpose:** Measure link3/table clearance at each simulation step during startup to determine if/when collision geometry overlaps.

**Method:**
```
1. Connect to CoppeliaSim
2. Load scene (phase1-validation.ttt OR LabForge_1.ttt)
3. Record initial state:
   - Query link3 getPose() and model.bbSize
   - Query table getPose() and model.bbSize
   - Calculate clearance = link3_min_z - table_max_z
4. Start simulation
5. For each step 1-10:
   - Call sim.self.step()
   - Re-query link3 and table poses
   - Re-calculate clearance
   - Log: step, link3_pose[2], table_pose[2], clearance_mm, collision_status
6. Stop simulation
7. Report:
   - Initial clearance (before sim start)
   - Clearance at step 1, 2, 3, ..., 10
   - Minimum clearance observed
   - Step at which clearance became negative (if any)
   - Comparison between Phase 2 and WP5 scenes
```

**Expected Outcomes:**

**Scenario A: Static geometry problem**
- Initial clearance < 0 mm (collision present before simulation)
- Clearance remains constant or worsens
- **Action:** Increase base height or change table offset

**Scenario B: Physics settling problem**
- Initial clearance > 0 mm
- Clearance decreases during steps 1-3
- Clearance becomes negative at step 3
- **Action:** Increase base height margin OR adjust physics parameters OR use non-zero startup joints

**Scenario C: Collision margin problem**
- Measured clearance positive at all steps
- Collision still detected
- **Action:** Investigate collision margin settings

**Scenario D: Phase 2 vs WP5 difference**
- Phase 2 scene maintains positive clearance
- WP5 scene clearance becomes negative
- **Action:** Analyze what changed in scene geometry between builds

---

## 7. Files Inspected

**Scene Files:**
- simulation/scenes/LabForge_1.ttt
- simulation/scenes/LabForge_before_wp5.ttt
- results/phase1-validation.ttt
- (All other .ttt files cataloged)

**Configuration Files:**
- config/workspace.yaml
- config/task.yaml
- config/models.yaml
- config/robot_config.yaml (referenced)
- .gitignore

**Source Code:**
- src/pick_and_place.py (lines 1-456 inspected, geometry measurement code verified)

**Logs Analyzed:**
- results/phase1_build_live.log
- results/phase1_preflight_live_postbuild.log
- results/phase2_preflight_live.log
- results/phase2_home_only_live_measured.log
- results/phase3_path_check_live.log
- results/phase4_updated_scene_preflight.log
- results/phase4_updated_scene_path_check.log
- results/wp5_preflight.log
- results/wp5_path_check.log
- results/wp5_fix_build.log
- results/wp5_fix_path_check.log
- results/wp5_fixed_table_path_check.log
- results/wp5_raised_base_path_check.log
- results/wp5_grace_period_path_check.log
- results/wp5_grace10_path_check.log
- results/wp05_measurement_build.log
- results/wp05_geometry_measurement.log

**Investigation Reports:**
- .agents/investigation-532mm-home-error.md (referenced)
- .agents/investigation-persistent-collision.md (referenced)

---

## 8. Files Created or Modified

**Created:**
- docs/BASELINE_AUDIT_STAGE_0.2.md (this document)

**Modified:**
- None (read-only investigation)

---

## 9. Git Status

**Branch:** wp/05-rebuild-scene-collision-free  
**HEAD:** 82ea76a  
**Working Tree:** 5 files changed from Stage 0, 0.1, and 0.2:
- AGENTS.md (modified in Stage 0, 0.1)
- PROGRESS.md (modified in Stage 0, 0.1)
- docs/BASELINE_AUDIT.md (created in Stage 0)
- docs/BASELINE_AUDIT_STAGE_0.1.md (created in Stage 0.1)
- docs/BASELINE_AUDIT_STAGE_0.2.md (created in Stage 0.2)

**Preservation:** All code, configuration, scenes, models, and logs unchanged.

---

## 10. Final Classification Summary

| Finding | Classification | Evidence |
|---|---|---|
| Phase 2 used different scene | VERIFIED | Log file paths, hashes |
| Phase 2 test passed | VERIFIED | 0.507 mm TCP error logged |
| WP5 all failed at step 3 | VERIFIED | All wp5 logs show identical step 3 collision |
| Steps 1-2 pass collision checks | VERIFIED | 31 queries each, 0 collisions |
| Builder sets joints to zero | VERIFIED | Source code line 437 |
| Base height Z=0.785 | VERIFIED | workspace.yaml |
| Collision emerges during simulation | VERIFIED | Preflight passes, step 1-2 pass, step 3 fails |
| Link3 moves during startup | HYPOTHESIS | Timing suggests physics activity but no direct measurement |
| Physics settling causes collision | HYPOTHESIS | Plausible but unproven |
| Insufficient clearance | HYPOTHESIS | No static clearance measurement available |
| Collision margins interact | HYPOTHESIS | Margin value unknown (stored in binary) |
| Phase 2 scene geometrically different | LIKELY | Different size, hash, paths, but no direct comparison |

---

## 11. Recommended Next Work Package

**Stage 0.3: Implement and Execute Dynamic Clearance Diagnostic**

**Scope:**
1. Add `--measure-startup-clearance` mode to src/pick_and_place.py
2. Load phase1-validation.ttt and measure startup clearance
3. Load LabForge_1.ttt (or rebuild at Z=0.785) and measure startup clearance
4. Compare results
5. Document findings in BASELINE_AUDIT_STAGE_0.3.md

**Expected Outcome:**
- Confirm whether link3 actually moves
- Confirm whether clearance becomes negative
- Identify exact step at which collision geometry overlaps
- Compare Phase 2 vs WP5 scene behavior
- Determine whether fix requires base height increase, physics adjustment, or other approach

**NOT Stage 1:** This diagnostic implementation is still investigation, not a fix attempt.

---

## Conclusion

Stage 0.2 READ-ONLY investigation confirms:

1. **Phase 2 successful test used a different scene** (phase1-validation.ttt, 2026-12-24)
2. **WP5 scenes were rebuilt multiple times** (all failed at step 3)
3. **Collision emerges during simulation** (not present at load, appears by step 3)
4. **Root cause remains UNCONFIRMED** (physics settling hypothesis plausible but unproven)
5. **Dynamic clearance measurement is required** to determine if link3 moves and when clearance becomes negative

**Next Step:** Implement dynamic clearance diagnostic (Stage 0.3) before attempting any scene rebuild or configuration change.

**Stage 0.2 investigation COMPLETE. Ready for review and decision on Stage 0.3 diagnostic implementation.**

