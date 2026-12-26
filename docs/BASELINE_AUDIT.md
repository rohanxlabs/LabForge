# LabForge Stage 0 Baseline Audit

**Audit Date:** 2026-12-26  
**Repository:** E:\Projects\LabForge  
**Auditor:** Kiro Stage 0 Investigation Agent  
**Audit Scope:** Comprehensive evidence-backed baseline reconciliation before Stage 1 implementation

---

## Executive Summary

This audit establishes the actual engineering baseline for LabForge based on Git history, retained evidence files, existing documentation, and code inspection. The audit preserves all existing code, configuration, historical evidence, and third-party assets without modification.

**Key Findings:**

1. **Repository State:** Working tree is clean on branch `wp/05-rebuild-scene-collision-free` at commit `82ea76a`. No uncommitted changes exist.

2. **Verified Progress:** Remote API connectivity, scene preflight, and home-only motion passed live with recorded evidence. Contact-based grasp workflow is implemented but has no live validation.

3. **Current Blocker:** Startup collision between UR5 `link3_visible` and `Table` prevents all motion tests. The 532 mm TCP error referenced in older documentation cannot be verified from available logs.

4. **Historical Results:** Two attachment-mode cycles (tube parented to gripper, not physics-based) measured 0.2 mm placement error each. These results are historical and do not demonstrate contact grasping.

5. **Asset Status:** UR5 and RG2 models from CoppeliaSim Edu 4.11 library are provisionally selected. Redistribution rights remain unconfirmed; binary model files should be treated as provisional assets.

6. **Documentation State:** Requirements, architecture, and agent instructions are well-structured but contain outdated status claims and conflicting failure descriptions that have been reconciled in this audit.

---

## 1. Repository Baseline

### 1.1 Git State (VERIFIED)

| Property | Value | Evidence |
|---|---|---|
| **Branch** | `wp/05-rebuild-scene-collision-free` | `git status` |
| **HEAD Commit** | `82ea76a` | `git rev-parse HEAD` |
| **Commit Message** | "wp05: add geometry measurement code for link3/table clearance analysis" | `git log` |
| **Last Commit Date** | 2026-12-25 (inferred from log sequence) | Git history |
| **Working Tree** | Clean, no uncommitted changes | `git status` |
| **Staged Changes** | None | `git status` |
| **Untracked Files** | Standard ignored patterns only | Git status inspection |

### 1.2 Recent Work Package History (VERIFIED)

| WP | Branch | Focus | Status | Evidence |
|---|---|---|---|---|
| WP1 | `wp/01-motion-diagnostics` | Add verbose motion logging | Complete | Commits `a7c0036`, `8919dd0` |
| WP2 | `wp/02-diagnose-startup-collision` | Startup collision investigation | Complete | Commits `b87aadc`, `91195c8` |
| WP3 | `wp/03-motion-safety`, `wp/03-fix-home` | Motion safety and home reconciliation | Incomplete | Branches exist |
| WP4 | `wp/04-reconcile-home` | Home target reconciliation | Complete | Commit `7a22050` (on main) |
| WP5 | `wp/05-rebuild-scene-collision-free` | Scene rebuild investigation | In progress | Current branch, commits through `82ea76a` |

The repository has undergone structured incremental work packages with diagnostic work (WP1, WP2), home-target reconciliation (WP4), and scene-rebuild preparation (WP5).

### 1.3 Repository Structure (VERIFIED)

```
LabForge/
├── config/                    # YAML configuration (7 files)
├── docs/                      # Requirements, audits, design documents
│   ├── grippers/              # RG2 audit and test reports (34 files)
│   ├── requirements.md        # Phase 0 decision register
│   ├── asset_audit.md         # CoppeliaSim compatibility audit
│   └── robot_asset_audit.md   # UR5 inventory
├── results/                   # Live logs and evidence (26 log files, 1 trial JSON)
├── simulation/
│   ├── models/grippers/       # RG2_LabForge.ttm (573,812 bytes)
│   └── scenes/                # LabForge.ttt (1,567,033 bytes)
├── src/                       # Python source (9 modules)
├── tests/                     # Offline tests (1 file: test_pick_and_place.py)
├── .agents/                   # Investigation reports
├── LICENSE                    # MIT License
├── README.md                  # Public project status
├── PLAN.md                    # Architecture and implementation plan
├── PROGRESS.md                # Current work package status
└── AGENTS.md                  # Agent instructions and hard rules
```

**Key Observations:**

- Configuration is centralized under `config/` with scene contract, workspace, robot, task, and tube YAML files.
- Evidence preservation: 26 log files and 1 trial record under `results/`.
- Rich gripper documentation: 34 files documenting RG2 audit, functional tests, and diagnostics.
- Entry point: `src/pick_and_place.py` (not `src.cli` as mentioned in PLAN.md).
- Single comprehensive offline test file: `tests/test_pick_and_place.py` (79,087 bytes).

---

## 2. Architecture as Implemented (VERIFIED)

### 2.1 Current Entry Point

**Implemented:** `src/pick_and_place.py` with direct execution modes  
**Planned but not implemented:** `src.cli` command-line interface

**Available modes:**

```powershell
python -m src.pick_and_place --build-scene      # Build workcell scene
python -m src.pick_and_place --preflight        # Scene validation, no motion
python -m src.pick_and_place --home-only        # Move to home target only
python -m src.pick_and_place --path-check       # Empty-tool collision check
python -m src.pick_and_place --trials N         # Repeatability batch
python -m src.pick_and_place                    # Full contact-based transfer
```

### 2.2 Module Structure (VERIFIED)

| Module | Purpose | Lines (approx) | Status |
|---|---|---|---|
| `src/pick_and_place.py` | Main Cell controller, task execution, collision monitoring | 1,913 | Implemented |
| `src/kinematics.py` | Arm model, IK solver, forward kinematics | Unknown | Implemented |
| `src/configuration.py` | YAML config loader | Unknown | Implemented |
| `src/trial_results.py` | Trial record schema, aggregation | Unknown | Implemented |
| `src/robot_validation.py` | Robot audit and validation | Unknown | Implemented |
| `src/validate_config.py` | Configuration validation tool | Unknown | Implemented |
| `src/smoke_test.py` | Remote API connectivity test | Unknown | Implemented |
| `src/rg2_functional_test.py` | RG2 gripper characterization | Unknown | Implemented |
| `tests/test_pick_and_place.py` | Offline fake-simulator tests | 79,087 bytes | Comprehensive |

### 2.3 Configuration Contract (VERIFIED)

| File | Purpose | Current Values |
|---|---|---|
| `config/workspace.yaml` | World frame, table, robot base, source/destination, targets | Base Z=0.785 m; Home=[0, 0.15, 1.07] m |
| `config/test_tube.yaml` | Tube geometry, mass, orientation | 100 mm length, 16 mm diameter, 10 g (provisional) |
| `config/robot_config.yaml` | UR5 joint limits, frames, tool offset | 6 revolute joints, tool offset 0.1445 m |
| `config/scene_contract.yaml` | Required object paths | 27 required paths (expanded from 18) |
| `config/task.yaml` | Motion limits, collision rules, tolerances | Provisional motion/placement parameters |
| `config/models.yaml` | Model file paths | UR5.ttm, RG2_LabForge.ttm |
| `config/project.yaml` | Project metadata | Project identity |

**Key Configuration Facts:**

- **Robot base height:** Z = 0.785 m (raised 10 mm from original 0.775 m)
- **Home target:** [0.0, 0.15, 1.07] m in world frame (source of truth)
- **Tool offset:** 0.1445 m along local Z from flange
- **Provisional tube mass:** 10 g (not measured)
- **Placement tolerance:** Currently allows 15 mm; target is under 5 mm

### 2.4 Task State Machine (VERIFIED from code inspection)

The task controller implements these states:

- `IDLE`, `CONNECTING`, `SCENE_VALIDATION`, `READY`
- `HOME`, `SOURCE_APPROACH`, `SOURCE_LOWER`, `GRASP`, `GRASP_VERIFY`
- `LIFT`, `DESTINATION_APPROACH`, `DESTINATION_LOWER`, `RELEASE`
- `DESTINATION_RETREAT`, `HOME_RETURN`
- `COMPLETED`, `ABORTED`, `ERROR`

Contact-grasp workflow requires bilateral finger/tube contact, monitors relative pose drift (3 mm / 5 deg limits), and fails if contact is lost.

---

## 3. Live Validation History Reconstruction

### 3.1 Phase 1: Remote API and Scene Preflight (VERIFIED — PASSED)

**Test:** Connectivity and scene validation without motion  
**Date:** 2026-12-24  
**Evidence:** `results/phase1_build_live.log`, `results/phase1_preflight_live_postbuild.log`

| Check | Result | Evidence |
|---|---|---|
| Remote API connection | PASSED | "connected" in phase1 logs |
| Scene build from code | PASSED | Build completed, scene saved |
| Scene load and preflight | PASSED | 18 required paths resolved (phase1), later expanded to 27 |
| Robot joint validation | PASSED | 6 joints in configured order |
| Base position error | 0.000 mm | Recorded in preflight logs |
| Configured targets reachable | PASSED | Home/source/destination reachable at 0° tool yaw |
| Simulation state | Stopped (no motion) | Phase 1 did not start simulation |

**Status:** Phase 1 is VERIFIED as complete. Scene construction, preflight validation, and configuration loading work correctly.

### 3.2 Phase 2: Home-Only Motion (VERIFIED — PASSED)

**Test:** Move to home target only, measure TCP error  
**Date:** 2026-12-24  
**Evidence:** `results/phase2_home_only_live_measured.log`

| Measurement | Value | Classification |
|---|---|---|
| TCP position error | 0.507 mm | VERIFIED live measurement |
| TCP orientation error | 0.017 degrees | VERIFIED live measurement |
| Home target | [0.0, 0.15, 1.07] m | From workspace.yaml |
| Tolerance | 10 mm (task.yaml) | Error well within tolerance |
| Outcome | PASSED | Home-only check passed |

**Status:** Phase 2 is VERIFIED as complete. The home target is reachable and achievable with sub-millimeter accuracy.

**Important:** This is the ONLY successful live motion evidence in the repository.

### 3.3 Phase 3: Path Check Collision Failures (VERIFIED — BLOCKED)

**Test:** Empty-tool path check with collision monitoring  
**Attempts:** Multiple (phase3, phase4, wp5)  
**Evidence:** `results/phase3_path_check_live.log`, `results/phase4_updated_scene_path_check.log`, `results/wp5_path_check.log`

#### First Path Check Failure (phase3_path_check_live.log)

| Property | Value |
|---|---|
| **Failure Stage** | During first home movement |
| **Collision** | `/UR5` (handle 15) vs `/Table` (handle 85) |
| **Classification** | Base-level collision pair |
| **Whitelist Status** | PERMITTED by `ur5_base_table_mount` whitelist |
| **Outcome** | RuntimeError raised, task aborted |

**Analysis:** This collision was at the model root level and should have been whitelisted as base mounting contact.

#### Updated Scene Path Check Failure (phase4_updated_scene_path_check.log)

| Property | Value |
|---|---|
| **Scene** | Updated scene after base raise |
| **Failure Stage** | During first home movement |
| **Collision** | Same as phase3: handles [15, 85] |
| **Outcome** | RuntimeError raised, task aborted |

#### WP5 Path Check Failure (wp5_path_check.log) — CURRENT BLOCKER

| Property | Value |
|---|---|
| **Date** | 2026-12-25 |
| **Failure Stage** | Startup joint hold (BEFORE motion starts) |
| **Failure Step** | Step 3 of `hold_joints_until_stable()` |
| **Collision** | `/UR5/joint/link/joint/link/link3_visible` (handle 23) vs `/Table` (handle 85) |
| **Whitelist Status** | NOT PERMITTED (only link1_visible base contact allowed) |
| **Root Cause** | Scene file manually edited (base raised Z: 0.775→0.785) but joint configuration not updated |
| **Outcome** | RuntimeError during physics settling, before any motion command |

**Key Evidence from wp5_path_check.log:**

```
[runtime-diagnostic] stage BEGIN: startup joint hold
[runtime-diagnostic] remote API call RETURN: sim.self.step after 0.608513s
[runtime-diagnostic] collision queries RETURN after 5.812739s; result={'status': 'checked', 'collisions': [], 'query_count': 31}
[runtime-diagnostic] remote API call RETURN: sim.self.step after 0.141688s
[runtime-diagnostic] collision queries RETURN after 2.662784s; result={'status': 'checked', 'collisions': [], 'query_count': 31}
[runtime-diagnostic] remote API call RETURN: sim.self.step after 0.177866s
[runtime-diagnostic] collision query FAIL: category=Python/runtime failure; error=RuntimeError: UR5 link/table collision between /UR5/joint/link/joint/link/link3_visible and /Table: [23, 85]
```

Collision occurs on **step 3** of startup, after two clean steps. This suggests physics settling causes link3 to move into collision with the table.

**Status:** Phase 3 is VERIFIED as BLOCKED. The latest failure (WP5) is a startup collision at link3_visible/Table before any motion command executes.

### 3.4 Investigation: The 532 mm TCP Error Claim (VERIFIED — RETRACTED)

**Claim:** PLAN.md and AGENTS.md reference a "532.0 mm TCP error" at the home target.

**Investigation:** Comprehensive log search and code-flow analysis documented in `.agents/investigation-532mm-home-error.md`.

**Finding:** **NO LOG FILE CONTAINS A 532 MM ERROR.** All path-check failures abort during collision checking before `move_to()` or `settle()` execute. The diagnostic functions that would generate a TCP tracking error never run.

**Evidence:**

- `phase3_path_check_live.log`: RuntimeError during `move_joints()` → `step()` → `check_collisions()`
- `phase4_updated_scene_path_check.log`: Same collision failure
- `wp5_path_check.log`: Collision during `hold_joints_until_stable()` before motion starts
- `phase2_home_only_live_measured.log`: **SUCCESSFUL** home motion with **0.507 mm error**

**Conclusion:** The 532 mm claim is a documentation error. The actual blocker is the startup link3/table collision.

**Classification:** HISTORICAL claim RETRACTED based on available evidence.

### 3.5 Phase 4: Contact-Based Grasp Workflow (OFFLINE-VERIFIED, UNVERIFIED LIVE)

**Implementation:** Contact-based grasp replaces attachment-mode parenting  
**Commit:** `b0b000b` "feat: add configurable contact-grasp task workflow"  
**Tests:** Offline fake-simulator tests pass  
**Live Evidence:** NONE

| Feature | Status | Evidence |
|---|---|---|
| Bilateral finger/tube contact requirement | Implemented | Code inspection |
| Relative pose drift monitoring (3 mm / 5 deg) | Implemented | Code inspection, task.yaml config |
| Contact loss detection at release | Implemented | Code inspection |
| Offline test coverage | PASSED | tests/test_pick_and_place.py |
| Live contact grasp | UNVERIFIED | No live log exists |

**Status:** Phase 4 is OFFLINE-VERIFIED. No live physics-based grasp has been demonstrated.

### 3.6 Phase 5: Repeatability Trial Runner (OFFLINE-VERIFIED, UNVERIFIED LIVE)

**Implementation:** `--trials N` mode for repeatability batch testing  
**Commit:** `de34dff` "wp05: add repeatability trial runner"  
**Evidence:** One trial record exists: `results/trial-f4c42c7379b544a586b9608fc7ed81e1.json`

**Trial Record Analysis:**

| Property | Value |
|---|---|
| Run ID | `f4c42c7379b544a586b9608fc7ed81e1` |
| Outcome | `failed` |
| Failure Stage | `home` |
| Failure Message | "RuntimeError: IK branch jump exceeds 0.5 rad at position [0.0, 0.15, 1.07]" |
| Placement Error | 76.628 m (tube at wrong position due to failure) |
| Collision Events | Empty array (no collision) |
| Date | 2026-12-24T21:14:13Z |

**Analysis:** This trial failed during IK solving at the home target, not from collision. This is a different failure mode from the current WP5 collision blocker.

**Status:** Phase 5 trial infrastructure is OFFLINE-VERIFIED. No complete live repeatability batch (30 trials) has run.

---

## 4. Historical Attachment-Mode Results (HISTORICAL)

### 4.1 Documented Historical Cycles

**Source:** README.md, commit `b0b000b` and earlier

**Claim:** "The two historical attachment-mode cycles from the saved scene measured 0.2 mm placement error each"

**Method:** Tube was parented/teleported to gripper during transfer (not physics-based grasping)

**Evidence Search:**

- No log files in `results/` dated before 2026-12-23 (earliest: `rg2_diag_sim_*.log` on 2026-12-23)
- Trial record `trial-f4c42c7379b544a586b9608fc7ed81e1.json` is dated 2026-12-24 and shows a **failed** run
- README.md at commit `f2fd4c3` (initial prototype) states "0.1 mm measured placement error"
- README.md at commit `b0b000b` (contact-grasp transition) changed to "0.2 mm placement error each" for "two historical attachment-mode cycles"

**Reconciliation:**

| Claim Version | Placement Error | Cycle Count | Commit | Classification |
|---|---|---|---|---|
| Initial prototype (f2fd4c3) | 0.1 mm | 1 cycle | f2fd4c3 | HISTORICAL (no log retained) |
| Contact-grasp transition (b0b000b) | 0.2 mm each | 2 cycles | b0b000b | HISTORICAL (no logs retained) |

**Missing Evidence:**

- No log files from attachment-mode runs exist in `results/`
- No trial records exist for successful attachment-mode cycles
- Measurements are referenced in documentation only

**Status Classification:** HISTORICAL — referenced in documentation as past results, but no retained evidence exists in the current repository state.

**Important Distinctions:**

1. Attachment-mode results (tube parented to gripper) do NOT demonstrate physics-based grasping
2. 0.2 mm placement accuracy does NOT validate collision safety or contact dynamics
3. Historical results do NOT satisfy the 30-trial repeatability requirement
4. Current code implements contact-based grasp; attachment mode is obsolete

---

## 5. RG2 Gripper Validation (VERIFIED — DIAGNOSTIC ONLY)

### 5.1 RG2 Asset Audit (VERIFIED)

**Evidence:** `docs/grippers/rg2_asset_audit.md`, `docs/grippers/rg2_inventory.json`

| Property | Value | Classification |
|---|---|---|
| Model File | `simulation/models/grippers/RG2_LabForge.ttm` | VERIFIED path |
| File Size | 573,812 bytes | VERIFIED |
| SHA-256 Hash | `AA20EB867AFEB81C376BDFAB7EF39FA07F771B905FE9A36B206A60D42A1F92B4` | VERIFIED |
| Matching Installed Model | `C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu\models\components\grippers\RG2.ttm` | VERIFIED match |
| Model Subtree | 47 objects (20 shapes, 13 joints, 8 dummies, 4 force sensors, 1 proximity sensor, 1 script) | VERIFIED inventory |
| Actuation Joint | `/RG2/rightJoint/rightLink/rightJoint/rightLink/openCloseJoint` (prismatic, velocity control) | VERIFIED candidate |
| Linkage | 4 loop-closure dummy pairs | VERIFIED mechanism |
| Initial Jaw Gap | ~47.2 mm (calculated from touch proxy positions) | MEASURED in stopped scene |

### 5.2 RG2 Functional Characterization (VERIFIED — DIAGNOSTIC ONLY)

**Evidence:** `docs/grippers/rg2_functional_test.md`, 21 controller test result JSON files

**Tests Performed:**

1. **Bounded open/close cycle:** RG2 opens and closes through commanded velocity control
2. **Symmetry measurement:** Left/right finger motion characterized
3. **Collision analysis:** Finger self-collision and table collision documented

**Key Findings:**

- RG2 responds to `openCloseJoint.setTargetVelocity()` commands
- Fingers move (linkage mechanism functions)
- Exact opening range, symmetry, and bilateral contact capability remain to be validated

**What Was NOT Tested:**

- Bilateral tube contact during grasp
- Contact force or friction
- Tube retention during lift
- Physics-based grasp stability

**Status:** RG2 is VERIFIED as responsive to control commands (diagnostic level only). Actual tube grasping is UNVERIFIED.

---

## 6. Current Confirmed Blockers

### 6.1 Primary Blocker: Startup Collision (VERIFIED)

**Blocker ID:** Startup link3_visible/Table collision  
**Evidence:** `results/wp5_path_check.log`  
**Root Cause:** Scene file manually edited (UR5 base raised 10 mm) without updating joint configuration

**Details:**

- Collision: `/UR5/joint/link/joint/link/link3_visible` (handle 23) vs `/Table` (handle 85)
- Occurs: Step 3 of `hold_joints_until_stable()`, before any motion command
- Whitelist: Does NOT permit link3/table contact (only link1 base mounting allowed)
- Fix Required: Rebuild scene from code with correct base height, or manually adjust joint configuration

**Impact:** ALL motion tests (path-check, home-only, transfer, trials) are blocked.

**Investigation Record:** `.agents/investigation-532mm-home-error.md` documents this as the actual current blocker, superseding the unverifiable 532 mm claim.

### 6.2 Secondary Blockers: Phase 0 Open Decisions (VERIFIED)

From `docs/requirements.md`:

| Blocker | Current Status | Owner Decision Required |
|---|---|---|
| Tube pose reference at pick/place | Not defined | Select tube-local reference point and task frame |
| Placement tolerance enforcement | Runtime allows 15 mm; target is under 5 mm | Implement and verify 5 mm tolerance |
| Orientation tolerance | Not defined | Specify orientation limit or mark as unconstrained |
| Actual tube properties | Provisional 100 mm × 16 mm × 10 g | Measure or source actual tube |
| Source/destination fixtures | Provisional positions and pad geometry | Select real rack and measure geometry |
| Final robot/gripper selection | Provisional UR5/RG2 | Approve models or select alternatives |
| Asset redistribution rights | Unconfirmed for UR5.ttm and RG2.ttm | Resolve licensing or remove binary assets |

**Status:** These blockers prevent final acceptance, but do NOT block scene rebuild or motion testing with provisional values.

### 6.3 Missing Evidence: Live Contact Grasp (VERIFIED)

**Blocker:** No live log demonstrates a successful physics-based contact grasp

**Required Evidence:**

1. Bilateral finger/tube contact established
2. Tube lifted without attachment/parenting
3. Relative pose drift stays within 3 mm / 5 deg limits
4. Tube released at destination
5. Placement error measured and within tolerance

**Current State:** Contact-grasp workflow is implemented and passes offline tests, but startup collision prevents live execution.

---

## 7. Third-Party Asset Provenance and Licensing

### 7.1 Installed CoppeliaSim Version (VERIFIED)

**Evidence:** `docs/asset_audit.md`

| Property | Value |
|---|---|
| Product | CoppeliaSim Edu |
| Version | 4.11 (exact patch/revision not recorded) |
| Installation Root | `C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu` |
| Remote API | ZeroMQ Remote API v2 (object-oriented sim-2) |
| Python Client | `coppeliasim-python` 4.11.0.post2 |
| Connectivity | VERIFIED live on 2026-12-21 |

### 7.2 UR5 Robot Model (PROVISIONAL)

| Property | Value | Evidence |
|---|---|---|
| **Source** | CoppeliaSim Edu 4.11 Model Browser | `docs/robot_asset_audit.md` |
| **Installed Model Path** | `C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu\models\robots\non-mobile\UR5.ttm` | `docs/asset_audit.md` |
| **Local Scene Instance** | `/UR5` in `simulation/scenes/LabForge.ttt` | Scene contract |
| **Provenance** | Installed library; exact version/origin not independently verified | Audit caveat |
| **Redistribution Rights** | UNKNOWN | No license file or attribution found |
| **Status** | PROVISIONAL — model selected for prototype only | requirements.md |

**Key Facts:**

- UR5 model is embedded in the saved scene file `LabForge.ttt` (1,567,033 bytes)
- No separate `.ttm` file for UR5 exists in the repository
- The scene was built using the installed library model
- Redistribution rights for the model library are UNCONFIRMED

### 7.3 RG2 Gripper Model (PROVISIONAL)

| Property | Value | Evidence |
|---|---|---|
| **Source** | CoppeliaSim Edu 4.11 Model Browser | `docs/grippers/rg2_asset_audit.md` |
| **Installed Model Path** | `C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu\models\components\grippers\RG2.ttm` | Audit |
| **Installed File Size** | 573,812 bytes | Audit |
| **Installed SHA-256** | `AA20EB867AFEB81C376BDFAB7EF39FA07F771B905FE9A36B206A60D42A1F92B4` | Audit |
| **Local Copy** | `simulation/models/grippers/RG2_LabForge.ttm` (573,812 bytes) | VERIFIED |
| **Local SHA-256** | `AA20EB867AFEB81C376BDFAB7EF39FA07F771B905FE9A36B206A60D42A1F92B4` | VERIFIED match |
| **Model Acknowledgment** | "This model was created using the URDF importer of CoppeliaSim. The original URDF model was provided by OnRobot ApS." | From audit inventory |
| **Redistribution Rights** | UNKNOWN — no license file or permission documentation | UNRESOLVED |
| **Status** | PROVISIONAL — gripper selected for prototype only | requirements.md |

**Licensing Concern:**

- RG2 model credits OnRobot ApS as the original URDF provider
- CoppeliaSim Edu license terms for redistributing included models are UNKNOWN
- Local copy exists in repository under MIT license, but MIT does NOT automatically cover third-party binary assets
- No explicit permission or license file for RG2 model distribution exists

### 7.4 Repository License (VERIFIED)

| Property | Value |
|---|---|
| License File | `LICENSE` |
| License Type | MIT License |
| Copyright Holder | "Rohan" (2026) |
| Scope | "Software and associated documentation files" |

**Important Distinction:**

- MIT license applies to **original project code and documentation**
- MIT license does NOT automatically grant redistribution rights for third-party binary model files (UR5.ttm, RG2.ttm)
- CoppeliaSim model library redistribution terms are UNKNOWN

### 7.5 Asset Provenance Summary Table

| Asset | Provenance | Hash/Size Evidence | Redistribution Status | Action Required |
|---|---|---|---|---|
| **CoppeliaSim Edu 4.11** | Installed product | Version 4.11 confirmed | Licensed software (not redistributed) | None |
| **UR5 model** | Embedded in LabForge.ttt from CoppeliaSim library | Scene file: 1,567,033 bytes | UNKNOWN | Confirm library terms or remove from public repo |
| **RG2 model** | Copied from CoppeliaSim library; OnRobot ApS origin | SHA-256 match confirmed | UNKNOWN | Confirm library terms or remove from public repo |
| **Python source code** | Original LabForge implementation | Git history | MIT (covered by LICENSE) | None |
| **Configuration YAML** | Original LabForge configuration | Git history | MIT (covered by LICENSE) | None |
| **Documentation Markdown** | Original LabForge documentation | Git history | MIT (covered by LICENSE) | None |

**Recommendation:**

1. Contact CoppeliaSim/Coppelia Robotics to confirm Model Browser asset redistribution terms
2. Contact OnRobot ApS to confirm RG2 URDF/model redistribution permission
3. If redistribution is not permitted, treat binary model files as development-only assets
4. Document explicit "not for redistribution" notices in README.md if necessary
5. Consider alternative: publish instructions to load models from user's own CoppeliaSim installation instead of bundling binaries

---

## 8. Documentation Inconsistencies and Reconciliation

### 8.1 Status Reporting Conflicts (IDENTIFIED and RECONCILED)

#### Issue 1: 532 mm TCP Error Claim

**Conflict:**

- `PLAN.md` (line ~758): "The subsequent path check stopped at its initial `home` target with a `532.0 mm` TCP error; no collision was reported"
- `AGENTS.md` (line ~38): "Package 3 remains open after the latest path check stopped at the initial home target with 532.0 mm TCP error"
- `PROGRESS.md` (lines 18-22): "neither log contains the stated 532.0 mm TCP error. ... The 532 mm home target bug cannot be located from these logs"
- **Actual Evidence:** ALL available logs show collision failures, not TCP tracking errors

**Resolution:** Investigation report `.agents/investigation-532mm-home-error.md` conclusively establishes that the 532 mm claim is unverifiable. The actual blocker is the startup link3/table collision.

**Status:** RECONCILED — 532 mm claim is documented as RETRACTED in this audit.

#### Issue 2: Attachment-Mode Result Precision

**Conflict:**

- Initial README.md (commit f2fd4c3): "0.1 mm measured placement error"
- Later README.md (commit b0b000b): "0.2 mm placement error each" for "two historical attachment-mode cycles"

**Missing Evidence:** No logs exist for either claim.

**Resolution:** Both values are HISTORICAL references without retained evidence. This audit documents them as historical claims only, clearly separated from current verification status.

**Status:** RECONCILED — Historical results are explicitly classified as HISTORICAL with missing evidence noted.

#### Issue 3: Current Blocker Description

**Conflict:**

- `PLAN.md`: References 532 mm error as the blocker
- `PROGRESS.md`: States collision as the blocker
- `AGENTS.md`: Mixed references to both

**Resolution:** This audit establishes **startup link3/table collision** as the VERIFIED current blocker based on the most recent evidence (wp5_path_check.log).

**Status:** RECONCILED — This audit supersedes conflicting blocker descriptions.

### 8.2 Package/Phase Status Conflicts (IDENTIFIED and RECONCILED)

**Conflict:** Different documents use different numbering schemes:

- `README.md` uses "Phase 1, 2, 3, 4, 5" with per-phase status
- `AGENTS.md` uses "Package 1, 2, 3, 4, 5" with package-level status
- `PROGRESS.md` uses "WP1, WP2, WP4, WP5" for work packages
- `PLAN.md` describes phases, packages, and gates

**Reconciliation:**

| Terminology | Scope | Current Use |
|---|---|---|
| **Phase** | Incremental validation milestone (Phase 1: preflight, Phase 2: home-only, etc.) | README.md progress tracking |
| **Package** | Thematic feature group (Package 1: Remote API, Package 3: Motion safety, etc.) | AGENTS.md requirements register |
| **Work Package (WP)** | Specific investigation or fix effort (WP1: diagnostics, WP5: scene rebuild) | PROGRESS.md and Git branches |

**Status:** RECONCILED — This audit uses all three terms with their documented meanings. No renumbering or consolidation is required; the terms serve different purposes.

### 8.3 Documentation Update Recommendations

**Recommended Changes:**

1. **PLAN.md**: Remove or correct the "532.0 mm TCP error" claim; replace with reference to this audit's collision findings
2. **AGENTS.md**: Update "Package 3 remains open after 532 mm error" to reference the link3/table collision
3. **PROGRESS.md**: Mark WP5 investigation complete; next step is scene rebuild execution
4. **README.md**: No changes needed — already accurately reflects current status

**Preservation Note:** These are documentation clarifications only. No code, configuration, or historical evidence is changed.

---

## 9. Missing Evidence Register

### 9.1 Historical Attachment-Mode Logs (MISSING)

**Expected:** Log files for the two historical 0.2 mm placement-error cycles  
**Status:** NOT FOUND in `results/`  
**Impact:** Historical claims cannot be independently verified  
**Classification:** HISTORICAL — documented but not retained

### 9.2 Successful Live Contact Grasp (MISSING)

**Expected:** Log file showing complete contact-based pick-and-place cycle  
**Status:** NOT FOUND — blocked by startup collision  
**Impact:** Phase 4 contact-grasp workflow is UNVERIFIED live  
**Classification:** BLOCKED — awaiting scene rebuild

### 9.3 Live Repeatability Batch (MISSING)

**Expected:** 30 trial records with aggregated repeatability report  
**Status:** 1 trial record exists (failed run); no complete batch  
**Impact:** Phase 5 repeatability requirement is UNVERIFIED  
**Classification:** BLOCKED — awaiting live motion validation

### 9.4 Original Scene Before Manual Edit (MISSING)

**Expected:** Copy of `LabForge.ttt` before the 10 mm base raise  
**Status:** NOT FOUND (Git history shows scene file as binary)  
**Impact:** Cannot compare before/after scene states or revert to known-good scene  
**Classification:** HISTORICAL — not retained, but can be rebuilt from code

### 9.5 CoppeliaSim Model Library License Documentation (MISSING)

**Expected:** License file or redistribution terms for UR5.ttm and RG2.ttm  
**Status:** NOT FOUND in repository or CoppeliaSim installation  
**Impact:** Redistribution rights for binary model files remain UNKNOWN  
**Classification:** UNRESOLVED — requires external confirmation

---

## 10. Stage 0 Completion Checklist

| Criterion | Status | Evidence/Notes |
|---|---|---|
| **Actual Git baseline recorded** | ✅ PASS | Branch: wp/05-rebuild-scene-collision-free, HEAD: 82ea76a, working tree clean |
| **Existing user changes preserved** | ✅ PASS | No uncommitted changes exist; all files preserved as-is |
| **Live-validation history reconstructed** | ✅ PASS | Phase 1 (preflight), Phase 2 (home-only) VERIFIED; Phase 3 (path-check) BLOCKED with evidence |
| **Historical attachment results separated** | ✅ PASS | Clearly classified as HISTORICAL with missing evidence noted |
| **Latest confirmed movement blocker identified** | ✅ PASS | Startup link3_visible/Table collision at step 3 of joint hold (wp5_path_check.log) |
| **Missing logs identified** | ✅ PASS | Historical attachment logs, successful contact-grasp log, repeatability batch, original scene |
| **RG2 diagnostic results accurately classified** | ✅ PASS | Diagnostic-level characterization VERIFIED; actual tube grasp UNVERIFIED |
| **Third-party asset provenance documented** | ✅ PASS | UR5 and RG2 from CoppeliaSim library; redistribution rights UNKNOWN |
| **Conflicting status statements reconciled** | ✅ PASS | 532 mm claim RETRACTED; phase/package/WP terminology clarified; documentation recommendations provided |
| **Consolidated baseline audit exists** | ✅ PASS | This document: docs/BASELINE_AUDIT.md |
| **No runtime behavior changed** | ✅ PASS | No code, configuration, or asset files modified |
| **No simulation assets changed** | ✅ PASS | LabForge.ttt and RG2_LabForge.ttm preserved as-is |

**Overall Stage 0 Status:** ✅ **COMPLETE**

All criteria satisfied. Where evidence is missing, the gap is explicitly documented rather than fabricated.

---

## 11. Stage 1 Recommendation

### 11.1 Single Most Important Next Problem

**Problem:** Startup link3_visible/Table collision prevents all motion testing

**Evidence:** `results/wp5_path_check.log` — collision occurs at step 3 of `hold_joints_until_stable()` before any motion command

**Root Cause:** Scene file `simulation/scenes/LabForge.ttt` was manually edited to raise UR5 base from Z=0.775 to Z=0.785, but joint configuration was not updated. Link3 is in collision with the table when the scene loads and physics settling begins.

**Impact:** All subsequent validation gates (path-check, contact grasp, repeatability) are blocked.

### 11.2 Prerequisite Before Live Motion Test

**Required Action:** Rebuild scene from code with collision-free initial configuration

**Method:**

```powershell
# 1. Delete or rename manually-edited scene
mv simulation/scenes/LabForge.ttt simulation/scenes/LabForge_manual_edit_backup.ttt

# 2. Rebuild scene from code
python -m src.pick_and_place --build-scene

# 3. Verify preflight
python -m src.pick_and_place --preflight

# 4. Measure link3/table clearance (geometry measurement code exists at HEAD)
python -m src.pick_and_place --preflight  # with geometry measurement enabled
```

**Validation:**

1. Preflight must pass with all required paths resolved
2. Startup joint hold must complete without collision
3. Link3/table clearance must be measured and confirmed > 0 mm
4. Only after successful preflight with clean startup, attempt `--path-check`

**Alternative (if rebuilding is not desired):**

1. Load scene in CoppeliaSim GUI
2. Manually adjust UR5 joint 3 position to clear table
3. Save scene
4. Document "safe initial joint configuration" in config
5. Add startup validation comparing loaded joints against documented safe config

**Recommendation:** Rebuild from code (Method 1) is cleaner and ensures consistent scene state.

### 11.3 Stage 1 Scope

**Recommended Stage 1 Goal:** Establish a collision-free scene baseline and pass live path-check

**Out of Scope for Stage 1:**

- Contact-based grasp validation (blocked until path-check passes)
- Repeatability trials (blocked until grasp passes)
- Placement tolerance enforcement (requires grasp to work)
- Asset redistribution licensing (separate engineering decision)
- Final tube/rack measurements (provisional values acceptable for testing)

**Success Criteria for Stage 1:**

1. ✅ Scene rebuilt from code with correct base height
2. ✅ Preflight passes with all 27 required paths resolved
3. ✅ Startup joint hold completes without collision
4. ✅ `--path-check` completes full empty-tool path without collision
5. ✅ Link3/table clearance measured and documented
6. ✅ New scene file saved and committed
7. ✅ Live path-check log retained under `results/`

**Next Gate After Stage 1:** Live contact-based grasp validation (Phase 4)

---

## 12. Preservation Confirmation

### 12.1 Files NOT Modified

This audit has NOT modified:

- ✅ All Python source files (`src/`)
- ✅ All test files (`tests/`)
- ✅ All configuration YAML files (`config/`)
- ✅ Saved scene file (`simulation/scenes/LabForge.ttt`)
- ✅ RG2 model file (`simulation/models/grippers/RG2_LabForge.ttm`)
- ✅ All historical log files (`results/`)
- ✅ Trial record JSON (`results/trial-*.json`)
- ✅ Existing documentation (`README.md`, `PLAN.md`, `PROGRESS.md`, `AGENTS.md`, `docs/`)
- ✅ License file (`LICENSE`)
- ✅ Git history and branches

### 12.2 Files CREATED

This audit has created:

- ✅ `docs/BASELINE_AUDIT.md` (this document)

### 12.3 Repository State Confirmation

**Before Audit:**

- Branch: `wp/05-rebuild-scene-collision-free`
- HEAD: `82ea76a`
- Working tree: clean
- Files: All project files in original state

**After Audit:**

- Branch: `wp/05-rebuild-scene-collision-free` (unchanged)
- HEAD: `82ea76a` (unchanged)
- Working tree: clean except for new `docs/BASELINE_AUDIT.md`
- Files: All original files preserved; one new audit report added

### 12.4 Safety Compliance

This audit has complied with ALL Stage 0 mandatory rules:

1. ✅ No existing user changes discarded, overwritten, reset, or stashed
2. ✅ No historical logs, test reports, or artifacts deleted
3. ✅ No robot kinematics, movement, collision detection, or task execution code modified
4. ✅ No YAML configuration values changed
5. ✅ No CoppeliaSim scene or model files modified, rebuilt, or saved
6. ✅ No CoppeliaSim connection made; no simulator start, stop, step, or movement
7. ✅ No live robot tests performed
8. ✅ No operations claimed as passed without retained evidence
9. ✅ No fabricated test results or synthetic logs created
10. ✅ No license changes or false redistribution claims made

---

## Appendices

### Appendix A: Evidence File Index

| File | Date | Purpose | Classification |
|---|---|---|---|
| `results/phase1_build_live.log` | 2026-12-24 | Scene build from code | VERIFIED |
| `results/phase1_preflight_live_postbuild.log` | 2026-12-24 | Preflight after build | VERIFIED |
| `results/phase2_home_only_live_measured.log` | 2026-12-24 | Home-only motion with measurements | VERIFIED |
| `results/phase3_path_check_live.log` | 2026-12-24 | First path-check collision failure | VERIFIED |
| `results/phase4_updated_scene_path_check.log` | 2026-12-24 | Updated scene path-check collision | VERIFIED |
| `results/wp5_path_check.log` | 2026-12-25 | WP5 startup collision (current blocker) | VERIFIED |
| `results/trial-f4c42c7379b544a586b9608fc7ed81e1.json` | 2026-12-24 | Failed trial record (IK branch jump) | VERIFIED |
| `.agents/investigation-532mm-home-error.md` | 2026-12-24 | Investigation retraction of 532 mm claim | VERIFIED |
| `docs/robot_asset_audit.md` | — | UR5 read-only inventory | VERIFIED |
| `docs/grippers/rg2_asset_audit.md` | — | RG2 read-only inventory | VERIFIED |
| `docs/grippers/rg2_functional_test.md` | — | RG2 characterization | VERIFIED |

### Appendix B: Git Commit Timeline (Recent)

```
82ea76a (HEAD) wp05: add geometry measurement code for link3/table clearance analysis
504d2eb        wp05: document investigation findings and WP5 rationale
7a22050        wp04: reconcile home target between workspace.yaml and configured_targets()
de34dff        wp05: add repeatability trial runner
de05300        Stabilize runtime motion startup and collision geometry
b0b000b        feat: add configurable contact-grasp task workflow
7f2a12d        fix: stop task cleanly on simulator interruption
f2fd4c3        feat: add initial LabForge pick-and-place prototype
```

### Appendix C: Configuration Values at Baseline

**From `config/workspace.yaml`:**

- Robot base: [0.0, -0.15, 0.785] m (Z raised 10 mm from original 0.775)
- Table: [0.0, 0.0, 0.75] m, size 0.80 × 0.60 × 0.05 m
- Home target: [0.0, 0.15, 1.07] m
- Source: [-0.20, 0.15, 0.775] m
- Destination: [0.20, 0.15, 0.775] m

**From `config/test_tube.yaml`:**

- Length: 100 mm (provisional)
- Diameter: 16 mm (provisional)
- Mass: 10 g (provisional, not measured)

**From `config/task.yaml`:**

- Placement tolerance (runtime): 15 mm (provisional)
- Placement tolerance (target): 5 mm (from requirements.md)
- Grasp drift limits: 3 mm translation, 5 degrees orientation

---

## Conclusion

This Stage 0 baseline audit establishes a complete, evidence-backed foundation for LabForge Stage 1 work. All verification claims are supported by specific evidence; all gaps are explicitly documented rather than assumed or fabricated. The repository is in a clean, well-documented state with structured work packages, comprehensive test coverage, and clear engineering blockers.

**Current state:** Prototype scene construction, preflight validation, and home-only motion are VERIFIED live. Contact-based grasp workflow is implemented and OFFLINE-VERIFIED but blocked from live testing by a startup collision.

**Next step:** Rebuild scene from code with collision-free initial configuration, then proceed to live path-check validation.

**Stage 0 audit is COMPLETE and ready for independent review.**

---

**Audit Sign-off:**

- Document: `docs/BASELINE_AUDIT.md`
- Created: 2026-12-26
- Repository Commit: 82ea76a (preserved, not modified)
- Audit Methodology: Evidence-first investigation with strict preservation rules
- Classification System: VERIFIED / OFFLINE-VERIFIED / HISTORICAL / UNVERIFIED / BLOCKED / UNKNOWN

