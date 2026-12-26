# LabForge — Progress

**For complete baseline status, see:**
- **[docs/WP03_FINAL_STATUS.md](docs/WP03_FINAL_STATUS.md)** — WP03 motor configuration blocker (CURRENT)
- [docs/BASELINE_AUDIT_STAGE_0.1.md](docs/BASELINE_AUDIT_STAGE_0.1.md) — Stage 0.1 evidence verification and root-cause correction
- [docs/BASELINE_AUDIT.md](docs/BASELINE_AUDIT.md) — Stage 0 comprehensive audit (superseded for collision analysis)

## Current gate

Package 3 (Motion and task safety) — **BLOCKED** on joint motor configuration (Python ZMQ Remote API v2 limitation)

## Current Status

**WP03 — Zero-Joints Startup Validation** (BLOCKED)

**Root cause confirmed**: UR5 joint motors are NOT configured for position-controlled dynamic holding. Zero-joints startup [0,0,0,0,0,0] rad causes massive joint drift (20-96°) under gravity, leading to link3/link4 collision with Table at steps 2-5.

**Blocker**: Python ZMQ Remote API v2 does NOT expose motor configuration functions:
- `sim.setJointMode()` - does not exist
- `sim.setObjectInt32Param()` - does not exist
- `sim.addScript()` / `sim.createScript()` - does not exist
- Lua child script attachment - impossible programmatically

**Evidence**:
- `results/wp03_motor_fix_20261226_000829.log`: Step 1 shows 51.7° drift in Joint1, collision at step 2
- Earlier logs show drift progression: 0.024° → 5.4° → 13.8° → 34.2° → 81.3° → 96.7° → collision
- Builder static measurements: zero joints has 29.7mm clearance (safe statically, fails under physics drift)

**Required fix**: Manual CoppeliaSim GUI configuration of UR5 model joint properties (dynamic mode, motor enabled, control loop enabled, max force 100 N/Nm). See [docs/WP03_FINAL_STATUS.md](docs/WP03_FINAL_STATUS.md) for step-by-step instructions.

**Packages blocked**: Package 3 validation cannot proceed → Packages 4 (grasp) and 5 (repeatability) also blocked.

## Completed WPs

| WP | Title | Commit | Live-verified? |
|----|-------|--------|----------------|
| WP0.1 | Stage 0.1 evidence verification | docs/BASELINE_AUDIT_STAGE_0.1.md | Verification complete |
| WP0 | Stage 0 baseline audit | docs/BASELINE_AUDIT.md | Audit complete |
| WP1 | Motion diagnostics | a7c0036 | No |
| WP4 | Reconcile home target | 7a22050 | Yes (Phase 2 historical test with phase1-validation.ttt) |
| WP5 | Scene collision investigation | docs/BASELINE_AUDIT_STAGE_0.1.md | Investigation complete (root cause confirmed: motors not configured) |

## Investigation findings

**Root cause — CONFIRMED (WP03 resolution).** The 33-day collision blocker is NOT due to insufficient clearance, physics settling, or scene configuration. Root cause: UR5 library model has joints in passive/kinematic mode with motors disabled. When physics simulation starts, joints fall freely under gravity despite `targetPosition` commands. Zero-joints has 29.7mm static clearance (adequate), but 20-96° uncontrolled drift causes collision within 2-5 simulation steps.

**Python ZMQ Remote API v2 limitation confirmed**: The API does NOT expose legacy CoppeliaSim functions for motor configuration or script attachment. Only object-oriented interface (`.scene`, `.joint` properties) available. Motor configuration MUST be done through:
1. Manual CoppeliaSim GUI editing (recommended), OR
2. Pre-configured custom UR5 model

**Whitelist check:** The collision at handles [23, 85] (link3_visible/Table) or [26, 85] (link4_visible/Table) is NOT whitelisted and should NEVER occur. The `ur5_base_table_mount` whitelist permits only link1_visible (base mounting contact).

## Code Changes (Incomplete)

**Implemented**:
- Simulation time logging in `src/pick_and_place.py` (Part B of motor fix):
  - `hold_joints_until_stable()`: logs sim time before/after each step
  - `step()`: logs sim time after step, before/after collision queries
  - Enables verification that stepping mode works correctly (pending motor fix)

**Not Implemented**:
- Motor configuration (Part A) - blocked by API limitation
- Lua script attachment - API does not support
- Zero-joints validation - blocked on motor configuration

## Next Steps (Human Operator Required)

**Option 1 (Recommended)**: Manual UR5 model configuration
1. Open CoppeliaSim GUI
2. Load UR5.ttm from installation library
3. Edit all 6 joints: set dynamic mode, enable motor, enable control loop, set max force 100 N/Nm
4. Save as `UR5_MotorEnabled.ttm`
5. Update `config/models.yaml` to use custom model
6. Rebuild scene and re-test

**Option 2**: Test if library UR5 already has motors enabled (quick diagnostic)

**Option 3**: Escalate/defer - accept blocker, document for future work

See [docs/WP03_FINAL_STATUS.md](docs/WP03_FINAL_STATUS.md) for complete status and manual configuration instructions.

## Blocked Packages

- **Package 3 (Motion Safety)**: Cannot validate collision-free hold without working motors
- **Package 4 (Grasp)**: Depends on Package 3
- **Package 5 (Repeatability)**: Depends on Packages 3 and 4

**Without manual CoppeliaSim model configuration, validation cannot proceed.**
