# LabForge Agent Instructions

## Project one-liner

LabForge is a terminal-controlled UR5 + OnRobot RG2 single test-tube pick-and-place prototype for CoppeliaSim using the ZeroMQ Remote API v2 on port 24020.

## Hard rules

- Never write the RG2 motor joint from Python. The supplied RG2 Lua script is the sole joint writer; Python must use the configured RG2 open/close signal only.
- Never parent the tube to the gripper or teleport/reparent it as a grasp shortcut.
- Never claim that a phase passed without a live log retained under `results/`. Offline tests prove code behavior only.
- Never tune `config/` values to make a test pass. Configuration changes require an engineering reason and, for physical values, approved inputs.
- Never edit `simulation/scenes/LabForge.ttt` by hand. Scene changes must come through the supported builder or an explicitly approved CoppeliaSim session.
- `src.cli` is planned but not implemented. The current entry point is `src/pick_and_place.py`.

## Current status

**For complete baseline status, see:**
- **[docs/BASELINE_AUDIT_STAGE_0.1.md](docs/BASELINE_AUDIT_STAGE_0.1.md)** — Stage 0.1 evidence verification and root-cause correction (CURRENT)
- [docs/BASELINE_AUDIT.md](docs/BASELINE_AUDIT.md) — Stage 0 comprehensive audit (collision analysis superseded)

Mirror of `docs/requirements.md`:

| Decision/input | Current record | Status / owner action |
|---|---|---|
| Robot | UR5 from CoppeliaSim Edu 4.11 model library | Prototype model selected. Model provenance is the installed library; redistribution rights are unconfirmed, so asset inclusion remains provisional. |
| Gripper | OnRobot RG2 from CoppeliaSim Edu 4.11 model library; local copy `simulation/models/grippers/RG2_LabForge.ttm` | Prototype model selected. Redistribution rights are unconfirmed; physical contact grasp remains unvalidated. |
| Tube length / outside diameter / mass | Simulation uses a 100 mm x 16 mm cylinder from `config/test_tube.yaml`; physical tube not measured | Geometry is provisional. Physical mass is unknown; do not treat configured 10 g as measured. |
| Tube cap, material, orientation, grasp region | Simulation cylinder is upright; current grasp point is 75 mm above the base | Orientation/grasp point are provisional. Physical cap and material are unknown; owner must provide actual tube properties and permitted grasp region. |
| Source and destination fixtures | Prototype positions are in `config/workspace.yaml`; each pad is a 30 mm radius, 4 mm thick disc | No real rack or slot is selected. Prototype positions, pad geometry, and clearances remain provisional. |
| World frame | World origin `[0, 0, 0]`, +Z up in `config/workspace.yaml` | Prototype convention. Confirm it against the approved scene and robot base frame. |
| Home target | `config/workspace.yaml targets.home` is the runtime source of truth; current prototype value is `[0.0, 0.15, 1.07]` m | This replaces the obsolete baseline placeholder `[0.0, -0.05, 0.95]` m. The inputs and pose remain provisional; a verified home-only run recorded 0.507 mm TCP position error and 0.017 deg orientation error at this target (phase2_home_only_live_measured.log). |
| Tube pose reference at pick/place | Not defined | Blocker. Select the tube-local reference point and the world/task frame used for both poses. |
| Placement translation error | Tube centre in the world frame; target error is under 5 mm | Owner-defined target and reference. Keep acceptance scoring blocked until the physical tube/destination centre definition is implemented and verified. |
| Orientation tolerance | Not defined | Open. Confirm whether orientation is part of acceptance and specify its limit. |
| Collision acceptance | Intended contacts: UR5 base at table mounting face; tube on source/destination pad; RG2 fingers on tube only during GRASP, LIFT, DESTINATION_APPROACH, or LOWER | The collision monitor checks non-adjacent UR5 visible-link pairs, UR5/RG2 inter-model collision, and UR5 visible links against the table; the named `ur5_base_table_mount` whitelist permits only the exact root/Table or base-link/Table handle pair, alongside state-gated exact finger/tube pairs. The grasp monitor also requires tube-centre relative-pose drift to stay within 3 mm and 5 degrees during LIFT, DESTINATION_APPROACH, and LOWER. Offline fake-simulator coverage passes; live collision/path/grasp validation remains a human-run gate and has not been claimed. |
| Repeatability | At least 27 successful transfers in 30 consecutive trials | `--trials N` now reloads the scene for each run, saves each trial record, stops between trials, and aggregates the repeatability gate. No live batch has run; acceptance scoring remains blocked until the owner approves and verifies the placement reference frame and tolerance. |
| Simulator/API baseline | CoppeliaSim Edu 4.11, ZeroMQ Remote API v2; endpoint defaults to port 24020 | Prototype baseline. Record exact simulator build, endpoint, and scene revision with each acceptance run. |
| Reset procedure | Reload the saved LabForge scene before a run | Prototype behavior. Verify reset state and preserve the documented scene-replacement warning before acceptance trials. |
| Cycle time | Not specified | Open; task owner to set only if cycle time is an acceptance criterion. |

Phase 0 remains open. Package 1 is complete. Package 2 is validated only for the provisional prototype; final acceptance remains open. Package 3 remains blocked: the latest path check stops during startup with link3_visible/Table collision (handle pair [23, 85]) before motion executes. Root cause is UNCONFIRMED—physics-settling hypothesis is plausible but not definitively established; "manual scene editing" claim is unsupported by Git evidence. Stage 0.1 verification found the default scene file `simulation/scenes/LabForge.ttt` does NOT EXIST; multiple WP5 investigation variants remain. Package 4 has no live grasp evidence. Package 5 has no live trials.

## Known gaps

- Live collision/path validation has not been run after the expanded offline collision checks.
- No successful live grasp with the relative-pose check has been recorded.
- `--trials N` is implemented, but no live batch has run; completed task records remain unscored pending owner-approved placement inputs.
- RG2 `.ttm` licensing is unresolved.

## Where to look

- Architecture: `PLAN.md` and `README.md`
- Requirements and blocker register: `docs/requirements.md`
- Configuration contract: `config/*.yaml`
- Task sequencing: `src/task_controller/` and `src/pick_and_place.py`
- Fake-simulator offline tests: `tests/test_pick_and_place.py`

## Testing rules

- Offline tests use the fake simulator through `pytest` (for example, `python -m pytest tests/test_pick_and_place.py`). Do not claim physics or live-simulation behavior from offline tests.
- Live gates require CoppeliaSim and are run only by the human operator, with explicit approval for the exact scene/motion action.
- When a human supplies a live log, analyze it and report the last stage, measured result, traceback if present, stop state, and repository status. Never assume that a live run passed without the log.
- Retain complete live evidence under `results/` and never overwrite or discard failed logs.

## What the agent cannot do

- Run CoppeliaSim or perform live simulator motion.
- Decide physical tube, rack, robot, gripper, frame, tolerance, collision-pair, or acceptance inputs.
- Tune contact friction or other physics parameters to force a pass.
- Commit scene binaries or modify `simulation/scenes/LabForge.ttt` directly.
