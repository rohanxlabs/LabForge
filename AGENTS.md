# LabForge Agent Instructions

## Project one-liner

LabForge is a terminal-controlled UR5 + OnRobot RG2 single test-tube **CoppeliaSim simulation prototype** using ZeroMQ Remote API v2 on port 24020. It is not validated medical or laboratory equipment and is not a real-hardware controller.

## Hard rules

- Never write the RG2 motor joint from Python. The supplied RG2 Lua script is the sole joint writer; Python must use the configured RG2 open/close signal only.
- Never parent the tube to the gripper or teleport/reparent it as a grasp shortcut.
- Never claim that a phase passed without a live log retained under `results/`. Offline tests prove code behavior only.
- Never tune `config/` values to make a test pass. Configuration changes require an engineering reason and, for physical values, approved inputs.
- Never edit `simulation/scenes/LabForge.ttt` by hand. Scene changes must come through the supported builder or an explicitly approved CoppeliaSim session.
- `src.cli` is planned but not implemented. The current entry point is `src/pick_and_place.py`.

## Current status

**For complete baseline status, see:**
- **[docs/BASELINE_CLOSEOUT_STAGE_0.4.md](docs/BASELINE_CLOSEOUT_STAGE_0.4.md)** — current evidence closeout and package gates
- [docs/BASELINE_AUDIT_STAGE_0.1.md](docs/BASELINE_AUDIT_STAGE_0.1.md) — historical audit; Package 3 pass/root-cause conclusions are superseded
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
| Tube pose reference at pick/place | Simulation-only: generated cylinder geometric centre/object origin in world coordinates; destination Z is fixture Z plus half the configured tube length. | Explicitly approved in configuration for simulation scoring only; this is not a physical-tube reference. |
| Placement translation error | Strictly under 5 mm; exactly 5 mm fails. Orientation is measured but unscored. | One YAML value supplies both runtime check and acceptance metadata. No live scored transfer has passed review. |
| Asset licensing | UR5/RG2 originate from the installed CoppeliaSim Edu model library; local RG2 copy matches the inspected library file. | Redistribution rights are unresolved. Do not include scene/model binaries in source archives until verified. |
| Collision acceptance | Intended contacts: UR5 base at table mounting face; tube on source/destination pad; RG2 fingers on tube during GRASP, LIFT, DESTINATION_APPROACH, LOWER, or RELEASE | The collision monitor checks non-adjacent UR5 visible-link pairs, UR5/RG2 inter-model collision, and UR5 visible links against the table; the named `ur5_base_table_mount` whitelist permits only the exact root/Table or base-link/Table handle pair, alongside state-gated exact finger/tube pairs. The grasp monitor also requires tube-centre relative-pose drift to stay within 3 mm and 5 degrees during LIFT, DESTINATION_APPROACH, and LOWER. Offline fake-simulator coverage is code-level only; retained live startup path checks fail on joint drift and UR5/Table collision. Live grasp validation remains open. |
| Repeatability | Exactly 30 ordered trials in one batch; at least 27 scored successes and zero collision or safety-stop trials. | Offline records/aggregation enforce batch IDs, ordered indices, consistent identifiers, reset verification, immutable trial files, and safety-stop behavior. No live batch has run. |
| Simulator/API baseline | CoppeliaSim Edu 4.11, ZeroMQ Remote API v2; endpoint defaults to port 24020 | Prototype baseline. Record exact simulator build, endpoint, and scene revision with each acceptance run. |
| Reset procedure | Reload the saved LabForge scene before each run and verify the tube starts at the configured source pose | Offline check uses 1 µm and 0.001° comparison bounds as software consistency checks, not physical acceptance tolerances. Preserve the scene-replacement warning before live runs. |
| Cycle time | Not specified | Open; task owner to set only if cycle time is an acceptance criterion. |

Current portfolio gate status is G0–G6 in [README.md](README.md) and [docs/requirements.md](docs/requirements.md). Package 3 is blocked: the latest retained live startup log records 0.000455043398 rad drift against a 0.00001 rad limit, and earlier motion records show an UR5/Table collision. No successful live contact grasp or repeatability batch is retained. Package 5 scoring and Package 6 batch integrity are implemented offline; they are not live-validated.

The project is a simulation only. Do not describe configured tube/rack values as measured physical specifications or claim medical/lab use, hardware validation, or safety certification.

## Known gaps

- Retained live path checks fail during startup joint hold with joint drift followed by UR5/Table collision; no dynamic hold pass is recorded.
- No successful live grasp with the relative-pose check has been recorded.
- No complete live contact-based transfer or repeatability batch has run. Offline scoring metadata applies only to the generated simulation cylinder and does not establish physical acceptance.
- RG2 `.ttm` licensing is unresolved.

## Where to look

- Architecture: `PLAN.md` and `README.md`
- Requirements and blocker register: `docs/requirements.md`
- Configuration contract: `config/*.yaml`
- Task sequencing: `src/task_controller/` and `src/pick_and_place.py`
- Fake-simulator offline tests: `tests/test_pick_and_place.py`

## Testing rules

- Offline tests use the fake simulator through `python -m pytest -q`; `pytest.ini` limits default discovery to `tests/`. Do not claim physics or live-simulation behavior from offline tests.
- `src/rg2_functional_test.py` is a manually invoked integration check, not a pytest test. Run it only with its dedicated scene under operator supervision.
- Live gates require CoppeliaSim and are run only by the human operator, with explicit approval for the exact scene/motion action.
- When a human supplies a live log, analyze it and report the last stage, measured result, traceback if present, stop state, and repository status. Never assume that a live run passed without the log.
- Retain complete live evidence under `results/` and never overwrite or discard failed logs.

## What the agent cannot do

- Run CoppeliaSim or perform live simulator motion.
- Decide physical tube, rack, robot, gripper, frame, tolerance, collision-pair, or acceptance inputs.
- Tune contact friction or other physics parameters to force a pass.
- Commit scene binaries or modify `simulation/scenes/LabForge.ttt` directly.
