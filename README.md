# LabForge — Test-Tube Pick-and-Place

A code-first CoppeliaSim project for a fixed-position, single test-tube pick-and-place task.

## Development approach
- VS Code + Python
- CoppeliaSim for scene simulation and physics
- YAML configuration for workspace and object dimensions
- Python scene-builder and task-control modules
- Existing CoppeliaSim robot models will be evaluated and reused where suitable

## Project status
**Prototype status:** CoppeliaSim Edu 4.11 connected through ZeroMQ Remote API v2. The two historical attachment-mode cycles from the saved scene measured 0.2 mm placement error each; these are not physics-grasp results. A fresh build and saved-scene preflight passed. A controlled stop at `approach` exits the Python process and leaves simulation stopped. Current code requires contact-based grasp evidence, but no live contact/grasp run has passed. The UR5 and OnRobot RG2 are the selected prototype models from the CoppeliaSim Edu 4.11 library; redistribution rights and physical workcell inputs remain unresolved. See [PLAN.md](PLAN.md) for gates and current blockers.

**Phase 1 configuration/preflight:** The validated scene contract and prototype motion/workcell parameters load from `config/`. An isolated live build and subsequent preflight passed at `127.0.0.1:24020`; the simulator remained stopped and all 18 required paths resolved. The isolated validation scene and logs are kept under ignored `results/` output. No robot transfer was part of that check.

**Phase 2 status:** The controller validates the audited six-joint map, runtime limits, candidate frames, and fixed-target reachability before simulation starts. The approved live preflight passed: base position error was 0.000 mm, the candidate tool offset was 0.1445 m along local Z, and configured targets were reachable at 0° tool yaw. Runtime derives home from the source rack and configured grasp/clearance offsets; current target `[0.0, 0.15, 1.07]` m is mirrored by `workspace.yaml targets.home`. The measured historical home-only retest at this provisional target reported 0.507 mm TCP position error and 0.017° orientation error. These results cover the provisional prototype; final frames/targets and source/destination TCP errors remain unapproved or unmeasured.

**Phase 3 status:** Offline task-state, joint/velocity/acceleration limit, IK continuity, stop handling, and fail-closed collision-query checks pass. Both approved live path checks stopped safely on the first home step after CoppeliaSim reported a UR5/table collision (`[15, 85]`); neither reached the source approach, and simulation stopped. The updated scene’s no-motion preflight resolved 20 required paths and reachable configured targets. Logs are `results/phase3_path_check_live.log`, `results/phase4_updated_scene_preflight.log`, and `results/phase4_updated_scene_path_check.log`. Do not retry motion until the collision pair or scene is changed and renewed approval is provided.

**Phase 4 status:** The task requires bilateral physics contact to acquire a grasp, verifies contact through lift and transfer, and checks contact loss at release. It no longer reparents or teleports the tube. These checks pass offline; the tube mass and contact geometry are provisional, and no live contact or grasp has been run.

**Phase 5 status:** The runtime task path is instrumented to write unique machine-readable trial records, including code/config/scene hashes, timing, pose measurements, collision evidence, and failed/aborted outcomes. A completed task is recorded as `unscored` until the owner approves the placement reference frame and tolerance. Offline aggregation enforces 30 recorded trials, at least 27 scored successes, and zero collision trials. No live Phase 5 trials have run.

## Quick start
1. Install CoppeliaSim and open it once.
2. Create a Python virtual environment:
   ```powershell
   py -3.12 -m venv .venv
   .\.venv\Scripts\Activate.ps1
   python -m pip install --upgrade pip
   pip install -r requirements.txt
   ```
3. Copy `.env.example` to `.env` and set `COPPELIASIM_ROOT` if needed.
4. Review `config/workspace.yaml` and `config/test_tube.yaml`.
5. Run the configuration validation:
   ```powershell
   python -m src.validate_config
   ```
6. To test the CoppeliaSim connection, start CoppeliaSim and make sure its **ZMQ remote API v2** add-on is enabled, then run:
   ```powershell
   python -m src.smoke_test
   ```
   The v2 broker uses port `24020` by default. Override `COPPELIASIM_HOST` or `COPPELIASIM_PORT` in `.env` if your setup uses a different endpoint.
   Run this after activating `.venv`; an unactivated shell may resolve a global Python that does not have the project dependencies. If needed, use `.\.venv\Scripts\python.exe -m src.smoke_test`.

## Current prototype
The prototype uses UR5 + RG2 and builds the workcell from code. Start CoppeliaSim with the ZMQ Remote API v2 add-on enabled. The current live path gate stopped on a UR5/table collision; do not run a transfer or path motion until that collision has been reviewed and a live retry is approved.

```powershell
# First time, or after changing the workcell builder: open a new empty, stopped scene.
.\.venv\Scripts\python.exe -m src.pick_and_place --build-scene

# Preflight the saved scene without moving the robot.
.\.venv\Scripts\python.exe -m src.pick_and_place --preflight

# Contact-based transfer; run only after the human-supervised live path gate passes.
.\.venv\Scripts\python.exe -m src.pick_and_place

# Supervised Phase 2 home-only check; starts simulation and moves to home.
.\.venv\Scripts\python.exe -m src.pick_and_place --home-only

# Supervised Phase 3 empty-tool source approach and retreat; no jaw/tube commands.
.\.venv\Scripts\python.exe -m src.pick_and_place --path-check

# After live path/grasp approval and owner-approved scoring inputs, run the acceptance batch.
.\.venv\Scripts\python.exe -m src.pick_and_place --trials 30
```

The default run and `--preflight` load `simulation/scenes/LabForge.ttt`, replacing the scene currently open in CoppeliaSim. Save any scene you need before using them. Each run reloads the saved initial state so the tube starts at the source; use `--build-scene` only from a new empty scene.

For an isolated scene build or preflight, pass the same `--scene-file results/phase1-validation.ttt` override to both commands. Relative override paths are resolved from the project root.

The home-only and path-check modes reload the saved scene, validate the robot and targets, start simulation, and move the arm. The path check holds jaw commands and tube pose stationary and runs the collision monitor at each simulation step. A historical path check stopped on a UR5/table collision; the monitor has since gained explicit base-mounting and state-gated finger/tube whitelists plus self/inter-model checks, but these offline changes are not live evidence. Run the path gate first and review its log before attempting a contact transfer. The transfer also checks that the tube-centre relative to the TCP drifts no more than 3 mm or 5 degrees from the established grasp during lift, transfer, and lowering. A live grasp is not considered passed without a live log showing that check.

`--trials N` reloads the saved scene before each full task, initializes runtime motion, saves each trial record under `results/`, and stops simulation before continuing. It reports scored successes, placement-error statistics for captured measurements, collision-trial count, failure states, and the 30-trial gate. The completed task is still recorded as `unscored` until the owner approves the placement reference frame and tolerance, so the repeatability gate cannot pass with current acceptance inputs. Do not start the live batch until the path/grasp gates and scoring inputs are approved. `--inject-failure missing-object|unreachable-target|timeout` is reserved for offline fake-simulator tests and is rejected by the normal live CLI.

## Design assumptions
The values in `config/` are provisional placeholders, not approved workcell specifications. `scene_contract.yaml` holds the prototype's audited object paths and `task.yaml` holds prototype motion and placement-check values. Replace or validate them against the selected robot, tube, and racks before treating a workcell configuration as final.

## Prototype verification
Two historical attachment-mode cycles completed with 0.2 mm measured placement error each. This is not proof of contact grasping, collision safety, or the 30-trial repeatability target. The owner-defined placement reference is the tube centre in the world frame, with translation error under 5 mm; current runtime checking still allows 15 mm and has not been validated against that acceptance definition. Orientation tolerance remains unknown.

Run the offline test set (fake simulator, no physics): `python -m tests.test_pick_and_place`

Trial record validation, pose-error calculations, collision-aware aggregation, and file hashing are in [src/trial_results.py](src/trial_results.py). Acceptance success requires explicit approved tolerance and reference-frame inputs; the current provisional runtime check does not supply them.
