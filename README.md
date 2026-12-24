# LabForge — Test-Tube Pick-and-Place

A code-first CoppeliaSim project for a fixed-position, single test-tube pick-and-place task.

## Development approach
- VS Code + Python
- CoppeliaSim for scene simulation and physics
- YAML configuration for workspace and object dimensions
- Python scene-builder and task-control modules
- Existing CoppeliaSim robot models will be evaluated and reused where suitable

## Project status
**Prototype status:** CoppeliaSim Edu 4.11 connected through ZeroMQ Remote API v2. The UR5/RG2 attachment-mode prototype completed two updated live cycles from the saved scene with 0.2 mm measured placement error each; the repeat exited cleanly and left simulation stopped. A fresh build and saved-scene preflight also passed. A controlled stop at `approach` now raises the expected task error, exits the Python process, and leaves the simulator stopped. This is not proof of a physics-based grasp or the project's 30-trial repeatability target. Robot/gripper suitability and workcell dimensions remain provisional. See [PLAN.md](PLAN.md) for the implementation roadmap and acceptance gates.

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
The prototype uses UR5 + RG2 and builds the workcell from code. Start CoppeliaSim with the ZMQ Remote API v2 add-on enabled.

```powershell
# First time, or after changing the workcell builder: open a new empty, stopped scene.
.\.venv\Scripts\python.exe -m src.pick_and_place --build-scene

# Preflight the saved scene without moving the robot.
.\.venv\Scripts\python.exe -m src.pick_and_place --preflight

# Load the saved scene and execute a fresh cycle.
.\.venv\Scripts\python.exe -m src.pick_and_place
```

The default run and `--preflight` load `simulation/scenes/LabForge.ttt`, replacing the scene currently open in CoppeliaSim. Save any scene you need before using them. Each run reloads the saved initial state so the tube starts at the source; use `--build-scene` only from a new empty scene.

## Design assumptions
The dimensions in `config/` are provisional placeholders, not measured specifications. Replace them when the actual tube and rack dimensions are known.

## Prototype verification
Two updated attachment-mode cycles completed with 0.2 mm measured placement error each. This is not proof of contact grasping, collision safety, or the 30-trial repeatability target. The current runtime placement check allows 15 mm; the project target remains under 5 mm.

Run the offline test set (fake simulator, no physics): `python -m tests.test_pick_and_place`
