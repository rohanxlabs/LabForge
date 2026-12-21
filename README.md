# LabForge — Test-Tube Pick-and-Place

A code-first CoppeliaSim project for a fixed-position, single test-tube pick-and-place task.

## Development approach
- VS Code + Python
- CoppeliaSim for scene simulation and physics
- YAML configuration for workspace and object dimensions
- Python scene-builder and task-control modules
- Existing CoppeliaSim robot models will be evaluated and reused where suitable

## Project status
**Connection validation complete:** CoppeliaSim Edu 4.11 connected through ZeroMQ Remote API v2; synchronized stepping completed 10/10 steps and the simulation and API client shut down cleanly. Robot and gripper selection, model-browser inspection, and scene creation remain pending.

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

## Important next step
Open CoppeliaSim's Model Browser and inspect the robot arms and grippers actually available in your installation. We will select the robot before writing robot-specific import, joint and IK code.

## Design assumptions
The dimensions in `config/` are provisional placeholders, not measured specifications. Replace them when the actual tube and rack dimensions are known.
