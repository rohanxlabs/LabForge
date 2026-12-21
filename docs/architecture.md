# LabForge system architecture

Python is the project orchestration and testing layer. CoppeliaSim provides the scene, robot model, sensors and physics.

## Simulator compatibility

The installed simulator is CoppeliaSim Edu 4.11 at `C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu`. Its installation includes the ZeroMQ Remote API v2 server add-on. Use the `coppeliasim-python` v2 client with the object-oriented `sim-2` API; the project environment currently has client version 4.11.0.post2.

ZeroMQ is the transport protocol. Remote API v1 and v2 are separate API/client generations: v1 exposes function-oriented `sim-1` calls, while v2 exposes object-oriented `sim-2` properties and methods. They must not be mixed. The exact simulator revision and actual connection still need confirmation in the GUI/runtime.

Modules:
- configuration: YAML inputs
- robot: robot-specific joint and frame adapter
- gripper: open, close and grasp verification
- motion_planning: approach, transfer and retreat trajectories
- task_controller: pick-and-place state machine
- perception: future camera localization
- tests: repeatability and accuracy evaluation

The first milestone uses fixed poses. Camera-based localization is a later extension. Robot and gripper candidates are listed in [the asset audit](asset_audit.md); none has been selected.
