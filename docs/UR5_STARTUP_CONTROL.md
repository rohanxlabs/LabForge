# UR5 startup control: evidence and manual model workflow

## Evidence reviewed

The retained read-only audit is `results/robot_audit/ur5_inventory.json`. Its `audit` record says it was captured on 2026-12-22 with CoppeliaSim Edu 4.11's ZeroMQ Remote API v2 / object-oriented `sim-2` API, using `coppeliasim-python 4.11.0.post2`. It inspected `simulation/scenes/ur5_asset_audit.ttt`, and explicitly records that simulation was not started or advanced. It is a model-asset audit, not a live dynamics test of the current LabForge scene.

That inventory reports all six UR5 joints as `mode=dynamic` (enum value 5), `dynamics.ctrlMode=position` (enum value 8), `targetPosition=0`, measured position/velocity 0, and `dynamics.targetForce=200.0`. For a revolute joint, CoppeliaSim's `dynamics.targetForce` is the force/torque cap. These are recorded asset values; this workflow does not change them or claim they are suitable physical limits.

The audit does not expose `motorEnabled`, `controlLoop`, `maxForceOrTorque`, or `targetTorque`. Those fields must be reported as unavailable. Their absence does not mean `false` or prove that the motor is disabled.

## API-2 property surface

The installed documentation source is `C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu\programming\include\sim\objects.xml` and the corresponding runtime docs are under `manual\docs\sim-2\`. The checked-in runtime client is `.venv/Lib/site-packages/sim/object.py` and `propertygroup.py`.

| Joint property | Readable | Writable | Use |
|---|---:|---:|---|
| `mode` | Yes | Yes | Dynamic mode verification/configuration. |
| `dynamics.ctrlMode` | Yes | Yes | Position control verification/configuration. |
| `targetPosition` | Yes | Yes | Current command target. The API-2 `joint.setTargetPosition(...)` method is also documented for dynamic position control. |
| `targetVelocity` | Yes | Yes | Velocity target, reported when available; not used to bypass the current position-control scheme. |
| `dynamics.targetForce` | Yes | Yes | Maximum force, or torque for revolute joints. Read and verify only; no new value is written. |
| `jointPosition` | Yes | Yes (deprecated) | Older property corresponding to the joint position; current code reads `joint.joint.position`. |
| `velocity` | Yes | No | Measured joint velocity. |
| `dynamics.force` | Yes | No | Measured joint force/torque. |
| `dynamics.averageForce` | Yes | No | Measured average joint force/torque. |
| `motorEnabled`, `controlLoop`, `maxForceOrTorque`, `targetTorque` | Not exposed in the inspected API-2 property inventory | — | Explicitly reported unavailable. Do not infer false. |

The API-2 object methods used by the new diagnostics are `object.getProperties({skipLarge=true})` and `object.getPropertiesInfos({noError=true})`. The latter reports per-property `readable` and `writable` flags. The implementation does not call legacy API-1 `sim.*` functions or write joint settings during preflight.

## `/UR5/Script` and previous disabling behavior

The inventory reports `/UR5/Script` as an enabled simulation script, with attached script handle `1010084`, language Lua, and state 0. The stored inventory has no source/code field; the installed `UR5.ttm` is binary, and no extracted source is retained in the repository. Its behavior therefore cannot be classified from the available files as joint control, demo behavior, or neither. Do not infer its role from the old `disable_script` comment.

The old helper attempted to write `enabled=false` through `setBoolProperty`, which is not the documented API-2 property setter. Call sites were in `Cell.build()`, `execute_trial()`, and the home-only, path-check, startup-clearance (including comparison-scene), and normal task branches in `main()`. Those calls have been removed. The new read-only preflight reports the script state and blocks startup motion while it is enabled or cannot be read. It never changes the script state. A human must inspect its source in the CoppeliaSim GUI and decide whether disabling it is appropriate.

## Separate LabForge model copy

The model resolver keeps the installed library path as the default. To use a manually reviewed model, the operator should:

1. Copy the installed `models/robots/non-mobile/UR5.ttm` to a new project-owned path such as `simulation/models/robots/UR5_LabForge.ttm`. Do not edit or overwrite the installed library file.
2. Open the project-owned copy in CoppeliaSim Edu 4.11 and inspect `/UR5/Script` source and all six joint settings. Classify the script before changing its enabled state. If it is confirmed demo-only and conflicts with LabForge control, disable it in the project copy. If it contributes to joint control, preserve it and define the supported interaction before enabling startup motion. Use only approved engineering inputs for any force/torque limits. Save the model copy only after that review.
3. Set `models.robot.project_relative_path` in `config/models.yaml` to `simulation/models/robots/UR5_LabForge.ttm`. The builder then loads this copy instead of the installed library model and fails if the selected file is missing.
4. Build or run only under the existing human live-gate process. This code change does not build, load, or save a scene.

This workflow provides a separate asset path; it does not select a control tuning value or claim that a model copy passes dynamic hold.
