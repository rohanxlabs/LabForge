# RG2 custom controller validation report

## Status

**Remote API connection succeeded; scene preparation is waiting for the diagnostic scene to be loaded in the GUI.** The read-only preflight connected to `127.0.0.1:24020`, the endpoint resolved from the project configuration. The active scene is `simulation/scenes/gripper_asset_audit.ttt`, and its simulation is stopped. This is an original audit scene, so preparation was not run. No scene save, model replacement, simulation start, or gripper movement occurred.

## Created artifacts

- `simulation/models/grippers/RG2_LabForge.ttm`: byte-identical copy of installed RG2 asset; SHA-256 matches installed source.
- `simulation/scenes/rg2_controller_diagnostic.ttt`: independent file copy of the functional test scene. It still contains the copied scene’s embedded RG2 instance; the preparation routine will replace it with `RG2_LabForge.ttm` and fix its base, but that routine has not reached the simulator API.
- `src/gripper/rg2_controller.py`: bounded signal-based controller. It has not been run against CoppeliaSim.
- `src/gripper/rg2_measurements.py`: base-relative proxy contact measurements and collision-pair snapshots.
- `src/gripper/rg2_diagnostics.py`: scene preparation, runtime model-copy verification, guarded run, and unique result-file output.
- `docs/grippers/inventories/rg2_controller_results_20261222T190402265918Z.json`: read-only preflight. API connection succeeded and disconnected cleanly; core RG2 objects were found in the audit scene; diagnostic scene mismatch and missing preparation objects were reported.
- `docs/grippers/inventories/rg2_controller_results.json`: preserved earlier unsuccessful connection attempt on port 24021.

## Validation evidence

The model-copy source and destination are each 573,812 bytes and have the same SHA-256 reported in the asset audit. The copied scene and source functional scene were initially byte-identical. `src/validate_config.py` passes, the three Python modules compile, and the preflight result JSON parses successfully.

The connection, active-scene path, stopped state, core RG2 path checks, and absence of prepared diagnostic objects were reported by the preflight. The following preparation checks remain **not run**: loading the diagnostic scene in the GUI; fixing its root pose/static state; runtime loading the model copy; setting the configured 5 ms step; reading the embedded script source; adding the configured 16 mm cylinder and named reference frames; saving the prepared scene; and rechecking all paths. Motion, collision measurements, and the 10 repeatability cycles were not run. No cycle count, gap, or symmetry result is invented.

## Control and risk interpretation

The implemented supervisor intentionally leaves the supplied Lua script as the sole writer of `openCloseJoint` and `centerJoint`, and checks that the live modes remain dynamic/velocity and dynamic/custom. It uses the previously characterized `RG2_open` scene signal and synchronized stepping. The model root static property is applied only by the diagnostic preparation routine, which was not run because the active scene did not match the diagnostic scene.

Because no live scene validation took place, the 16 mm tube suitability remains geometric only, and the earlier collision classification remains probable sensor-proxy overlap. No physics-based grasp, glass tube test, or UR5 assembly was performed.

## Recommendation

RG2 should **not progress to mechanical integration with the UR5 yet**. The Remote API is connected, but the GUI must load `simulation/scenes/rg2_controller_diagnostic.ttt` and keep it stopped before running `python -m src.gripper.rg2_diagnostics --prepare`; this will use the configured `127.0.0.1:24020` endpoint. This milestone stops after preparation, so do not use `--run` yet. After preparation is confirmed, the separate motion-validation step can be scheduled. Independently, mounting remains unresolved: the prior audit found no matching assembly-dummy pair, so a measured adapter/flange design is still required.
