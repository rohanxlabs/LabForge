# RG2 custom controller validation report

## Status

**Controller implementation is prepared, but motion validation is blocked.** The installed CoppeliaSim Edu build rejects headless and emulated-headless modes. A separate normal-mode instance could not be started while the pre-existing CoppeliaSim process was running, and there is no listening ZeroMQ broker on port 24021 (or 24020). The process that was already running was not commandeered or altered. Without a verified connection to a dedicated diagnostic scene, no scene changes, model runtime-load check, or motion commands were made.

## Created artifacts

- `simulation/models/grippers/RG2_LabForge.ttm`: byte-identical copy of installed RG2 asset; SHA-256 matches installed source.
- `simulation/scenes/rg2_controller_diagnostic.ttt`: independent file copy of the functional test scene. It still contains the copied scene’s embedded RG2 instance; the preparation routine will replace it with `RG2_LabForge.ttm` and fix its base, but that routine has not reached the simulator API.
- `src/gripper/rg2_controller.py`: bounded signal-based controller. It has not been run against CoppeliaSim.
- `src/gripper/rg2_measurements.py`: base-relative proxy contact measurements and collision-pair snapshots.
- `src/gripper/rg2_diagnostics.py`: scene preparation, runtime model-copy verification, guarded run, and unique result-file output.
- `docs/grippers/inventories/rg2_controller_results.json`: preflight result. It records the blocked broker connection and contains no synthetic motion samples.

## Validation evidence

The model-copy source and destination are each 573,812 bytes and have the same SHA-256 reported in the asset audit. The copied scene and source functional scene were initially byte-identical. `src/validate_config.py` passes, the three Python modules compile, and the preflight result JSON parses successfully.

The following requested checks remain **not run**: root-static verification in CoppeliaSim; runtime loading the model copy; 5 ms step confirmation; model script source inspection; small and progressive opening; controlled closing; collision queries on both sides in the diagnostic copy; 16 mm scene-cylinder verification; and 10 repeatability cycles. The measurement implementation uses the documented visible-shape `checkDistance` API to return closest mesh points, but this method has not yet been exercised on the diagnostic scene. The runner writes partial samples if a connected motion run fails or is interrupted. No cycle count, gap, or symmetry result is invented.

## Control and risk interpretation

The implemented supervisor intentionally leaves the supplied Lua script as the sole writer of `openCloseJoint` and `centerJoint`, and checks that the live modes remain dynamic/velocity and dynamic/custom. It uses the previously characterized `RG2_open` scene signal and synchronized stepping. The model root static property is applied only by the diagnostic preparation routine.

Because no live scene validation took place, the 16 mm tube suitability remains geometric only, and the earlier collision classification remains probable sensor-proxy overlap. No physics-based grasp, glass tube test, or UR5 assembly was performed.

## Recommendation

RG2 should **not progress to mechanical integration with the UR5 yet**. The custom controller and measurement system are implemented, but the required live validation has not occurred. A separate GUI-mode CoppeliaSim Edu session must load the diagnostic scene, enable ZeroMQ Remote API 2 on port 24021, and run `--prepare` then `--run`. After 10 completed cycles and review of measured gaps, symmetry, collisions, and 16 mm repeatability, revisit integration. Independently, mounting remains unresolved: the prior audit found no matching assembly-dummy pair, so a measured adapter/flange design is still required.
