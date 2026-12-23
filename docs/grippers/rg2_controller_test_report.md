# RG2 custom controller validation report

## Status

**One bounded live open/close cycle completed in CoppeliaSim Edu 4.11.** The diagnostic scene was prepared and saved after the required objects and a measurement sample passed validation. The simulation stopped cleanly after the run.

This validates the Remote API connection, scene preparation, bounds handling, measurement path, controller startup, bounded motion, and cleanup. It does **not** establish a calibrated 16 mm jaw opening, repeatability, tube contact, grasp reliability, or compatibility with the UR5.

## Successful one-cycle result

The run used `127.0.0.1:24020` and requested one cycle.

| Measurement | Result |
| --- | ---: |
| Open-state mesh gap | `100.76 mm` |
| Final close-step mesh gap | `26.37 mm` |
| Minimum mesh gap through reopening | `21.37 mm` |
| Reference threshold | `16 mm` |
| Stayed above reference through reversal | Yes |
| Maximum left/right displacement difference | `2.68 mm` |
| Completed cycles | `1` |
| Remote API cleanup | Clean |

The controller uses an 8 mm early-stop margin because live synchronized steps produced larger than expected gap changes. The resulting cycle stayed above 16 mm, but stopped well above the reference and therefore does not calibrate the jaw to 16 mm. The measured asymmetry also needs investigation before increasing the cycle count.

## Preparation and implementation findings

- `joint.bounds` is a two-element finite lower/upper pair. The measurement system and controller now validate that format.
- The installed Python client returns `sim.Pose` objects from `getPose()`; the measurement conversion now handles them.
- Prepared measurement frames are parented under their corresponding scene objects and resolved at those paths.
- Preflight checks expected object capabilities and the diagnostic scene path.
- Preparation validates object paths/types and takes a measurement sample before saving the scene.
- The measured opening projection is `left face - right face` along RG2 base-local +X for the installed hierarchy.
- CoppeliaSim parent references may be `sim.Object` wrappers; collision snapshots now record their handles.
- The supplied Lua controller remains the sole writer of the RG2 joints. The Python supervisor sets the existing open/close signal and verifies the measured motion.

## Evidence and scope

The machine-readable run records are in `docs/grippers/inventories/rg2_controller_results_20261223T*.json`. They preserve the preflight, preparation, exploratory failures, and final successful cycle. `simulation/scenes/rg2_controller_diagnostic.ttt` contains the prepared diagnostic scene; the original RG2 model copy was not modified.

The reference cylinder remains away from the finger envelope. This run is a bounded motion diagnostic, not a tube grasp. A one-cycle pass is not a repeatability result.

## Next work

Investigate the observed step-size variation and 2.68 mm maximum displacement difference. Improve stopping resolution and measurement confidence, then repeat one cycle and confirm the minimum gap remains above the 16 mm reference through reversal. Only after this is repeatable should testing expand to multiple cycles or a physical contact/grasp scenario.
