# RG2 controller and measurement design

## Scope and asset isolation

`simulation/models/grippers/RG2_LabForge.ttm` is a byte-for-byte file copy of the installed CoppeliaSim Edu 4.11 `RG2.ttm`. Its SHA-256 is `aa20eb867afeb81c376bdfab7ef39fa07f771b905fe9a36b206a60d42a1f92b4`, matching the installed source. The model file was not edited.

`simulation/scenes/rg2_controller_diagnostic.ttt` is a separate file copied from `rg2_functional_test.ttt`. During preparation, the code verifies the copied model by loading/removing it through the installed sim-2 API, removes the embedded RG2 instance from this diagnostic copy, then loads `RG2_LabForge.ttm` as the active instance. It makes that model root static, sets a 5 ms synchronized step, adds/verifies the 16 mm rigid calibration cylinder, and saves only the diagnostic scene. The old functional scene and results remain untouched.

## Controller ownership

The Python supervisor in `rg2_controller.py` owns sequencing, step limits, measured stopping conditions, joint-limit checks, base-fixed checks, and collision monitoring. It uses only the already-tested `signal.RG2_open` interface: `1` for open and `0` for close. The supplied RG2 model Lua script remains the only writer of the motor command for `openCloseJoint` and the custom `centerJoint` callback. No Python joint command competes with that script.

The established mode evidence is: `openCloseJoint` is dynamic velocity mode, and `centerJoint` is dynamic custom mode. The functional test documented a 0.05 m/s and 20 N setting for the main actuator, with callback `velocity = (((-openCloseJoint_position / 2) - centerJoint_position) * 20)`. Preparation now records and verifies the embedded Lua source. It reads the existing `RG2_open` signal, with `1` for open and `0` for close. The controller checks the live control-mode properties before motion and does not attempt direct low-level control.

Velocity control is appropriate for bounded incremental motion because the supplied script already couples the actuator and center-joint callback. A target-position command to the motor would compete with that script and would not establish how `centerJoint` should be coordinated. The supervisor changes direction only between synchronized simulation steps and never commands a free-running duration or unrestricted closure.

## Base and measurement frames

The scene preparation code sets `/RG2` root shape `dynamics.dynamic=false` in the diagnostic scene. The root’s pose is recorded in every sample and checked for motion. The simulation time step is set to 0.005 s. Live Remote API calls showed variable measured joint and gap increments, so the controller uses measured feedback and an empirically conservative stop margin instead of relying on nominal travel per call. Every completed step is measured and joint bounds are checked.

Frames are defined as follows:

- **RG2 base:** `/RG2` pose.
- **Opening axis:** base-local +X.
- **Centreline:** base-local plane `x=0`, parallel to base-local Z.
- **Left contact reference:** closest point on the actual `leftLink1_visible` mesh to the right visible finger mesh, returned by `checkDistance`.
- **Right contact reference:** corresponding closest point on the actual `rightLink1_visible` mesh.
- **Touch proxy frames:** the full pose and dimensions of `leftTouch` and `rightTouch`.

The gap and displacement use closest points on the actual visible mesh shapes; the hidden touch proxies are recorded separately for comparison. In the installed hierarchy the left finger is on base-local +X and the right finger is on -X, so opening gap is projected from right to left (`left point - right point`) along base-local +X. CoppeliaSim returns closest points but not their surface normals, so the recorded shape-frame orientation and local-X opposition angle are orientation diagnostics, not a claim about exact mesh normals. Each sample stores UTC time, simulation time, root world pose, left/right contact point and shape pose in world and base frames, proxy poses/dimensions, both joint positions, minimum mesh distance, actual mesh-point gap along base-local +X, signed left/right outward displacement, symmetry error, and orientation angles. This avoids world X as a measurement default.

Symmetry is the absolute difference between left and right outward movement along base-local +X since the first sample. The gap is the signed projection between the closest points on the two visible finger meshes onto base-local +X. Negative values are retained as overlap evidence. Because a global minimum-distance query can select a point away from the intended pad region, the returned points and Euclidean distance are saved for review on every sample.

## Bounded sequence and stop behavior

The runner first issues 1, 2, and 4 synchronized opening steps and checks direction. It then opens toward 5 mm below the configured actuator upper bound. Each close uses measured gap feedback and an 8 mm early-stop margin above the 16 mm reference. The controller permits the measured transient after a direction reversal while continuing to enforce joint limits, then checks the gap through reopening. A cycle fails if any recorded close/reopen gap crosses below 16 mm, if movement stalls, if an unexpected collision is found, if the base moves, or if the step ceiling is reached. One live cycle completed with a final close-step gap of 26.37 mm and a minimum reopening gap of 21.37 mm; it stayed above 16 mm but did not calibrate to that target. Maximum observed left/right displacement difference was 2.68 mm. Repeatability is not established.

The 16 mm cylinder is static and placed away from the finger motion envelope. The controller does not insert it between the fingers or use it as a force-contact object. `checkCollision` is run for the known left and right touch/link1 overlaps and for whole-scene touch-proxy results. Known sensor-proxy overlaps are recorded and reported, never hidden. Any other returned pair aborts motion.

This is simulator control, not a physical RG2 driver. The script’s simulator 20 N motor cap is not represented as validated hardware force control, and no contact-conditioned stop is claimed.

## API verification

The CLI reads `COPPELIASIM_HOST` and `COPPELIASIM_PORT` from process environment, then `.env`, then `.env.example`; the current project configuration resolves to `127.0.0.1:24020`. `--preflight` checks TCP, creates a Remote API v2 client, reports the active scene/state and required path presence, and cleans up without modifying the scene or starting simulation.

The implementation uses APIs documented in the installed 4.11 sim-2 manual: `scene.loadModel`, `sceneObject.removeModel`, `sceneObject.getPose`, `object.setBoolProperty`, `scene.createObject`, `scene.save`, `scene.simulation.start/stop`, `joint.jointPosition`, and `sceneObject.checkCollision`. The installed client returns `sim.Pose` values from `getPose()`, which measurement conversion handles. The signal write and synchronized stepping match the prior functional runner. No direct joint target API is used.

## Repeatability and acceptance

The runner records all cycle endpoints, durations, step counts, joint positions, mesh gap, symmetry error, and collision observations. On an exception or Ctrl+C it writes raw samples already collected and completed cycle summaries to that run’s unique file. It does not introduce a symmetry or grasp tolerance. Measurement uncertainty and the eventual test tube/rack clearance requirements must be established before an acceptance threshold is chosen. A measured gap near 16 mm is geometric calibration evidence only; it does not demonstrate a grasp.
