# RG2 controller and measurement design

## Scope and asset isolation

`simulation/models/grippers/RG2_LabForge.ttm` is a byte-for-byte file copy of the installed CoppeliaSim Edu 4.11 `RG2.ttm`. Its SHA-256 is `aa20eb867afeb81c376bdfab7ef39fa07f771b905fe9a36b206a60d42a1f92b4`, matching the installed source. The model file was not edited.

`simulation/scenes/rg2_controller_diagnostic.ttt` is a separate file copied from `rg2_functional_test.ttt`. During preparation, the code verifies the copied model by loading/removing it through the installed sim-2 API, removes the embedded RG2 instance from this diagnostic copy, then loads `RG2_LabForge.ttm` as the active instance. It makes that model root static, sets a 5 ms synchronized step, adds/verifies the 16 mm rigid calibration cylinder, and saves only the diagnostic scene. The old functional scene and results remain untouched.

## Controller ownership

The Python supervisor in `rg2_controller.py` owns sequencing, step limits, measured stopping conditions, joint-limit checks, base-fixed checks, and collision monitoring. It uses only the already-tested `signal.RG2_open` interface: `1` for open and `0` for close. The supplied RG2 model Lua script remains the only writer of the motor command for `openCloseJoint` and the custom `centerJoint` callback. No Python joint command competes with that script.

The established mode evidence is: `openCloseJoint` is dynamic velocity mode, and `centerJoint` is dynamic custom mode. The functional test documented a 0.05 m/s and 20 N setting for the main actuator, with callback `velocity = (((-openCloseJoint_position / 2) - centerJoint_position) * 20)`. The original embedded Lua source was not available in the saved audit data; the controller therefore relies on the documented signal behavior and checks the live control-mode properties before motion. If the installed script’s behavior differs, the run aborts rather than attempting direct low-level control.

Velocity control is appropriate for bounded incremental motion because the supplied script already couples the actuator and center-joint callback. A target-position command to the motor would compete with that script and would not establish how `centerJoint` should be coordinated. The supervisor changes direction only between synchronized simulation steps and never commands a free-running duration or unrestricted closure.

## Base and measurement frames

The scene preparation code sets `/RG2` root shape `dynamics.dynamic=false` in the diagnostic scene. The root’s pose is recorded in every sample and checked for motion. The simulation time step is set to 0.005 s; at the script’s documented 0.05 m/s, this bounds nominal actuator travel to 0.25 mm per physics step before linkage amplification. Every step is still measured and joint bounds are checked.

Frames are defined as follows:

- **RG2 base:** `/RG2` pose.
- **Opening axis:** base-local +X.
- **Centreline:** base-local plane `x=0`, parallel to base-local Z.
- **Left contact reference:** closest point on the actual `leftLink1_visible` mesh to the right visible finger mesh, returned by `checkDistance`.
- **Right contact reference:** corresponding closest point on the actual `rightLink1_visible` mesh.
- **Touch proxy frames:** the full pose and dimensions of `leftTouch` and `rightTouch`.

The gap and displacement use closest points on the actual visible mesh shapes; the hidden touch proxies are recorded separately for comparison. CoppeliaSim returns closest points but not their surface normals, so the recorded shape-frame orientation and local-X opposition angle are orientation diagnostics, not a claim about exact mesh normals. Each sample stores UTC time, simulation time, root world pose, left/right contact point and shape pose in world and base frames, proxy poses/dimensions, both joint positions, minimum mesh distance, actual mesh-point gap along base-local +X, signed left/right outward displacement, symmetry error, and orientation angles. This avoids world X as a measurement default.

Symmetry is the absolute difference between left and right outward movement along base-local +X since the first sample. The gap is the signed projection between the closest points on the two visible finger meshes onto base-local +X. Negative values are retained as overlap evidence. Because a global minimum-distance query can select a point away from the intended pad region, the returned points and Euclidean distance are saved for review on every sample.

## Bounded sequence and stop behavior

The runner first issues 1, 2, and 4 synchronized opening steps and checks direction. It then opens to 5 mm below the configured actuator upper bound. For each of 10 repeatability cycles, it closes one synchronized step at a time. After the first observed gap change, a one-step linear prediction stops before another step is expected to cross 16 mm. If an actual step crosses 16 mm, the cycle fails and the simulation is stopped. Reaching a joint bound, wrong-direction motion, a stall, unexpected collision, moving base, or step-count ceiling also aborts the run.

The 16 mm cylinder is static and placed away from the finger motion envelope. The controller does not insert it between the fingers or use it as a force-contact object. `checkCollision` is run for the known left and right touch/link1 overlaps and for whole-scene touch-proxy results. Known sensor-proxy overlaps are recorded and reported, never hidden. Any other returned pair aborts motion.

This is simulator control, not a physical RG2 driver. The script’s simulator 20 N motor cap is not represented as validated hardware force control, and no contact-conditioned stop is claimed.

## API verification

The CLI reads `COPPELIASIM_HOST` and `COPPELIASIM_PORT` from process environment, then `.env`, then `.env.example`; the current project configuration resolves to `127.0.0.1:24020`. `--preflight` checks TCP, creates a Remote API v2 client, reports the active scene/state and required path presence, and cleans up without modifying the scene or starting simulation.

The implementation uses APIs documented in the installed 4.11 sim-2 manual: `scene.loadModel`, `sceneObject.removeModel`, `sceneObject.getPose`, `object.setBoolProperty`, `scene.createObject`, `scene.save`, `scene.simulation.start/stop`, `joint.jointPosition`, and `sceneObject.checkCollision`. The signal write and synchronized stepping match the prior successful functional runner. No direct joint target API is used.

## Repeatability and acceptance

The runner records all cycle endpoints, durations, step counts, joint positions, mesh gap, symmetry error, and collision observations. On an exception or Ctrl+C it writes raw samples already collected and completed cycle summaries to that run’s unique file. It does not introduce a symmetry or grasp tolerance. Measurement uncertainty and the eventual test tube/rack clearance requirements must be established before an acceptance threshold is chosen. A measured gap near 16 mm is geometric calibration evidence only; it does not demonstrate a grasp.
