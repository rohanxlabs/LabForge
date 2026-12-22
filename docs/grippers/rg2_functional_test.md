# RG2 functional characterization

## 1. Test context

- **Dedicated scene:** `simulation/scenes/rg2_functional_test.ttt`
- **Remote API:** ZeroMQ Remote API v2 / object-oriented sim-2
- **Endpoint:** `127.0.0.1:24020`
- **Client:** `coppeliasim-python` 4.11.0.post2
- **Synchronized simulation:** enabled
- **Completed steps:** 25
- **Exit:** successful; no runtime failures
- **Motion control:** existing supplied RG2 Lua simulation script and scene signal `RG2_open`
- **Safety:** no original RG2 model, `gripper_asset_audit.ttt`, or `ur5_asset_audit.ttt` was modified
- **No physics grasp:** friction-based or connector-based grasping was not tested

The result inventory is [rg2_functional_test.json](inventories/rg2_functional_test.json).

## 2. Existing control mechanism

The supplied script directly controls `/RG2/rightJoint/rightLink/rightJoint/rightLink/openCloseJoint`:

- Opening: scene signal `RG2_open=1`
- Closing: scene signal `RG2_open=0`
- Motor velocity: `0.05 m/s`
- Motor force: `20 N`
- `centerJoint` custom callback:
  `velocity = ((-motor_position / 2) - center_current_position) * 20`

The script callback was initialized and ran under synchronized stepping. No direct joint command or undocumented API method was used. The low-level v2 `setTargetVelocity` and `setTargetPosition` methods remain available, but this test used the model's supplied script signal interface to avoid bypassing its linkage controller.

## 3. Opening and closing measurements

The inner gap is calculated from the runtime X separation of `leftTouch` and `rightTouch`, minus their measured X half-extents:

`gap = abs(left_world_x - right_world_x) - (left_dim_x + right_dim_x)/2`

The 0.5 mm uncertainty in the JSON is a geometry measurement uncertainty, not a calibrated hardware tolerance.

| State | Motor position | Calculated inner gap | Classification |
|---|---:|---:|---|
| Static baseline | `0.0 m` | `47.1952 mm` | DIRECTLY MEASURED poses / CALCULATED gap |
| Startup after 5 closing steps | `-0.0267 m` | `21.5876 mm` | CALCULATED |
| Opening batch 1 | `0.0006 m` | `69.0715 mm` | CALCULATED |
| Maximum opening batch | `0.0538000 m` | `100.9858 mm` | CALCULATED |
| Closing batch 1 | `0.0208085 m` | `-3.8927 mm` projected overlap | CALCULATED; overlap state |
| Minimum lower-bound batch | `-0.04799995 m` | `-3.4477 mm` projected overlap | CALCULATED; overlap state |

The first closing batch unexpectedly produced a negative projected gap despite stopping above the lower bound. The final lower-bound batch remained in projected overlap. This indicates that the proxy separation is not a safe, positive hardware-equivalent opening limit and should not be treated as a real-world gap spec.

**Maximum opening change from startup:** `79.3982 mm`.

## 4. Finger symmetry

The opening batch 1 had low X symmetry error (`0.491 mm`). The maximum-opening batch had X symmetry error `31.423 mm` across that incremental batch. The startup-to-maximum overall left/right X displacement difference was `6.569 mm`:

- Left touch movement from startup to maximum: `42.984 mm` X
- Right touch movement from startup to maximum: `36.415 mm` X
- Overall absolute X displacement difference: `6.569 mm`

Closing showed a transient first batch with `406.628 mm` incremental X symmetry error, followed by a final near-symmetric sample (`0.374 mm`) at the lower bound. The measured motion path is therefore not a stable symmetric open/close characterization. `centerJoint` followed the script callback, but the callback did not produce a verified symmetric finger trajectory in this test.

**Conclusion:** both finger proxies moved, but the mechanism should not be assumed symmetric. Independent `centerJoint` behavior and a more controlled sweep are unresolved.

## 5. Collisions and abnormal motion

At every measured opening and closing batch, `leftTouch.checkCollision()` reported a collision pair containing:

- Object 23: `/RG2/leftJoint/leftLink/leftJoint/leftLink/leftForceSensor/leftTouch`
- Object 21: `/RG2/leftJoint/leftLink/leftJoint/leftLink/leftLink1_visible`

This collision check is direct CoppeliaSim geometry checking, but the test used the supplied hidden touch proxy. The result may represent intentional or overlapping proxy/link geometry rather than a verified physical finger collision. It is not enough to approve safe motion.

The closing first batch moved finger proxies substantially while projected X gap changed from positive to negative, and the largest closing increment produced a large apparent symmetry error. These observations require GUI/script mechanism inspection before continued motion testing.

## 6. Calibration cylinders

The cylinders were 12, 16, 18 and 20 mm diameter. They were not used as dynamic grasp objects and no physics grasp was tested.

At the final closing state:

| Cylinder | Calculated inner-gap fit at minimum state | Result |
|---:|---|---|
| 12 mm | `-3.448 mm gap` | NOT FIT |
| 16 mm | `-3.448 mm gap` | NOT FIT |
| 18 mm | `-3.448 mm gap` | NOT FIT |
| 20 mm | `-3.448 mm gap` | NOT FIT |

Using only the maximum measured inner-gap state (`100.986 mm`), all four cylinders are geometrically small enough to fit. This is a size-only geometric result and does not establish finger placement, contact, alignment, friction, or grasp.

The cylinders' `leftTouch.checkDistance` and `rightTouch.checkDistance` calls at the final position returned zero distance for all four, consistent with the final overlap state. The cylinders are calibration objects only.

## 7. Control and unresolved mechanics

Confirmed:

- The existing Lua script exposes an effective scene-signal open/close mechanism.
- `openCloseJoint` responded to synchronized stepping and reached the upper bound and lower bound in the test.
- `centerJoint` changed during the test and is controlled by the supplied script callback.
- The test stayed within the motor bound values.
- No motion exceeded `openCloseJoint` bounds.
- All 25 steps completed and cleanup stopped simulation.

Unknown or unresolved:

- Actual real-world opening specification
- True safe minimum opening
- The origin of touch-proxy vs. visible-link collision reports
- Whether the model's closing trajectory is physically stable
- Whether the four linkage closure pairs provide symmetric motion
- Whether `centerJoint` can or should be independently controlled
- Whether the script callback is the preferred integrated controller
- Whether the model can grasp cylinders reliably under dynamics
- Finger collision geometry and any abnormal motion under different step sizes or model states

## 8. Selection decision

**Outcome B: Suitable only after custom gripper-control development.**

Evidence: the supplied script provides a working open/close signal and low-speed joint control, but the test demonstrated unresolved asymmetry, closing overlap, persistent proxy/link collision reporting, and no validated physics grasp. Custom controller validation and mechanism review are required before UR5 integration design can proceed.
