# Gripper and robot interface comparison

This evidence-based comparison covers the audited UR5 arm and the RG2 gripper candidate. It does not select a final gripper or authorize assembly or motion.

| Item | UR5 | RG2 |
|---|---|---|
| Audited model subtree | 22 objects | 47 objects |
| Actual joints | 6 revolute | 13: 6 revolute, 5 prismatic, 2 spherical |
| Joint-control evidence | 6 dynamic, position-control joints | 1 velocity-control (`openCloseJoint`), 1 custom-control (`centerJoint`), 11 free; none reports dependent mode |
| Candidate interface | Terminal force sensor `/UR5/.../connection` | Force sensor `/RG2/attachPoint`, relative Z `0.1444999874 m` |
| Assembly dummies | None in subtree | None; all 8 dummies are internal loop closures |
| Confirmed direct assembly compatibility | Not established | Not established |
| Motion/contact tests | Not part of read-only audit | Not part of read-only audit |

## RG2 evidence and open questions

- The loaded root is `/RG2`, `modelBase=true`; its acknowledgment credits On Robot ApS. A matching installed `RG2.ttm` exists, but exact source-file provenance for this scene instance is not independently proven.
- `openCloseJoint` is a plausible actuator from its prismatic type and velocity-control mode. The installed sim-2 runtime documents `joint.setTargetVelocity`; this method was inspected, not invoked.
- Reciprocal loop-closure pairs connect the center and left/right/open-close mechanism. The actual finger trajectory, symmetry, usable open/close interface, and theoretical jaw-opening limits remain unverified.
- Current hidden, non-collidable touch-proxy shapes yield an approximate calculated gap of `47.1952 mm`; their centers are `51.6956 mm` apart. Neither value is a tested operating range or real-hardware specification.
- `attachPoint` and UR5 `connection` are force sensors, not proof of mating geometry or assembly compatibility.

## Mounting assessment

Neither model provides a confirmed complementary assembly-dummy pair. A custom mount or adapter is likely, but whether one is strictly necessary cannot be confirmed until GUI inspection establishes interface geometry, flange faces, axes, and fastener patterns. No mounting was attempted.

## Selection status

**No final gripper is selected.** Inspect mating interfaces and test the candidate's mechanism and control interface only under a separately authorized, controlled simulation plan. See the [RG2 read-only audit](rg2_asset_audit.md) and [UR5 asset audit](../robot_asset_audit.md) for complete evidence.

## Functional characterization status

A separate stopped-to-stepped live test was completed in `simulation/scenes/rg2_functional_test.ttt`. It used the existing `RG2_open` signal and synchronized simulation steps; no original audit scene or UR5 model was modified.

Observed evidence:

- The measured inner touch-proxy gap moved from `47.195 mm` at the static baseline to approximately `101 mm` at the maximum documented opening command, and to proxy overlap at the closing limit.
- The opening showed asymmetry of `6.569 mm` in overall left/right X displacement from the startup pose.
- Closing first crossed to a positive `1.608 mm` gap, then reached a negative `-3.448 mm` projected overlap at the lower motor bound.
- `leftTouch.checkCollision()` reported its own hidden proxy and visible link handle `21` in every measured state. This is unresolved and may indicate model geometry overlap; it prevents a clean collision-safety verdict.
- The 12, 16, 18 and 20 mm calibration cylinders do not geometrically fit in the tested minimum-gap/closing state. Their 12-20 mm diameters fit the approximately 101 mm maximum-gap state by size alone.
- No friction-based grasp or physics-based grasping was tested.

Current outcome: **B — suitable only after custom gripper-control development.** The supplied script exposes a usable open/close signal, but custom development and additional validation are still required for symmetric, collision-checked control.
