# RG2 mechanical and control diagnosis

## Decision

**Recommendation B: keep RG2 as a candidate only with a custom, base-fixed diagnostic/controller pass in a copy of the model.** The supplied scene-signal controller is a functioning simulator demonstration, but the available measurements do not validate symmetric finger travel, a safe closing gap, tube contact, or a force-limited grasp. Do not proceed to UR5 integration or a glass-tube grasp from these results.

## Evidence preservation and scope

The asset audit, functional test JSON, functional test report, and original RG2 model were left unchanged. This report uses the saved object inventory and the existing raw functional samples. No new motion test was run: the existing samples omit per-step RG2 root poses and contact-proxy orientations, and a remote connection to the already running CoppeliaSim instance did not return. Re-running the old runner would overwrite the raw results, so it was not used.

The existing runner did save both the contact proxy center coordinates and reported finger deltas. It did not save enough pose data to recompute all finger travel in RG2-local coordinates. Details are in [symmetry analysis](inventories/rg2_symmetry_analysis.json) and [collision analysis](inventories/rg2_collision_analysis.json).

## Coordinate frame and symmetry

The audited RG2 root has identity world orientation and its local +X is the nominal jaw-opening axis in the stopped asset scene. The left and right touch proxy shapes have matching world orientations in that baseline. Their local X dimensions therefore support the original projected X gap calculation at baseline; the fact that each proxy's orientation is rotated relative to its force-sensor parent does not mean its X dimension maps to world Z. The previous interpretation that this was simply a width-axis mistake is incorrect.

The 31.423 mm figure is the absolute sum of the two saved proxy X deltas in opening batch 2. That batch is only five simulation steps. Its saved component deltas do not reconcile with the consecutive recorded proxy world positions: from batch 1 to batch 2, left X changes by +18.801 mm and right X by -13.114 mm, while the saved delta fields say +15.452 mm and +15.971 mm. The batch error therefore cannot be treated as a trustworthy physical asymmetry measurement.

The startup-to-maximum absolute world positions also include substantial assembly translation. The two proxies move from roughly +14.9/−11.2 mm X at startup to +57.9/−47.6 mm at maximum opening, then both jump to around +218 mm during closing. Since the RG2 root pose was not recorded, common base translation and actual finger travel cannot be separated. The unusually large first closing error (406.628 mm) has the same problem. At the lower joint bound the saved batch metric is only 0.375 mm, but that does not repair the missing base-relative trajectory.

At the audited baseline, left/right touch proxy dimensions differ by less than 0.001 mm per axis, and corresponding visible link1 dimensions are nearly identical. No substantial nominal geometric asymmetry is evident. Thus:

- Coordinate-frame selection: world X coincides with base-local X in the audited baseline, but motion samples lack base poses.
- Contact references: the runner used hidden sensor proxies rather than verified physical contact patches.
- Geometry: corresponding proxy and link dimensions are essentially mirrored/equal at baseline.
- Linkage/control: cannot be isolated from the saved samples. The 31.423 mm result is not proof of mechanical asymmetry and is not fully attributable to a specific artifact.

A decisive measurement needs to log the RG2 root transform and each contact reference's world pose/quaternion at every step, then transform both contact points and face extents into the instantaneous root frame. It should also preserve the raw world samples and report left and right signed axial movements separately.

## Collision pair

`leftTouch` (shape handle 23) is a hidden, convex, non-collidable proxy under `leftForceSensor` (handle 22). `leftLink1_visible` (shape handle 21) is visible and collidable under the neighboring articulated link branch. They are not direct parent/child objects. The test's collision query repeatedly returns handles 23 and 21, but the proxy has `collidable=false`; this establishes an overlap in the query geometry, not a physics-resolved contact between two collidable bodies.

The proxy is located within the same finger assembly and appears to overlap its visible link intentionally as a sensor/proxy arrangement. Classification: **1, intentional sensor/proxy overlap (probable; moderate confidence)**. Exact mesh intersection and author intent are not proven. Right-side shapes mirror the left dimensions/properties, but the right equivalent pair was not queried, so its collision status remains unknown. The available inventory contains no explicit collision-collection membership IDs; `collectionSelfCollisionIndicator` values alone do not establish collection membership. Do not globally disable collision detection based on this result.

## Control architecture

The supplied Lua script responds to scene signal `RG2_open`: `1` requests opening and `0` closing. It drives `/RG2/rightJoint/rightLink/rightJoint/rightLink/openCloseJoint`, a prismatic joint in dynamic velocity mode, at a reported 0.05 m/s and 20 N motor force cap. The available travel is from approximately −48.0 mm to +53.8 mm. This is motor-joint travel, not jaw opening.

The script also applies a custom callback to `centerJoint`: `velocity = (((-openCloseJoint_position / 2) - centerJoint_position) * 20)`. Thus the center joint follows a scripted position relationship through velocity feedback. The four paired loop-closure dummy sets couple the linkage mechanically in simulation; they are not evidence that individual joints are configured as dependent/mimic joints. Opening and closing are opposite signal states on the same actuator, not independent finger commands.

The supplied control has a position relationship for the center joint, but the main actuator is velocity commanded until the joint range/other mechanism constraints stop it. The 20 N value is a simulator motor-force cap, not a verified tube contact force or a validated force-limited stop. No contact-conditioned stop was established. External Python can safely use the existing signal interface in a dedicated copy and synchronized stepping, as the old runner did. Low-level joint velocity/position calls can also be issued through the simulator API, but bypassing the supplied script may break coordination and should be confined to a controlled model copy. None of these simulator calls is equivalent to a real RG2 hardware command interface; hardware needs its own validated driver, limits, and force/contact behavior.

## 16 mm tube suitability

The existing maximum projected proxy gap is 100.986 mm, so a 16 mm diameter object has ample size clearance in that recorded open state. This is a geometric fit indication only. It does not confirm a usable contact patch, alignment, or both fingers reaching the object symmetrically. The model's visible link meshes are nearly mirrored, but the exact inner contact surfaces and their motion are not measured by the proxy-center test.

The current simulator script has no demonstrated way to command a repeatable 16 mm jaw position: it runs the motor by velocity until a bound or external signal change. `centerJoint` follows its callback rather than serving as an independent jaw target. A controller could stop at a calibrated position in a copy, but that position and the relationship between motor travel and physical opening must first be measured with the gripper base fixed. There is no verified contact detection/force-limited stopping condition for a tube. No physics-based glass-tube grasp was conducted.

## Required next diagnostic

Use a separate copy of the RG2 scene with its base fixed, without changing the installed/original model. Capture root-local touch poses and orientations every step during a slow sweep in both directions; log both proxy and actual inner visible surface references; query left and right proxy/link collision pairs and record collection/filter membership; and calibrate motor travel against the gap. Then assess a 16 mm position stop and force/contact handling using a non-glass surrogate before considering any fragile object. The existing raw characterization remains the evidence baseline for that follow-up.

## Validation

`src/validate_config.py` is the repository's existing validator and was run. `tests/README.md` states that simulation integration tests will be added; there is no executable test suite in `tests/`. The RG2 functional runner was not rerun because it writes to and saves over the existing functional result/scene, conflicting with the preservation requirement. No physics grasp or UR5 assembly was performed.
