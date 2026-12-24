# System requirements — v0.1

## Confirmed task

- Pick one test tube from a fixed source position.
- Place it at a fixed destination position.
- Operate the CoppeliaSim prototype from the VS Code terminal.

## Functional sequence

1. Initialize at home with gripper open.
2. Move to a safe approach pose above the tube.
3. Descend to grasp pose.
4. Close gripper and verify grasp.
5. Lift vertically.
6. Transfer to destination approach pose.
7. Descend and place tube.
8. Release and verify placement.
9. Retreat and return home.

## Phase 0 decision and blocker register

Values marked **provisional** are prototype inputs only. They must not be described as measured or approved workcell specifications.

| Decision/input | Current record | Status / owner action |
|---|---|---|
| Robot | UR5 from CoppeliaSim Edu 4.11 model library | Prototype model selected. Model provenance is the installed library; redistribution rights are unconfirmed, so asset inclusion remains provisional. |
| Gripper | OnRobot RG2 from CoppeliaSim Edu 4.11 model library; local copy `simulation/models/grippers/RG2_LabForge.ttm` | Prototype model selected. Redistribution rights are unconfirmed; physical contact grasp remains unvalidated. |
| Tube length / outside diameter / mass | Simulation uses a 100 mm × 16 mm cylinder from `config/test_tube.yaml`; physical tube not measured | Geometry is provisional. Physical mass is unknown; do not treat configured 10 g as measured. |
| Tube cap, material, orientation, grasp region | Simulation cylinder is upright; current grasp point is 75 mm above the base | Orientation/grasp point are provisional. Physical cap and material are unknown; owner must provide actual tube properties and permitted grasp region. |
| Source and destination fixtures | Prototype positions are in `config/workspace.yaml`; each pad is a 30 mm radius, 4 mm thick disc | No real rack or slot is selected. Prototype positions, pad geometry, and clearances remain provisional. |
| World frame | World origin `[0, 0, 0]`, +Z up in `config/workspace.yaml` | Prototype convention. Confirm it against the approved scene and robot base frame. |
| Tube pose reference at pick/place | Not defined | Blocker. Select the tube-local reference point and the world/task frame used for both poses. |
| Placement translation error | Tube centre in the world frame; target error is under 5 mm | Owner-defined target and reference. Keep acceptance scoring blocked until the physical tube/destination centre definition is implemented and verified. |
| Orientation tolerance | Not defined | Open. Confirm whether orientation is part of acceptance and specify its limit. |
| Collision acceptance | Intended contacts: UR5 base at table mounting face, tube on source/destination pad, RG2 fingers on tube during grasp/release | The measured UR5/Table overlap was addressed by raising the UR5 root 10 mm while preserving table and fixture world poses. The base bounding-box minimum is now 0.770350 m versus table top Z 0.770000 m; the measured pair query returns false, with no whitelist. This leaves 0.350 mm bounding-box clearance rather than verified mounting-face contact. The empty-tool path gate remains open because the first home move ended with 532.0 mm TCP error. Moving UR5 links or RG2 touching table/pads, any arm link touching the tube, and non-adjacent self-collision must fail. |
| Repeatability | At least 27 successful transfers in 30 consecutive trials | Proposed project target; define deterministic reset and failure accounting before acceptance runs. |
| Simulator/API baseline | CoppeliaSim Edu 4.11, ZeroMQ Remote API v2; endpoint defaults to port 24020 | Prototype baseline. Record exact simulator build, endpoint, and scene revision with each acceptance run. |
| Reset procedure | Reload the saved LabForge scene before a run | Prototype behavior. Verify reset state and preserve the documented scene-replacement warning before acceptance trials. |
| Cycle time | Not specified | Open; task owner to set only if cycle time is an acceptance criterion. |

**Phase 0 remains open** because actual tube properties, real fixture geometry/clearances, orientation tolerance, exact collision geometry, and asset redistribution rights are unresolved. Do not replace unknowns with the prototype YAML values. The placement reference is the tube centre in the world frame and the target is **under 5 mm** translation error; acceptance scoring remains blocked until that measurement is implemented and verified.

## Acceptance targets (provisional)

- At least 27 successful transfers in 30 consecutive test runs.
- Placement translation error under 5 mm, using the tube centre in the world frame.
- Zero unintended collisions in the defined collision set.
- Every unsuccessful run has a recorded failure state; do not claim targets as achieved without measured results.

## Open design inputs

- Actual tube dimensions, mass, cap, material, orientation, and allowable grasp region.
- Source and destination rack dimensions, slot geometry, and clearances.
- Final robot and gripper model/version and asset provenance/license.
- Tube pose reference point, placement frame, and any orientation tolerance.
- Intentional collision pairs and deterministic test reset procedure.
- Required cycle time, if applicable.
