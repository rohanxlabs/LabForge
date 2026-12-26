# LabForge requirements and acceptance status

> LabForge is a CoppeliaSim simulation prototype. It is not validated medical or laboratory equipment and does not control real hardware. Configured geometry and physical properties are simulation assumptions, not measured physical specifications. Current evidence and gate status are summarized in [README.md](../README.md) and [BASELINE_CLOSEOUT_STAGE_0.4.md](BASELINE_CLOSEOUT_STAGE_0.4.md).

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
| Home target | `config/workspace.yaml targets.home` is the runtime source of truth; current prototype value is `[0.0, 0.15, 1.07]` m | This pose was historically recorded and is intentionally distinct from the obsolete baseline placeholder `[0.0, -0.05, 0.95]` m. The value remains provisional; [one historical home-only run](../results/phase2_home_only_live_measured.log) recorded 0.507 mm TCP position error and 0.017 deg orientation error. |
| Tube pose reference at pick/place | Simulation-only definition: generated cylinder geometric centre/object origin in the world frame. The builder places the cylinder origin at source Z plus half its configured length. | Explicitly approved in `config/task.yaml` acceptance metadata for this simulation only; this does not define a physical-tube reference. |
| Placement translation error | Simulation-only target: expected destination centre = destination fixture XYZ plus half the configured tube length in Z; error must be **strictly under 5 mm** (exactly 5 mm fails). | One YAML value supplies both `placement_check_tolerance` and the approved acceptance tolerance. Orientation remains measured but unscored. No live scored transfer has passed review. |
| Orientation tolerance | Orientation is unscored for the simulation-only portfolio target. The measured orientation error should still be recorded. | No physical orientation acceptance is defined. |
| Collision acceptance | Intended contacts: UR5 base at table mounting face; tube on source/destination pad; RG2 fingers on tube only during GRASP, LIFT, DESTINATION_APPROACH, or LOWER | The measured UR5/Table pair has 0.350 mm bounding-box clearance after the earlier approved 10 mm root raise. The monitor now checks non-adjacent UR5 visible-link pairs, UR5/RG2 inter-model collision, and UR5 visible links against the table; the named `ur5_base_table_mount` whitelist permits only the exact root/Table or base-link/Table handle pair, alongside state-gated exact finger/tube pairs. The grasp monitor also requires tube-centre relative-pose drift to stay within 3 mm and 5 degrees during LIFT, DESTINATION_APPROACH, and LOWER. No further base-height change was made. Offline fake-simulator coverage passes; live collision/path/grasp validation remains a human-run gate and has not been claimed. |
| Repeatability | Exactly 30 ordered trials in one batch; at least 27 scored successes; zero collision or safety-stop trials. | Offline records/aggregation enforce one batch ID, unique indices 1–30 in timestamp order, consistent identifiers, verified reset, immutable trial records, and stopping on safety events. No live batch has run. |
| Simulator/API baseline | CoppeliaSim Edu 4.11, ZeroMQ Remote API v2; endpoint defaults to `127.0.0.1:24020`. | Exact patch/build must be recorded from the simulator About dialog for each live run; the latest startup-failure record has a null simulator version. |
| Reset procedure | Reload the saved LabForge scene and verify the generated cylinder starts at the configured source pose. | Implemented offline with 1 µm position and 0.001° orientation comparison bounds; these are software consistency checks, not physical acceptance tolerances. Preserve the scene-replacement warning. |
| Asset provenance/licensing | UR5 from the installed CoppeliaSim Edu library; RG2 project copy matches the inspected library file. | Redistribution rights are unconfirmed. Keep local assets out of source archives until licenses are verified; the project MIT license does not apply to third-party models. |
| Cycle time | Not specified | Open; task owner to set only if cycle time is an acceptance criterion. |

**Phase 0 remains open** because actual tube properties, real fixture geometry/clearances, exact collision geometry, and asset redistribution rights are unresolved. Do not replace unknowns with prototype YAML values. The simulation-only scoring target is the generated cylinder centre in the world frame and **strictly under 5 mm** translation error, with orientation unscored. Its metadata and runtime check are implemented for the simulation, but no live transfer has passed review.

## Acceptance targets (simulation-only; not currently scoreable)

- Exactly 30 ordered trials in one batch, with at least 27 scored successes.
- Placement translation error under 5 mm, using the generated cylinder geometric centre/object origin in the world frame.
- Orientation is unscored; retain its measured error.
- During a grasped transfer, tube-centre drift relative to the TCP must remain within 3 mm and 5 degrees.
- Zero unintended collisions in the defined collision set.
- Every outcome is retained, including failed, aborted, and unscored trials; do not replace or retry a failed index.
- Batch records must prove one batch ID, ordered unique indices 1–30, non-overlapping execution timestamps, consistent code/config/scene/simulator identifiers, verified reset, no running/unscored/aborted records, and no collision or safety-stop trials.

## Portfolio gates G0–G6

| Gate | Requirement | Current status |
|---|---|---|
| G0 — Scope and assumptions | Clearly label simulation-only scope and distinguish assumptions from physical measurements. | **DONE as documentation**; physical workcell requirements remain open. |
| G1 — Windows setup and offline checks | Reproducible environment, valid configuration, full offline tests. | **DONE for the prototype only** after the documented offline checks pass. |
| G2 — Simulator/scene preflight | Record exact simulator build/API/endpoint/scene IDs and validate scene bindings without motion. | **NOT DONE for the current acceptance version**; historical limited preflights do not record all identifiers. |
| G3 — Dynamic startup and empty-tool path | Dynamic joint hold and approved empty-tool path complete with no drift/collision. | **NOT DONE**; latest retained startup log failed the joint-hold threshold. |
| G4 — Contact grasp and release | Bilateral simulator contact; held-pose limits; contact loss and stable release, all in live evidence. | **NOT DONE**; no successful live grasp record. |
| G5 — Placement measurement/scoring | Approved simulation-only reference and strict under-5-mm metadata; expected/final world-frame centre and translation/orientation measurements recorded. | **OFFLINE IMPLEMENTED; LIVE NOT VALIDATED**; no prerequisite contact-based transfer has passed live review. |
| G6 — Repeatability | One ordered 30-trial batch; ≥27 scored successes, zero collisions/safety stops, verified reset and consistent IDs. | **OFFLINE INFRASTRUCTURE IMPLEMENTED; NOT RUN**; no live batch exists. |

## Open design inputs

- Actual tube dimensions, mass, cap, material, orientation, and allowable grasp region.
- Source and destination rack dimensions, slot geometry, and clearances.
- Final robot and gripper model/version and asset provenance/license.
- Tube pose reference point, placement frame, and any orientation tolerance.
- Intentional collision pairs and deterministic test reset procedure.
- Required cycle time, if applicable.
