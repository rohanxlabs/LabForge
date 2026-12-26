# LabForge progress

**Status snapshot:** 2026-12-26 15:50 local
**Project scope:** CoppeliaSim Edu simulation only. LabForge is not validated medical or laboratory equipment and does not control real hardware.

The canonical gate table is in [README.md](README.md) and [docs/requirements.md](docs/requirements.md). The repository is not acceptance-ready. Preserve all failed logs and records in `results/`; these local files are ignored by Git and are not included in source archives.

## Current evidence

- **Offline configuration/tests:** project configuration validation and fake-simulator tests are available. They establish code/config behavior only.
- **Historical limited home result:** `results/phase2_home_only_live_measured.log` reports 0.507 mm TCP position error and 0.017° orientation error for that specific scene/run. It does not establish current dynamic startup hold, path safety, or a full task pass.
- **Latest startup attempt:** `results/home_ik_startup_joint_hold_20261226_1546.log` reports startup joint-hold step 1 maximum drift of `0.000455043398 rad` (`0.026072°`) against `0.00001 rad` allowed. The runtime stopped during initialization; no home motion or path check followed. Cleanup called `stopSimulation` and returned. The log does not include an exact simulator build identifier.
- **Retained full-task failure:** `results/trial-ac05d95c60e64d8ea3cac466f32f1572.json` and `results/package4_contact_grasp_live_20261226_152132_260.log` record an UR5 link3/Table collision during HOME. No grasp stage was reached; this is not contact-grasp evidence.
- **Other IK evidence:** `results/home_ik_preflight_20261226_review2.log` got past home validation but rejected `source_approach`; the closest reported candidate exceeded the unchanged 0.5 rad per-joint limit. This is separate from the latest startup-hold failure.
- **Package 5/6 offline update:** the current worktree now has approved simulation-only cylinder-centre metadata, a strict under-5-mm shared threshold, reset verification, schema-v2 batch/index records, safety-stop handling, and an ordered 30-record aggregator. No live transfer or batch was run; no 27/30 result is claimed.

## G0–G6

| Gate | Status | Evidence / remaining work |
|---|---|---|
| G0 — Scope and assumptions | **DONE as documentation** | Explicit simulation-only disclaimer; physical tube/rack properties remain assumptions. |
| G1 — Windows setup and offline checks | **DONE for the prototype only** | Install/test steps are documented; run `python -m src.validate_config` and `python -m pytest -q`. |
| G2 — Simulator/scene preflight | **NOT DONE for acceptance** | Historical limited checks exist; capture exact simulator build/API endpoint and identifiers for the acceptance scene. |
| G3 — Dynamic startup and empty-tool path | **NOT DONE** | Latest startup hold failed its drift limit; motion safety remains blocked. |
| G4 — Contact grasp/release | **NOT DONE** | Retained full-task record failed at HOME; no bilateral contact/held-transfer/release pass exists. |
| G5 — Placement scoring | **OFFLINE IMPLEMENTED; LIVE NOT VALIDATED** | Config metadata and runtime checks share the strict under-5-mm simulation-only centre reference; orientation is measured but unscored. No prerequisite contact transfer has passed live review. |
| G6 — Repeatability | **OFFLINE INFRASTRUCTURE IMPLEMENTED; NOT RUN** | Batch ID/order, reset, identifier, immutable-record, and safety-stop requirements are enforced offline. No live batch exists. |

## Superseded conclusions

The earlier Stage 0.1 kinematic probe and documents that called Package 3 “passed,” described the collision blocker as resolved, or asserted a confirmed motor-mode root cause are historical only. Kinematic interpolation is not dynamic joint holding. Later retained logs show startup drift and UR5/Table collision; their measured observations supersede those conclusions. The old `NEXT_STEPS.md` also described Package 3 as validated and Package 4 as ready; that status has been replaced with current blockers.

No live motion, scene edit, trial retry, or repeatability batch is authorized by this status note. Configuration was changed only to implement the explicitly specified simulation acceptance threshold and metadata; physical simulation inputs remain unchanged. See [docs/BASELINE_CLOSEOUT_STAGE_0.4.md](docs/BASELINE_CLOSEOUT_STAGE_0.4.md) for the evidence ledger and [docs/PACKAGE_4_GRASP_TEST.md](docs/PACKAGE_4_GRASP_TEST.md) for the separate one-run contact gate.
