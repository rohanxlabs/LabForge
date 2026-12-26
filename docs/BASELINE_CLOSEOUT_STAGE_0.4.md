# LabForge Closeout Baseline — Stage 0.4

**Recorded:** 2026-12-26
**Checkout observed:** `main` at `ddaf9c252540de1812d7c8dde8c446cea55658ba`
**Purpose:** Reconcile retained evidence and establish safe package gates. This is an evidence review; no simulator motion was run.

## Subsequent offline implementation update

The status snapshot and G5/G6 implementation statements below describe the checkout at the recorded review time; they are historical where they conflict with the current working tree. Subsequent offline code/configuration work now:

- sets the simulation-only geometric-centre/world-frame acceptance reference and one strict under-5-mm value in `config/task.yaml`; exactly 5 mm is not accepted;
- records expected/final world-frame poses, translation and orientation measurements, approval metadata, reset verification, code/config/scene/simulator identifiers, collision events, batch ID, and ordered trial index;
- validates exactly 30 finalized ordered records in one batch, at least 27 scored successes, verified reset, consistent identifiers, and zero collision or safety-stop trials; historical standalone records are filtered by explicit batch ID;
- stops a batch after a recorded safety stop, collision, abort, or setup/motion safety failure and preserves completed trial records.

These are offline implementation properties only. No CoppeliaSim motion was run for this update. The retained startup-drift and HOME-collision failures remain unchanged; G3 and G4 still lack live passes, G5 has no live scored transfer, and G6 has no live batch. Do not treat this implementation update as live acceptance evidence. The portfolio status in [README.md](../README.md) and [docs/requirements.md](requirements.md) is authoritative for the current working tree.

## Portfolio status update — 2026-12-26 15:50 local

The project is a CoppeliaSim simulation prototype, not validated medical or laboratory equipment and not a real-hardware controller. This update supersedes prior gate conclusions where newer retained evidence disagrees.

The latest live startup log, [home_ik_startup_joint_hold_20261226_1546.log](../results/home_ik_startup_joint_hold_20261226_1546.log), reports `0.000455043398 rad` maximum drift at startup hold step 1 against `0.00001 rad` allowed. It stopped before HOME motion. The log shows the configured targets were reachable at tool yaw 180° and six joints matched configured order, but it does not record an exact simulator build. Cleanup called `stopSimulation` and returned.

The latest retained full-task trial, [trial-ac05d95c60e64d8ea3cac466f32f1572.json](../results/trial-ac05d95c60e64d8ea3cac466f32f1572.json), failed at HOME on an unexpected UR5 link3/Table collision; it did not reach grasp. The corresponding [Package 4 live log](../results/package4_contact_grasp_live_20261226_152132_260.log) preserves the failure and traceback. No successful live contact grasp or 30-trial batch is retained.

The simulation-only placement target requested for portfolio scoring is the generated cylinder geometric centre/object origin in world coordinates, under 5 mm translation error, with orientation unscored. The current runtime still records the reference as unapproved and `config/task.yaml` retains a 15 mm prototype check. Do not score until runtime acceptance metadata and the threshold agree. The current runner also lacks batch ID/index proof and stop-on-every-collision behavior.

Current worktree observation: branch `main`, HEAD `ddaf9c252540de1812d7c8dde8c446cea55658ba`, with 20 modified tracked files and 3 untracked files. It is not a clean acceptance checkout. The CoppeliaSim Edu baseline is 4.11 / ZeroMQ Remote API v2 / default `127.0.0.1:24020`; capture the About-dialog patch/build for each live run. The saved-scene backup and `simulation/scenes/LabForge.ttt` were byte-identical at inspection. UR5/RG2 redistribution rights remain unconfirmed; source archives exclude model and scene binaries.

## Repository state at the earlier Stage 0.4 inspection (historical; superseded)

The live checkout does not match the user-described starting state (`wp/05-rebuild-scene-collision-free`, `36df100`, 49 modified files, 3 untracked files). At inspection it was on `main` at `ddaf9c2`, tracking `origin/main`, with no staged changes, two unstaged tracked changes, and no untracked files. The only remote is `origin` (`https://github.com/rohanxlabs/LabForge.git`).

| Path | State | Content summary |
|---|---|---|
| `src/pick_and_place.py` | Modified, unstaged | Removes an attempted per-joint Lua motor-script attachment block and static clearance-print loop; adds `RELEASE` to the state-gated finger/tube expected-contact states. Runtime sim-time logging remains. |
| `tests/test_pick_and_place.py` | Modified, unstaged | Adds one offline assertion that finger/tube contact is expected in `RELEASE` and rejected in `RETREAT`. |
| `config/` | Clean | No config changes in this checkout. |
| `src/task_controller/` and RG2 model/controller assets | Clean | No controller/model changes in this checkout. |
| `simulation/scenes/LabForge.ttt` | Tracked, clean | No scene diff. Git blob: `24ac10c518413b81c1494dd046aba3f455f463d5`; working-file SHA256: `CE49363DA611AAB2F7C5DAB726977C216A140D1FB8630F5F8D522F973F8DFEE9`. |
| Untracked files | None | No files required copying. |

The unstaged diff totals 15 insertions and 78 deletions: 1/78 in `src/pick_and_place.py` and 14/0 in `tests/test_pick_and_place.py`. There is no JSON formatting churn in the observed working-tree diff; no evidence inventories were regenerated. Before inspection edits, the available diff and status snapshot were saved outside the repository at `%TEMP%\LabForge-closeout-backup-20261226\`.

## Package status and evidence

| Package | Status | Evidence | Blocker | Next gate | Historical claims |
|---|---|---|---|---|---|
| 0 — Requirements | **OPEN** | `docs/requirements.md` and the current requirements mirror in `AGENTS.md` leave tube properties, fixture geometry, pose reference, orientation tolerance, and acceptance inputs provisional or undefined. | Owner-supplied physical inputs and approved acceptance definitions. | Resolve required inputs before scoring task acceptance. | Old “complete baseline” language does not close unresolved owner inputs. |
| 1 — Configuration | **COMPLETE for provisional prototype** | Current config files are present and unchanged in this checkout. | Physical dimensions, asset licensing, and workcell selections remain provisional. | Owner review of physical inputs and asset rights. | “Complete” refers to prototype config, not a physically approved cell. |
| 2 — Preflight | **Limited prototype checks only; not acceptance-ready** | Historical `results/phase2_home_only_live_measured.log` reports 0.507 mm TCP position error and 0.017° orientation error in its specific scene. The latest startup log validates configured target reachability but lacks an exact simulator build identifier. | The measured home-only result does not validate dynamic hold in the current acceptance run. | Capture exact simulator build/API/endpoint/scene IDs and use the accepted scene. | Do not generalize a historical home-only result to current motion safety. |
| 3 — Motion and task safety | **BLOCKED; not passed** | The latest `results/home_ik_startup_joint_hold_20261226_1546.log` records 0.000455043398 rad drift vs 0.00001 rad allowed at step 1. Earlier retained logs also show UR5/Table collisions and source-approach branch rejection. | Dynamic startup hold and path gate remain unresolved. The observed drift does not alone prove the internal motor-mode cause. | Human GUI inspection and a separately approved supervised gate after diagnosis. | The 46-step kinematic probe does not establish dynamic hold. Earlier “collision-free scene resolved” and “root cause confirmed” claims are superseded. |
| 4 — Grasp | **BLOCKED; no live grasp pass** | `results/trial-ac05d95c60e64d8ea3cac466f32f1572.json` failed at HOME on UR5 link3/Table collision; the run did not reach GRASP. | G3 must pass before contact validation. | After G3, run one approved contact-based transfer and retain full evidence. | A phase marker or RG2 command is not live contact-grasp evidence. |
| 5 — Measurement/scoring | **BLOCKED; not scoreable** | Simulation-only geometric-centre/world-frame definition and under-5-mm target are documented. Current metadata marks the reference unapproved; current prototype tolerance is 15 mm. | Runtime acceptance metadata and threshold do not match the requested acceptance target. | Reconcile only through an approved implementation/configuration change; orientation remains unscored. | Do not convert old unscored records to success. |
| 6 — Repeatability | **BLOCKED; no live batch or score** | No retained 30-trial batch exists. Current records lack batch ID and ordered index; runner does not stop on every collision failure. | G3–G5 plus batch identity/order/reset/stop safeguards. | Verify safeguards, then obtain explicit human approval for one visible-operator batch. | Individual or historical trial JSON files do not establish 30 consecutive trials. |

## Portfolio gates G0–G6

| Gate | Status |
|---|---|
| G0 — Scope and assumptions | **DONE as documentation**; physical tube/rack inputs remain provisional. |
| G1 — Windows setup and offline checks | **DONE for the prototype only** when the documented suite and config validator pass. |
| G2 — Simulator/scene preflight | **NOT DONE for acceptance**; capture exact runtime identifiers. |
| G3 — Dynamic startup and empty-tool path | **NOT DONE**; latest startup hold failed. |
| G4 — Contact grasp/release | **NOT DONE**; no successful live grasp evidence. |
| G5 — Placement measurement/scoring | **NOT DONE**; current check/metadata are not the under-5-mm approved acceptance definition. |
| G6 — Repeatability | **NOT DONE**; no live batch, and current records do not prove ordered batch identity. |

## Findings that must not be conflated

1. The older Stage 0.1 report's 46-step probe exercised a kinematic path and collision queries. Its reported zero collisions and 0.042 mm TCP model error are not a physics-based hold result. The newer retained dynamic logs record joint drift and table collision, so Package 3 remains blocked.
2. `results/wp03_build_with_lua_20261226_005029.log` records a builder failure because the connected API module has no `addScript` attribute. This establishes that this attempted attachment path failed; it does not establish all possible ways of configuring the scene or prove the saved model's exact joint mode.
3. `results/path_check_20261226_124609.log` is newer than the collision run and fails earlier during scene enumeration with `getStringProperty: target does not exist`. That setup/API failure is distinct from the dynamic joint-drift collision in `124514`; neither is a pass.
4. The Stage 0.3 clearance diagnostic log `results/clearance_LabForge_1_20261225_213902.log` reports missing `sim.getObjectBoundingBox` and a later `NoneType` arithmetic error. It does not establish a successful 46-step dynamic clearance run.
5. Do not infer a verified motor setting solely from failed API-property calls or drift. The observed behavior is verified; its internal cause remains to be established with appropriate evidence.

## Known failing code paths

- The current runtime path starts simulation and calls `initialize_runtime_motion()`, which enters `hold_joints_until_stable()` and `step()`. The retained live path logs show that this path can exit with an UR5 visible-link/Table collision during startup joint hold, before the requested path can be validated.
- The attempted build-time Lua attachment path in retained `wp03_build_with_lua` evidence fails at `self.sim.addScript(...)` with `AttributeError`; it must not be represented as implemented or working.
- The newest retained path-check log fails during `enumerate_scene_aliases()` while reading an object name because a target handle no longer exists. This setup issue needs separate diagnosis from physics drift.

No configuration or scene adjustment is proposed by this closeout. Do not use the historical 100 N/Nm suggestion as an approved physical input.

## Smallest safe Step 1

Step 1 now has a read-only API-2 joint-control diagnostic, a fail-closed startup preflight, and a separate project-owned model path. The remaining gate is human inspection of `/UR5/Script` source and GUI joint configuration, followed by a separately approved startup-hold run with complete retained evidence. Do not run pick/place, alter physical configuration without approved inputs, rebuild or edit the saved scene, or advance to grasp/repeatability.

## Historical status documents

The older Stage 0 and Stage 0.1/0.2 audits, Stage 0.3 diagnostic result, Package 3 path-check report, WP03 status, and prior `PROGRESS.md` content remain in place as history. Their status conclusions are superseded by this ledger where they assert Package 3 passed, the collision blocker was resolved, or the root cause was proven. Failed logs and original documents are retained.
