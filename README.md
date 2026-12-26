# LabForge

LabForge is a terminal-controlled, single test-tube pick-and-place **simulation** for CoppeliaSim Edu. It is not validated medical or laboratory equipment, is not a real-hardware controller, and is not suitable for use with people, samples, or a physical robot.

## Truthful current status

The current prototype is **not acceptance-validated**. The latest retained live startup run failed at the dynamic joint-hold gate: maximum drift was `0.000455043398 rad` against an allowed `0.00001 rad` at startup step 1. Earlier retained live evidence also includes an UR5/Table collision during HOME. No full contact-based transfer or 30-trial batch has passed. Offline tests and configuration validation do not establish simulator physics or live motion. See [the evidence closeout](docs/BASELINE_CLOSEOUT_STAGE_0.4.md).

| Gate | Scope | Status |
|---|---|---|
| G0 | Simulation-only scope, assumptions, and safety boundary | **DONE** — physical workcell inputs remain provisional; no hardware claim |
| G1 | Windows setup and offline configuration/test checks | **DONE for the prototype only** |
| G2 | Exact simulator/API/scene preflight | **NOT DONE** — prior limited preflights are historical; the latest live record has no simulator build identifier |
| G3 | Dynamic startup hold and empty-tool path safety | **NOT DONE** — latest startup hold failed; see retained evidence below |
| G4 | Bilateral contact grasp, held transfer, and release | **NOT DONE** — no successful live grasp evidence |
| G5 | Approved simulation-only placement measurement and scoring | **OFFLINE IMPLEMENTED; LIVE BLOCKED** — generated-cylinder world-centre reference, approved simulation-only metadata, strict under-5-mm threshold, and measured orientation are recorded; no live transfer has passed review |
| G6 | One ordered 30-trial repeatability batch | **OFFLINE INFRASTRUCTURE IMPLEMENTED; NOT RUN** — batch IDs, indices, reset verification, identity consistency, immutable records, and safety-stop handling are enforced; no live batch exists |

These are release/readiness gates, not claims that a task completed. Do not start motion or a repeatability batch while G3–G5 are blocked.

## Windows setup

Baseline: **CoppeliaSim Edu 4.11**, **ZeroMQ Remote API v2** (`coppeliasim-python` 4.11 client generation), default endpoint `127.0.0.1:24020`. The exact patch/build must be read from the running simulator's About dialog and retained with each live run; the latest startup failure record does not capture it.

Use a licensed local CoppeliaSim installation. The tested project environment used Python 3.14.0:

```powershell
py -3.14 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -r requirements-dev.txt
if (-not (Test-Path .env)) { Copy-Item .env.example .env }
```

Set `COPPELIASIM_ROOT` in `.env` if the installation is not at `C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu`. `COPPELIASIM_HOST` and `COPPELIASIM_PORT` optionally override the default endpoint. If `.env` already exists, preserve it rather than overwriting it. Then run offline checks:

```powershell
.\.venv\Scripts\python.exe -m src.validate_config
.\.venv\Scripts\python.exe -m pytest -q
```

## Models, provenance, and archive limits

- The UR5 is loaded from the local installation path `models\robots\non-mobile\UR5.ttm`, rooted at `COPPELIASIM_ROOT`.
- The prototype RG2 path is `simulation\models\grippers\RG2_LabForge.ttm`; its audited matching library source is `models\components\grippers\RG2.ttm`.
- These are CoppeliaSim library-derived assets. Their redistribution rights have **not** been confirmed. The project MIT license covers LabForge code/docs only, not those assets. Do not redistribute the UR5/RG2 binaries or scenes that embed them.
- Git source archives exclude `.ttm`/`.ttt` binaries and raw diagnostic exports. To run from an archive, use a properly licensed local installation, obtain/copy the RG2 model locally to the configured path if permitted, then build a local scene. If you cannot supply a permitted local RG2 asset, the scene cannot be built; do not substitute a different model silently.

`simulation/scenes/LabForge.ttt` is a generated/local scene and is omitted from source archives until its embedded third-party assets are cleared for redistribution. Build only from a new, empty, stopped scene:

```powershell
.\.venv\Scripts\python.exe -m src.pick_and_place --build-scene
```

Never edit a `.ttt` file by hand. Before any command that loads or saves the configured scene, save/backup any open scene you need: `--preflight`, `--home-only`, `--path-check`, the default task, and `--trials` load the saved LabForge scene and replace the scene currently open in CoppeliaSim. The existing ignored `results/LabForge_local_backup.ttt` is a local backup, not part of the archive.

## Configuration contract

All length/position/diameter/mass/jaw-position values use SI units. The YAML files are prototype inputs, not measured physical specifications.

| File | Main fields and units |
|---|---|
| `config/project.yaml` | Scene name/path; local install root; Remote API host and port |
| `config/workspace.yaml` | World origin/up axis; table, robot base, source/destination, and home/pick/place XYZ positions in m |
| `config/test_tube.yaml` | Generated cylinder length and outside diameter in m; assumed mass in kg; vertical orientation and provisional grasp region |
| `config/task.yaml` | Approach/grasp heights, Cartesian spacing, clearances, and the shared placement threshold in m; explicit simulation acceptance/reference approval; IK branch limit in rad; timing in s; joint speed in rad/s; jaw positions in m; tool yaw in degrees; RG2 signal name |
| `config/robot_config.yaml` | Ordered joint paths; scene-snapshot joint limits in rad; speed in rad/s and acceleration in rad/s² |
| `config/models.yaml` | Local UR5/RG2 model paths and the `COPPELIASIM_ROOT` installation convention |

The simulation-only measurement reference is the generated cylinder's geometric centre/object origin in the world frame. The builder places the cylinder origin at source Z plus half its configured length; expected destination centre is destination fixture XYZ plus half that length. `config/task.yaml` uses one YAML value for the runtime placement check and approved translation tolerance: **strictly under 5 mm** (exactly 5 mm fails). The final orientation error is recorded but not scored. This acceptance definition describes only the generated simulation cylinder, not a physical tube. A trial remains unscored unless the reference and tolerance approval fields are true in configuration metadata.

Each new trial record stores code/config/scene/simulator identifiers, expected/final world-frame poses, translation and orientation errors, collisions, and reset verification. Repeatability records additionally store one generated batch ID and ordered trial index. The aggregator requires exactly indices 1–30 in timestamp order, 30 finalized records with only success/failed outcomes, at least 27 successes, verified reset for every record, consistent identifiers, and zero collision or safety-stop trials. It filters by batch ID so historical standalone records are not silently mixed. These checks are offline implementation behavior, not evidence that a live run or batch passed. Reset consistency uses 1 µm and 0.001° software comparison bounds; these are not physical acceptance tolerances. The strict placement comparison uses a `1e-12 m` floating-point guard so a numerically rounded boundary value is not accepted.

## Supervised simulator commands

Start CoppeliaSim Edu 4.11 with the ZeroMQ Remote API v2 server enabled. Keep the scene visible and the operator at the Stop control. Do not run these commands unattended.

```powershell
# No-motion scene/API/configuration preflight (still reloads the saved scene).
.\.venv\Scripts\python.exe -m src.pick_and_place --preflight

# Starts simulation and moves to home; motion gate.
.\.venv\Scripts\python.exe -m src.pick_and_place --home-only

# Starts simulation and runs the empty-tool source approach/retreat; motion gate.
.\.venv\Scripts\python.exe -m src.pick_and_place --path-check
```

One full transfer, **only after G3 is live-reviewed and the human operator explicitly approves the exact scene/motion**:

```powershell
$stamp = Get-Date -Format "yyyyMMdd_HHmmss_fff"
$log = "results\single_transfer_{0}.log" -f $stamp
if (Test-Path $log) { throw "Refusing to overwrite evidence: $log" }
.\.venv\Scripts\python.exe -u -m src.pick_and_place 2>&1 | Tee-Object -FilePath $log
$exitCode = $LASTEXITCODE
"EXIT_CODE=$exitCode LOG=$log"
```

Stop on joint drift, unexpected collision, failed contact query, loss of bilateral contact, tube slip/drop, or any mismatch between the GUI and log. Preserve the complete failed log and trial record; do not retry an index to improve a result.

The repeatability command is for a future, explicitly approved run only. **Do not run it now:** G3 and G4 have no live pass, and Package 5 repeatability requires one full contact-based transfer to pass live review first. Before the operator starts it, verify the clean acceptance version and identifiers, the approved simulation reference/tolerance, deterministic reset, saved-scene backup, correct endpoint, and visible operator presence. Start the batch once; preserve all outcomes and never replace, retry, or restart an index to improve the score. A safety stop leaves a partial, failing batch.

```powershell
$stamp = Get-Date -Format "yyyyMMdd_HHmmss_fff"
$log = "results\repeatability_30_{0}.log" -f $stamp
if (Test-Path $log) { throw "Refusing to overwrite evidence: $log" }
.\.venv\Scripts\python.exe -u -m src.pick_and_place --trials 30 2>&1 | Tee-Object -FilePath $log
$exitCode = $LASTEXITCODE
"EXIT_CODE=$exitCode LOG=$log"
```

### RG2 manual integration check

`src/rg2_functional_test.py` is an integration check, not an offline pytest test. It requires the local `simulation/scenes/rg2_functional_test.ttt` audit scene, which is not included in source archives. Invoke it manually only when that scene and a permitted local RG2 asset are available, with the simulator visible and operator-supervised:

```powershell
.\.venv\Scripts\python.exe -m src.rg2_functional_test
```

It writes its inventory to `docs/grippers/inventories/rg2_functional_test.json`; preserve an existing report before a new invocation. Python must use only the configured RG2 open/close signal. The embedded RG2 Lua script remains the sole writer of the actuated joints.

## Acceptance gates and evidence

| Gate | Required evidence | Current result |
|---|---|---|
| G0 — Scope and assumptions | README/requirements distinguish simulation from real equipment; provisional inputs are labeled | Documented; no physical validation |
| G1 — Setup/configuration | Windows dependency setup, `python -m src.validate_config`, complete offline pytest suite | Offline checks can pass for prototype configuration |
| G2 — Simulator/scene preflight | Exact CoppeliaSim build, API v2 endpoint, scene hash, object/joint/frame checks in a retained log | **Not done for acceptance** — limited historical checks are in [phase2_preflight_live.log](results/phase2_preflight_live.log) and [phase4_updated_scene_preflight.log](results/phase4_updated_scene_preflight.log); the latest live record lacks the simulator version |
| G3 — Dynamic startup and empty-tool path | Live joint-hold measurements and complete path-check log with zero unexpected collisions | **Blocked** — `results/home_ik_startup_joint_hold_20261226_1546.log` records 0.000455043398 rad drift vs 0.00001 rad allowed; earlier failures are retained in `results/path_check_20261226_124514.log` and related logs |
| G4 — Contact grasp/release | Full live log and operator observations showing bilateral contact, dynamic/respondable tube, held-pose limits, contact-loss release, and stable destination | **Not passed** — `results/trial-ac05d95c60e64d8ea3cac466f32f1572.json` failed at HOME on UR5/Table collision; it did not reach grasp |
| G5 — Placement scoring | Approved simulation-only reference/tolerance metadata; expected/final world-frame centre, translation error, orientation measurement, and collision evidence | **Offline implementation ready; live gate blocked** — threshold/metadata agree, but no prerequisite live transfer has passed review |
| G6 — Repeatability | Exactly 30 finalized records in one ordered batch; indices 1–30, at least 27 scored successes, zero collision/safety-stop trials, verified resets, consistent identifiers, no mixed/retried/substituted/missing/duplicate/running/unscored records | **Not run** — offline safeguards are implemented; no human-operated live batch exists |

Live logs and trial JSON under `results/` are local evidence and are ignored by Git; the source archive does not contain them. Do not cite a live-success claim without naming its retained log/record and scope. The historical 0.507 mm home-only measurement is limited to its saved scene and run: [phase2_home_only_live_measured.log](results/phase2_home_only_live_measured.log). It is not evidence that the present dynamic startup or path gate passed. No 30-trial acceptance result exists.

## Tests

Default pytest discovery is restricted to `tests/`; the manual RG2 integration check and root-level historical scripts are not collected:

```powershell
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m src.validate_config
```

Offline tests use a fake simulator. They verify code paths only, not physics, dynamic joint holding, collisions, contact grasping, or acceptance performance.
