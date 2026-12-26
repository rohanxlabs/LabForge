# LabForge next steps

> **Current status:** This is a CoppeliaSim simulation prototype, not validated medical/laboratory equipment or real-hardware control. The older execution plan below has been replaced by the evidence-based G0–G6 status in [README.md](README.md), [PROGRESS.md](PROGRESS.md), and [docs/BASELINE_CLOSEOUT_STAGE_0.4.md](docs/BASELINE_CLOSEOUT_STAGE_0.4.md). Historical logs remain in `results/`; do not overwrite or discard failures.

## Required order

1. **G0 — Scope and assumptions:** Keep all physical tube/rack/mass values labeled provisional. Do not infer physical performance from simulation.
2. **G1 — Windows setup:** Install Python dependencies from `requirements-dev.txt`; run the offline suite and `python -m src.validate_config`.
3. **G2 — Simulator/scene preflight:** Use licensed CoppeliaSim Edu 4.11 with ZeroMQ Remote API v2. Record the exact About-dialog build, endpoint (default `127.0.0.1:24020`), scene ID, code ID, and config ID. Back up the open scene before any command that reloads it.
4. **G3 — Dynamic startup/path safety:** Resolve the observed startup joint drift and unexpected UR5/Table collision through an approved human GUI inspection and a separately approved supervised run. Do not tune configuration to get a pass or switch the robot to kinematic mode. Stop on any drift/collision.
5. **G4 — Contact grasp/release:** Only after G3 passes, run the single operator-supervised procedure in [docs/PACKAGE_4_GRASP_TEST.md](docs/PACKAGE_4_GRASP_TEST.md). Preserve complete contact, pose, collision, and operator evidence. No successful live grasp is currently retained.
6. **G5 — Placement scoring:** Offline implementation now uses the simulation-only generated-cylinder geometric centre/object origin in world coordinates. One validated configuration value supplies the runtime check and approved translation tolerance; acceptance is strictly under 5 mm. Orientation is measured but unscored. This does not establish a live placement pass.
7. **G6 — Repeatability:** Offline records and aggregation now enforce one batch ID, ordered unique indices, consistent identifiers, verified reset, immutable trial files, and stop-on-safety-failure behavior. No live batch has run. It remains blocked until G3/G4 pass live review, one contact-based transfer passes live review, and the operator explicitly approves the exact supervised batch.

## Commands

Run only the offline checks unless the human operator has approved the exact live scene action:

```powershell
.\.venv\Scripts\python.exe -m src.validate_config
.\.venv\Scripts\python.exe -m pytest -q
```

Supervised live commands, in gate order:

```powershell
.\.venv\Scripts\python.exe -m src.pick_and_place --preflight
.\.venv\Scripts\python.exe -m src.pick_and_place --home-only
.\.venv\Scripts\python.exe -m src.pick_and_place --path-check
```

One transfer (not a batch), only after the motion gate is live-reviewed:

```powershell
$stamp = Get-Date -Format "yyyyMMdd_HHmmss_fff"
$log = "results\single_transfer_{0}.log" -f $stamp
if (Test-Path $log) { throw "Refusing to overwrite evidence: $log" }
.\.venv\Scripts\python.exe -u -m src.pick_and_place 2>&1 | Tee-Object -FilePath $log
$exitCode = $LASTEXITCODE
"EXIT_CODE=$exitCode LOG=$log"
```

Exact repeatability command for a future approved run only (not authorized now):

```powershell
.\.venv\Scripts\python.exe -m src.pick_and_place --trials 30
```

**Do not run the batch now.** G3/G4 and the prerequisite live contact transfer remain unpassed. Offline safeguards are not live evidence. Before the operator starts it, confirm the acceptance version and identifiers, approved simulation-only reference/tolerance, deterministic reset, scene backup, endpoint, and visible operator presence. Start once; do not retry or restart any trial to improve the score.

All commands that load `simulation/scenes/LabForge.ttt` replace the scene currently open in CoppeliaSim. Save a separate backup before running them. Use `--build-scene` only from a new empty scene and never edit `.ttt` binaries by hand.

## Models and evidence

The UR5 source path is `models\robots\non-mobile\UR5.ttm` under `COPPELIASIM_ROOT`; the RG2 local path is `simulation\models\grippers\RG2_LabForge.ttm`, copied from the installed library only when the user's license permits. Model and embedded-scene redistribution rights are unconfirmed, so source archives exclude `.ttm`/`.ttt` files. The project MIT license does not license CoppeliaSim assets.

Retain complete live logs/trial records under `results/`. This directory is ignored and not included in source archives. Cite a retained record for each live claim. Latest relevant evidence:

- Startup hold failure: `results/home_ik_startup_joint_hold_20261226_1546.log`
- HOME collision during full task: `results/package4_contact_grasp_live_20261226_152132_260.log` and `results/trial-ac05d95c60e64d8ea3cac466f32f1572.json`
- Historical limited home-only result: `results/phase2_home_only_live_measured.log`
- IK route failure after home validation: `results/home_ik_preflight_20261226_review2.log`

These are not interchangeable gates: an offline test, preflight, home-only result, kinematic probe, or separate RG2 controller check is not a live contact-grasp or repeatability pass.
