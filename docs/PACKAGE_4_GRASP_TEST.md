# Package 4 — Contact-Grasp Gate

**Status: BLOCKED pending one supervised live run and retained evidence.** Offline tests verify code behavior only; they do not establish simulator contact or a successful grasp. The human operator performs the live run. Do not start a 30-trial batch.

## Gate scope

The one-run gate checks that:

1. The embedded RG2 controller responds to the configured open/close signal.
2. The tube is dynamic and respondable, has no parent, and obtains simultaneous simulator-reported contact with the configured left and right finger shapes.
3. During LIFT, DESTINATION_APPROACH, and LOWER, both contacts persist and tube-to-TCP drift remains within 3 mm and 5 degrees.
4. On RELEASE, finger contacts are absent and the tube remains stable at the configured destination for three consecutive samples.

This is not placement acceptance, repeatability, cycle-time, hardware, or physical-tube validation. No 30-trial testing is part of Package 4.

## Audited RG2 interface and contact geometry

The checked-in [RG2_LabForge.ttm](../simulation/models/grippers/RG2_LabForge.ttm) is byte-identical to the inspected CoppeliaSim Edu 4.11 library model (SHA-256 `aa20eb867afeb81c376bdfab7ef39fa07f771b905fe9a36b206a60d42a1f92b4`). The read-only model snapshot and embedded script (source SHA-256 `0337c01980de94f1afb14b5f2c7a6957808bbe035d44ed2673af9775acbbc8de`) are recorded in [rg2_current_scene_inspection_20261223.json](grippers/inventories/rg2_current_scene_inspection_20261223.json).

The active Lua script:

- Reads integer scene property `signal.RG2_open`; nonzero means open and zero/missing means close.
- Commands `/RG2/rightJoint/rightLink/rightJoint/rightLink/openCloseJoint` at the model's existing 0.05 m/s setting and 20 N simulated force cap.
- Runs the existing custom `centerJoint` callback.

Python writes only the configured `signal.RG2_open` property through the existing `jaw_open_signal` mapping. The Lua child script remains the sole writer of the RG2 actuated joints. The embedded script also contains a commented example of attachment-based grasping; it is inactive and must remain unused. No tube parenting, reparenting, attachment, or pose teleport is permitted.

The configured contact shapes are `/RG2/leftJoint/leftLink/leftJoint/leftLink/leftLink1_visible` and `/RG2/rightJoint/rightLink/rightJoint/rightLink/rightLink1_visible`. In the inspected model, these visible meshes are collidable but originally non-respondable; the build configures them as respondable contact shapes. The hidden `leftTouch` and `rightTouch` proxies are non-collidable, so they are not accepted as physical contact evidence. At runtime, the gate verifies both visible shapes are collidable/respondable and reads the contact-pair report from the dynamic tube, requiring its pair list to contain each exact finger handle.

## Simulation assumptions (not physical measurements)

- The configured tube is a provisional upright cylinder: 100 mm long, 16 mm outside diameter, and 10 g configured mass. Its actual physical mass, cap, material, and allowed grasp region are unknown. Do not tune mass, friction, jaw force, grasp offset, or drift thresholds for a passing result.
- The source and destination fixtures and tube are simulation assumptions. Release requires the tube centre to be strictly under the same configured 5 mm destination translation tolerance and stable for three consecutive samples. This is not a measurement of a physical tube or evidence of hardware placement performance.
- The RG2's 20 N value is a simulator motor-force cap, not a measured tube contact force or hardware specification.
- Preserve the measured run outcome, including failure, warnings, poses, and contacts. Do not replace failed evidence.

## Operator prerequisites and visible checklist

Before starting:

- [ ] Confirm CoppeliaSim Edu 4.11, the intended saved LabForge scene, and ZeroMQ Remote API on the configured endpoint (default port 24020).
- [ ] Ensure simulation is stopped, the operator can see the full CoppeliaSim window throughout, and the Stop Simulation control is immediately available.
- [ ] Confirm the tube is upright on the source fixture and the workspace is clear. Do not adjust the tube mass, friction, motor force, grasp offset, or gate limits.
- [ ] Review the current Package 3 startup/collision blocker in [BASELINE_CLOSEOUT_STAGE_0.4.md](BASELINE_CLOSEOUT_STAGE_0.4.md). Do not proceed if startup joint drift, an unexpected collision, or any unsafe scene state is observed.
- [ ] Create a fresh log path under `results/`. Do not overwrite or discard earlier logs.

During the single run, watch:

- [ ] HOME and approach motions; stop on unintended collision, joint drift, or unexpected motion.
- [ ] GRASP: fingers close on the tube; no jump, snap, parent/attachment shortcut, or one-sided contact.
- [ ] LIFT, DESTINATION_APPROACH, LOWER: tube follows the gripper without slipping, falling, or visibly rotating; stop on any alarm or loss of contact.
- [ ] RELEASE: fingers open, tube separates from both fingers, and remains upright/stationary on the destination.

Stop the simulation immediately if an unexpected collision, startup drift, loss of bilateral contact, tube drop/slip, object teleport/attachment, API/contact-query failure, or behavior inconsistent with the log appears. Preserve the full log and report the last stage, visible state, and stop state. Do not retry as part of this run.

## Exact one-run command (PowerShell, repository root)

Run this once only; it intentionally omits `--trials`:

```powershell
New-Item -ItemType Directory -Force results | Out-Null
$stamp = Get-Date -Format "yyyyMMdd_HHmmss_fff"
$log = "results\package4_contact_grasp_live_{0}.log" -f $stamp
if (Test-Path $log) { throw "Refusing to overwrite existing evidence: $log" }
python -u -m src.pick_and_place 2>&1 | Tee-Object -FilePath $log
$exitCode = $LASTEXITCODE
"EXIT_CODE=$exitCode LOG=$log"
```

The command runs the normal single pick-and-place task. It does not run physics or start CoppeliaSim from this assistant; the operator starts the single supervised live run with the scene visible.

## Evidence to retain and send for assessment

Provide the complete, unedited `results\package4_contact_grasp_live_<timestamp>.log` and operator observations. Capture:

- Scene path, endpoint, resolved required object paths, validated startup/configuration output, run exit code, and final simulator state.
- Every `[task:...]` stage and any collision, warning, traceback, or stop message.
- `[contact-evidence]` and `[contact-evidence-detail]` JSON records: tube dynamic/respondable flags, parent handle, both finger-surface readiness and left/right contact booleans, world tube pose, TCP-relative tube pose, step, and task state.
- During LIFT, DESTINATION_APPROACH, and LOWER: all logged `translation_drift_mm` and `rotation_drift_degrees` values. Required limits are the existing 3 mm and 5 degrees.
- During RELEASE: all `[release-sample]` records and `[release-evidence] PASS`, including destination position error, contact loss, stable-sample count, and released pose drift.
- Operator's visual notes: whether both fingers visibly contacted the tube, whether it followed the gripper through each required phase, whether release separated it, whether it was stable on the destination, and the exact point/reason the operator stopped (if stopped early).

Expected code log markers include `[task:grasp]`, `[rg2-signal]` (signal name, value, action, jaw position, and target), `[contact-evidence]`, `[contact-evidence-detail]`, `[release-sample]`, and `[release-evidence]`. If a contact or drift gate fails, retain its `verification_error` and latest reported pose. A phase marker or a close signal alone is not contact or grasp evidence.

## Assessment rule

Package 4 remains **not validated** until the complete log and operator observations are supplied and assessed. Offline tests cannot establish live contact. A failure is retained as a measured result; it is not a pass and does not authorize tuning prohibited values. No Package 5 or 30-trial work is authorized by this gate.
