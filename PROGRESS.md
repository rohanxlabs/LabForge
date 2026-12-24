# LabForge — Progress

## Current gate

## Completed WPs

| WP | Title | Commit | Live-verified? |
|----|-------|--------|----------------|
| WP1 | Motion diagnostics | a7c0036 | No |
| WP4 | Reconcile home target | pending | No |

## Blocked on human

- Run `--home-only --verbose-motion` and `--path-check --verbose-motion`, paste both logs.

## Open questions

- **532 mm diagnosis: inconclusive — none of (a), (b), (c), or (d) is proven by these pasted logs.** The pasted `--home-only --verbose-motion` log never reaches `move_to()` or `settle()`; it fails in startup joint holding with `/UR5/joint/link/joint/link/link3_visible` versus `/Table`: `[runtime-diagnostic] stage FAIL: startup joint hold; category=Python/runtime failure; error=RuntimeError: UR5 link/table collision between /UR5/joint/link/joint/link/link3_visible and /Table: [23, 85]`. The pasted `--path-check --verbose-motion` log also fails at startup for the identical link/table collision: `[runtime-failure] stage=startup joint hold; category=Python/runtime failure; simulation_state=17; error=RuntimeError: UR5 link/table collision between /UR5/joint/link/joint/link/link3_visible and /Table: [23, 85]`. There is no `q_seed`, `q_goal`, predicted-TCP, measured-joint, tracking-error, or final `PASS`/`FAIL` line from any `move_to()`/`settle()` call, and neither log contains the stated 532.0 mm TCP error. Therefore the evidence cannot distinguish IK branch selection, joint tracking, Arm-model drift, or a wrong/unreachable target.

  The observed startup failure is in [src/pick_and_place.py](/E:/Projects/LabForge/src/pick_and_place.py), `Cell.check_collisions()` and `Cell._query_and_record_collision()`: `hold_joints_until_stable()` calls `self.step()`, and `step()` invokes `check_collisions()` before the startup hold can complete. The 532 mm home target bug cannot be located from these logs; the relevant diagnostic functions would be `Cell.move_to()` and `Cell.settle()`, but neither ran in the pasted output. The requested complete log for a run that actually reaches `move_to("home", ...)` is required before selecting WP3's diagnosis or proposing a fix.

## Next WP

WP3 — Fix the 532.0 mm home error
