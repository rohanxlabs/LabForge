# LabForge — Progress

**For complete baseline status, see:**
- **[docs/BASELINE_AUDIT_STAGE_0.1.md](docs/BASELINE_AUDIT_STAGE_0.1.md)** — Stage 0.1 evidence verification and root-cause correction (CURRENT)
- [docs/BASELINE_AUDIT.md](docs/BASELINE_AUDIT.md) — Stage 0 comprehensive audit (superseded for collision analysis)

## Current gate

Package 3 (Motion and task safety) — blocked on startup collision (root cause unconfirmed)

## Completed WPs

| WP | Title | Commit | Live-verified? |
|----|-------|--------|----------------|
| WP0.1 | Stage 0.1 evidence verification | docs/BASELINE_AUDIT_STAGE_0.1.md | Verification complete |
| WP0 | Stage 0 baseline audit | docs/BASELINE_AUDIT.md | Audit complete |
| WP1 | Motion diagnostics | a7c0036 | No |
| WP4 | Reconcile home target | 7a22050 | Yes (Phase 2 historical test with phase1-validation.ttt) |

## Investigation findings

**532 mm TCP error claim — RETRACTED.** Investigation (.agents/investigation-532mm-home-error.md) conclusively shows the 532 mm error never occurred in any log file. All path-check failures occur during startup collision checking between `/UR5/joint/link/joint/link/link3_visible` (handle 23) and `/Table` (handle 85), before `move_to()` or `settle()` executes. No diagnostic functions ran; no TCP error was measured.

**Root cause — UNCONFIRMED (Stage 0.1 correction).** Investigation reports propose physics-settling hypothesis: collision occurs at step 3 of startup after steps 1-2 pass collision checks, suggesting CoppeliaSim dynamics integration causes transient link motion. Stage 0.1 verification found NO evidence of "manual scene editing" (Git shows deterministic builder operation). The scene file `simulation/scenes/LabForge.ttt` currently does NOT EXIST in repository; multiple WP5 scene variants exist from investigation attempts. Exact cause—whether insufficient clearance, physics transients, collision margins, or model parameters—remains UNCONFIRMED. See [docs/BASELINE_AUDIT_STAGE_0.1.md](docs/BASELINE_AUDIT_STAGE_0.1.md) Section 1 for complete analysis.

**Whitelist check:** The collision at handles [23, 85] is NOT whitelisted. The `ur5_base_table_mount` whitelist permits only link1_visible (base mounting contact), not link3_visible, which should never touch the table.

## Current WP

**WP5 — Scene collision investigation and root-cause analysis** (Investigation complete; root cause UNCONFIRMED)

Branch: `wp/05-rebuild-scene-collision-free`

Investigation complete; Stage 0 and 0.1 baseline audits complete. Multiple scene rebuilds at Z=0.785 attempted during WP5; collision persists. Default scene file `simulation/scenes/LabForge.ttt` does not exist in repository (multiple WP5 variants remain). Root cause unconfirmed: physics-settling hypothesis is plausible but not definitively established. Stage 0.1 recommends analyzing existing scene variants, implementing dynamic clearance measurement, and confirming root cause before attempting another rebuild. See [docs/BASELINE_AUDIT_STAGE_0.1.md](docs/BASELINE_AUDIT_STAGE_0.1.md) Section 12 for revised Stage 1 entry criteria.

## Blocked on investigation

- **Root cause confirmation required** before scene rebuild attempt
- Options: (A) Analyze existing WP5 scene variants, (B) Implement dynamic clearance measurement, (C) Review CoppeliaSim physics settings, (D) Consider alternative approaches
- Multiple rebuilds at Z=0.785 already attempted and failed during WP5
- Stage 0.1 recommends NOT proceeding to Stage 1 until root cause is confirmed

## Stage 1 Recommendation (REVISED)

See [docs/BASELINE_AUDIT_STAGE_0.1.md](docs/BASELINE_AUDIT_STAGE_0.1.md) Section 12 for revised recommendation. Summary: DO NOT rebuild scene yet. First confirm root cause through dynamic clearance measurement or scene analysis. Original Stage 0 recommendation (simple rebuild at Z=0.785) is insufficient because that approach was already attempted multiple times in WP5 and collision persists.
