# Contributing to LabForge

## Branch naming

Create implementation branches using:

```text
wp/NN-slug
```

`NN` is the two-digit work-package number and `slug` is a short, lowercase, hyphen-separated description.

Examples:

```text
wp/03-motion-safety
wp/04-contact-grasp
```

## Commit naming

Prefix every commit with the work-package number:

```text
wpNN: <description>
```

Example:

```text
wp03: add guarded path-check coverage
```

## Definition of Done

Do not merge a work-package branch into `main` until the package's Done condition is met.

The Done condition is package-specific and must include:

- Required offline tests passing.
- Required documentation and configuration changes completed.
- Required live validation completed and retained as a log under `results/` whenever the package requires a live gate.
- Any live failure, unresolved blocker, or open question recorded in `PLAN.md`.
- No unrelated code or binary scene changes included.

Offline tests alone do not prove a live phase passed. A live log under `results/` is required for each live gate claimed as passed.

## Merging

Merge to `main` only after the complete Done condition is satisfied. Do not merge while a required live log, live gate, physical-input decision, or documented blocker is outstanding.
