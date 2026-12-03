# Journal: round 3, stage A1 (cover the gaps)

Areas: `planning/spatial/`, `estimation/`, `interfaces/` (Gymnasium), `experimental/c_export/`.

## Done
- Worktree at /home/user/cleanroom-wt/r3-gaps-spatial on claude/cleanroom-run (b6ee49f87).
- Read the round-3, round-2 and round-1 plans and the two syntheses' parts on these areas.

- Lines measured with check-1's counter (code lines): spatial 999, estimation 206, interfaces 221,
  experimental 433 (c_export only; round 1's 1,704 predates the 2026-12-03 sort).
- usage.py / usage.txt: callers by tier (teaching read at origin/dev-alex, the newest; workbench dev-alex; jaxnet dev).
- History read: spatial (1b8a7b391 .. 497ebc10c), estimation (82f716e6b .. bafb61503), gym (e3e2eb949 .. 2e0069c7d), c_export (1647afeaf, aca71c7f2, cf1c0d4e6).
- Rulings read: geometry-module.md (A3), estimation-and-state-feedback.md, TODO Gym row, ROADMAP research lane.

## Next
- Prototypes: spatial fields (one probe field), observer, gym env on one class; c_export coverage test.

## Decisions taken during the run
- Teaching read at origin/dev-alex (e5dbe80, newer than local dev-alex and the checked-out branch); nothing switched.
