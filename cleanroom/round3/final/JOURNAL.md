# Stage F1, the consolidated proposal: journal

## Done
- Worktree `/home/user/cleanroom-wt/r3-final` on `claude/cleanroom-run` (detached at FETCH_HEAD).
- Read the brief (cleanroom-round3.md, cleanroom-round2.md §1–2, cleanroom-run.md §1–2), round 1's
  and round 2's syntheses, CONSTITUTION, RULES, BORROWED.md, and the ten round-3 reports (A1, A2,
  B1, B2, C1, C2, C3, D1, D2, E), given in the task.
- Recounted the integrated package per area, as written and after `ruff format --line-length 88`
  on a scratch copy (`integrated_lines.txt`).

- `totals_r3.py` → `totals_r3.txt` (pushed in 50fbb712e).
- Checked against jaxnet `dev`: `demos/minirig_analysis.ipynb` passes `compute_trajectory(...,
  port="delta")` and `port="altitude_target"`; round 2's "no caller" for `port=` is wrong.
  `tests/test_flying.py:93` calls `evaluator.rollout(x0, None, 0.0, 3e-3, params, n_steps=5)`.
- Checked the course lists on teaching `origin/dev-alex`: GRO501 holds 6 notebooks
  (C5.5 is `mpc/racecar_lqr_to_mpc`, linked as `racecar_toward_mpc`), GRO860 13. Stage D2's
  table labels `cartpole_lqr` GRO501 and `racecar_lqr_to_mpc` GRO860: both swapped.

## Next
- Return the report and the handoff (the orchestrator saves report.md).

## Decisions taken during the run
- Format factors: round-2 area estimates are scaled by the round-1 prototypes' own 88-column
  factors (stage E's table), as the upper end of each range; the as-written figure is the lower
  end. A RULES §5 pass (+5–10 %, stage E's estimate) applies on top of the upper end only.
- The four gap areas and the catalog replace round 2's "held constant" row with stage A1's and
  A2's points.
- The wiring layer is carried as a separate row (0 to +1,389): its rewrite is unmeasured.
- Overturns of round-2 picks taken as the recommendation: parameters 4(ii) to "refuse a
  whole-tree assignment after construction" (stage B2's third shape); the held command back in
  the loop's step state; the live step capped by the frame budget when drawing; `M` kept as the
  mass-matrix name; `port=` kept; `criterion=` and `last_debug` dropped; `Compiled.rollout`
  keeps today's positional order.
