# Journal: the requirements inventory, part "courses"

## Done

- Worktree `/home/user/cleanroom-wt/requirements` on `claude/cleanroom-run` (8cc4ddad).
- Read PLAN.md, CONSTITUTION, the two course lists (teaching at 3b7442e, `origin/dev-alex`).

## Next

- Write the tracer (`courses_trace/trace_notebook.py`) and the static reader; run the 17
  runnable notebooks traced, then plain for wall time; static pass on the three SB3 notebooks.
- Write courses.json / courses.md, then context.md.

## Decisions taken during the run

- python-control (`control`, imported by `numpy_state_space` and
  `siso_transfer_function_analysis`, listed in teaching's requirements.txt) is not installed
  here. Installed with `pip --no-deps --target` into the scratchpad and added to `PYTHONPATH`
  for those runs only, so the shared environment is unchanged and both notebooks run.
- The tracer and its helper scripts live in `cleanroom/requirements/courses_trace/` (my own
  subfolder) so the inventory can be re-run.
