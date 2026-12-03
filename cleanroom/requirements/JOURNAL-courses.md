# Journal: the requirements inventory, part "courses"

## Done

- Worktree `/home/user/cleanroom-wt/requirements` on `claude/cleanroom-run` (8cc4ddad).
- Read PLAN.md, CONSTITUTION, the two course lists (teaching at 3b7442e, `origin/dev-alex`).

- Tracer, static reader and builder written (`courses_trace/`); traced run started
  (`run_all.sh`, outputs in the scratchpad `traced/`); 8 of 17 traced runs finished, all to
  the end. Static records of all 20 written (scratchpad `static/`).
- Read ROADMAP §1, §4, §5.4–5.7, TODO §4–§6; workbench imports tabulated.

## Next

- Wait for the traced runs; then the plain runs (`run_all.sh OUT --plain`) for wall time.
- `build_courses.py traced plain static` → courses.json / courses.md; copy the per-notebook
  trace JSONs into `courses_trace/raw/`.
- Write context.md (syllabus from the notebooks' markdown and the traces; teaching rest;
  workbench; direction).

## Decisions taken during the run

- python-control (`control`, imported by `numpy_state_space` and
  `siso_transfer_function_analysis`, listed in teaching's requirements.txt) is not installed
  here. Installed with `pip --no-deps --target` into the scratchpad and added to `PYTHONPATH`
  for those runs only, so the shared environment is unchanged and both notebooks run.
- The tracer and its helper scripts live in `cleanroom/requirements/courses_trace/` (my own
  subfolder) so the inventory can be re-run.
