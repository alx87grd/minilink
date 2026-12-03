# Journal: the requirements inventory, part "courses"

## Done

- Worktree `/home/user/cleanroom-wt/requirements` on `claude/cleanroom-run` (8cc4ddad).
- Read PLAN.md, CONSTITUTION, the two course lists (teaching at 3b7442e, `origin/dev-alex`).

- Tracer, static reader and builder written (`courses_trace/`); traced run started
  (`run_all.sh`, outputs in the scratchpad `traced/`); 8 of 17 traced runs finished, all to
  the end. Static records of all 20 written (scratchpad `static/`).
- Read ROADMAP §1, §4, §5.4–5.7, TODO §4–§6; workbench imports tabulated.

- First traced run: 13 of 17 finished, all to the end (no errors). Stopped it to fix the
  construction count (an object built inside another object's `__init__` was not counted);
  the full traced run restarted into the scratchpad `traced2/` with the fix.
- context.md first draft committed (sections 1-4).

- `traced2` done: 16 notebooks ran to the end; `gymnasium_interface` ran with a stand-in
  `stable_baselines3` and keep-going (its SB3 cells 8-17 fail, the native cells run).
- courses.json / courses.md built from `traced2` (plain wall times pending); coverage split
  into function-body lines and import-time lines.

- Plain runs done (all 17 to the end; gymnasium_interface with its SB3 cells failed as
  designed); courses.json / courses.md rebuilt with plain wall times and the per-package table.

## Next

- Done. courses.json, courses.md, context.md and `courses_trace/` (tools, notebook list,
  executed line numbers) are complete and pushed. To regenerate: `run_all.sh OUT`,
  `run_all.sh OUT --plain`, `static_calls.py` per notebook, then
  `build_courses.py TRACED PLAIN STATIC` from the worktree root (EXTRA_SITE pointing at a
  python-control install for the two GRO501 notebooks that import it).

## Decisions taken during the run

- python-control (`control`, imported by `numpy_state_space` and
  `siso_transfer_function_analysis`, listed in teaching's requirements.txt) is not installed
  here. Installed with `pip --no-deps --target` into the scratchpad and added to `PYTHONPATH`
  for those runs only, so the shared environment is unchanged and both notebooks run.
- The tracer and its helper scripts live in `cleanroom/requirements/courses_trace/` (my own
  subfolder) so the inventory can be re-run.
- The first traced run's results are not used; `traced2` (the fixed tracer) is the record.
- python-control's own calls are not minilink calls and are not traced; only calls whose callee
  file is under `minilink/` are.
- `gymnasium_interface` imports `stable_baselines3` in its first cell, so it cannot start here.
  Run with a stand-in module (its classes raise when built) and every cell run, so the
  Gymnasium part and the native RL part (cells 18-21) are traced; the SB3 cells are recorded
  as failed. Its SB3 calls (`PPO`, `SB3Controller`) are in its static record.
- Coverage is reported twice: function-body lines (what runs when the library is used) and all
  lines (import-time definitions included), so "a notebook executes a module" means one of
  its functions ran.
