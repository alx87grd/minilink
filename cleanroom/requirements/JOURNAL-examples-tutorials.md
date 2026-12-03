# Journal: requirements inventory, part examples-tutorials

## Done
- Worktree at /home/user/cleanroom-wt/req-examples (detached, rebased on the run branch).
- Tracer written (scratchpad `inv/tracer.py`): sys.monitoring CALL events on the script's own
  code objects, PY_START on the minilink callee to read the bound arguments; a `System.__new__`
  hook counts every System-family object built; coverage.py per script for line coverage.
- Batch of 14 scripts and 18 tutorials started (2 parallel jobs, 20-minute timeout each).

## Next
- When the batch ends: generate `examples-tutorials.json` and `examples-tutorials.md` from the
  per-run JSON and coverage files, commit, push.

## Decisions taken during the run
- Own worktree path `/home/user/cleanroom-wt/req-examples` instead of `requirements`: the other
  inventory agent was already using `/home/user/cleanroom-wt/requirements` (a git index.lock
  collided at start); a shared worktree would mix the two agents' commits. Only my three files are
  ever `git add`ed.
- Games run with `RealtimeSimulator.tf` forced to 2.0 s (a class property that the tracer
  installs; the script's own call and arguments are recorded unchanged, `tf=None`), SDL dummy
  video driver, and Meshcat `open`/`wait` as no-ops (the shim `tests/demo_checks/headless`
  uses). `webbrowser.open` is a recorder, so no browser tab opens.
- Notebooks run in-process, cell by cell, in one namespace (no kernel): `%`/`!` lines become
  `pass`; `display` is IPython's; figures are closed after each cell. A cell error stops the
  notebook and is recorded.
- Wall times are measured under tracing (coverage.py plus the call recorder), not bare runs.
