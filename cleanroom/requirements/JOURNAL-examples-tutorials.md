# Journal: requirements inventory, part examples-tutorials

## Done
- Worktree at /home/user/cleanroom-wt/req-examples (detached, rebased on the run branch).
- Tracer written (scratchpad `inv/tracer.py`): sys.monitoring CALL events on the script's own
  code objects, PY_START on the minilink callee to read the bound arguments; a `System.__new__`
  hook counts every System-family object built; coverage.py per script for line coverage.
- Batch of 14 scripts and 18 tutorials run (2 parallel jobs, 20-minute limit each): all 32
  ran to the end; the longest were `tutorials/showcase_minilink.ipynb` (361 s) and
  `examples/racecar_dynamic_mpc.py` (234 s) under tracing.
- `examples-tutorials.json` and `examples-tutorials.md` generated (scratchpad `inv/build.py`),
  committed and pushed: runs table, per-script call tables, string option values across the set,
  per-package coverage and public calls, plants and blocks built.

## Next
- Nothing: the inventory is complete.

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
- Explicit versus defaulted arguments: the bound arguments come from the callee frame at entry;
  the ones written at the call site are found by matching the call's AST node (positional args
  mapped to the parameters in order, keywords by name). Keywords that land in a `**kwargs`
  parameter are reported as that parameter's dict.
- A script's own subclass of a catalog plant (`NormalizedDrone` on `Drone2D`) is counted as a
  plant under its minilink base.
- The tracer and the builder stay in the scratchpad, not in the folder: the brief lists only the
  three files this agent writes. The method is described in the md.
