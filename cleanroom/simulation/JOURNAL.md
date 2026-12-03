# Simulation clean-room journal

## Done

- Worktree `/home/user/cleanroom-wt/simulation` on `claude/cleanroom-run` (6d95c6ed at start).
- Read PLAN.md, README.md, requirements/context.md, the simulation parts of both
  inventories (calls, option values, per-module coverage), CONSTITUTION, RULES, the DESIGN
  sections on simulation (contract only), the four game scripts, the GRO501 template
  `dynamics/ode_simulation` (the mechanism the simulator writes out), the core facades that
  call into the area (`core/facades/simulation.py`, `core/facades/animation.py::game`), and
  the evaluator API the simulator stands on (`core/compile/evaluators/base.py`, `diagram.py`).
  The area's own code (`minilink/simulation/`) is not opened yet: only its file list and line
  counts.

- design.md written and pushed before the area's code was opened.

## Next

- Prototype: prototype/simulator.py, prototype/realtime.py, run_requirements.py on the four scripts of design.md §7. Then open minilink/simulation/ (step 4).

## Decisions taken during the run

- The seam: the continuous verb `compute_trajectory` and the sampled loop's run live in
  `core/facades/simulation.py` (core's area). This review designs what sits under them:
  the `Simulator` engine, its solvers, grid, input and record rules, the static and host
  clock runners, and the realtime band. The facades are read as the interface the area
  serves, and changes to them are named as consequences, not designed here.
