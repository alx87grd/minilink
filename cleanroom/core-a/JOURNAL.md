# Journal: core modelling and compile, reviewer A

## Done

- Worktree `/home/user/cleanroom-wt/core-a` on `claude/cleanroom-run`.
- Read PLAN.md, CONSTITUTION, RULES, requirements/context.md and the core sections of both
  inventories; the ten examples, four games, the GRO501 notebooks and the core cells of the
  GRO860 ones, the core tutorials.
- design.md written and pushed before opening the area's code.
- Prototype written (prototype/: system, diagram, compile, abstraction, blocks, run, backends;
  adopt.py is the harness bridge). run_requirements.py: pendulum_classical_control passes
  (12 quantities identical or within 4e-16).
- All five scripts pass (run_requirements.out, numbers.json): pendulum_classical_control,
  cartpole_dynamic_controller (course), pendulum_pid_autotuning, racecar_kinematic_mppi,
  ode_simulation (course). Bit-identical wherever the same scheme runs; the TF canonical form,
  the 1-ulp time grid and the prototype's own noise generator are the stated tolerances.

## Next

- Step 4: read the current code of core/, blocks/, dynamics/abstraction/; count lines both sides
  (cleanroom/core-a/count_lines.py); list every feature, option, backend and layer the
  prototype does not have, with what needs it.

## Decisions taken during the run

- Area scope read literally: everything under `minilink/core/` (the textbook objects, geometry,
  trajectory included), `minilink/blocks/`, `minilink/dynamics/abstraction/`.
- Read one catalog page (`Pendulum`) and grepped `minilink/control/` for port names before the
  design: they are consumers of the area's API, not its code.
- The prototype reaches today's catalog plants, control laws, planners, solvers and analysis tools
  through `prototype/adopt.py` (adopt a leaf; present a compiled prototype system as today's leaf).
  Adopted mechanical plants use the prototype's own forward dynamics from their H, C, g hooks.
- Read outside the area (allowed, consumers): simulation/simulator.py and its solvers, control/siso.py
  (PID), the MPC's predictive.py, planning/evaluator.py's run and cost rate.
- The scoring layer's running cost is prototyped as a block of the loop (`RunningCost`, an
  integrator of g wired from the plant's x and u), in run_requirements.py: it reproduces today's
  cost carried beside the state bit for bit. Not part of the core design; reported as evidence.
- Findings kept for the report: today's `linearize(eps=0.01)` runs forward mode under JAX, so
  the eps a course notebook passes has no effect; `PID @ plant` reads only y[0:k] of a wider y
  (today through an inserted Demux, in the prototype through a slice).
