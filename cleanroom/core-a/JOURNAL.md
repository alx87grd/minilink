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

## Next

- Next scripts in run_requirements.py: cartpole_dynamic_controller (course),
  pendulum_pid_autotuning, racecar_kinematic_mppi, ode_simulation (course, bonus).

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
