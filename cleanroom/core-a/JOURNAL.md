# Journal: core modelling and compile, reviewer A

## Done

- Worktree `/home/user/cleanroom-wt/core-a` on `claude/cleanroom-run`.
- Read PLAN.md, CONSTITUTION, RULES, requirements/context.md and the core sections of both
  inventories; the ten examples, four games, the GRO501 notebooks and the core cells of the
  GRO860 ones, the core tutorials.
- design.md written and pushed before opening the area's code.

## Next

- Build the prototype (prototype/) on four scripts: pendulum_classical_control,
  cartpole_dynamic_controller (course), pendulum_pid_autotuning, racecar_kinematic_mppi.

## Decisions taken during the run

- Area scope read literally: everything under `minilink/core/` (the textbook objects, geometry,
  trajectory included), `minilink/blocks/`, `minilink/dynamics/abstraction/`.
- Read one catalog page (`Pendulum`) and grepped `minilink/control/` for port names before the
  design: they are consumers of the area's API, not its code.
