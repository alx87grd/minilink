# Planners clean room: journal

## Done
- Worktree set up, PLAN.md read; requirements of the area gathered (inventories, context.md,
  the examples and the course notebooks of DP, LQR, RRT, MPC/MPPI, RL); CONSTITUTION, RULES,
  DESIGN §6 (neighbour contracts) read.
- design.md written and pushed before opening the area's code.

## Next
- Prototype in cleanroom/planners/prototype/: value iteration (grid, planner, lookup policy,
  policy evaluation), LQR planner, RRT (kinodynamic), MPPI + MPC block, PPO.
- run_requirements.py on: pendulum_value_iteration.py, pendulum_compare_planner.py,
  racecar_kinematic_mppi.py, drone_learns_to_fly.py (plus the double-integrator notebooks'
  DP cells).

## Decisions taken during the run
- The area: planning/dynamic_programming/ (value iteration, LQRPlanner, lookup policy),
  planning/search/, planning/trajectory_optimization/path_integral.py,
  planning/trajectory_optimization/mpc/, minilink/learning/. planning/environment.py
  (RolloutEnvironment) is a neighbour's file both MPPI and RL step through: questioned, not
  owned.
- DESIGN.md §6 was read for the neighbours' contracts (problem, solution, planner base,
  compiled face) before the design; it also describes this area's current shape, so the
  design names where it agrees with it and why.
