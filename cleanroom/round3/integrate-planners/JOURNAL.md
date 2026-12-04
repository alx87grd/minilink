# Stage C2, the planners, trajectory optimization and control on the spine: journal

## Done
- Worktree /home/user/cleanroom-wt/r3-integrate-planners on claude/cleanroom-run (base 673d307f0).
- Read the round-3 plan, C1's journal, BORROWED.md and activate.py; both syntheses' planner,
  trajopt and control rows; the round-1 prototypes' imports and surfaces.
- Harness copied from integrate-spine (run_case.py, compare_runs.py, sweep.sh, cases.txt), with
  today's baselines (C1's runs/today, npz included, not committed) and C1's integrated runs as
  runs/spine. dev-alex has not moved since C1 (no diff in minilink/, examples/, tests/; teaching
  origin/dev-alex still e5dbe80).

- The two known failures fixed:
  - MPC overlays: `integrated/planning/mpc_viz.py`, the planners prototype's overlay function on the
    one compile (a tick's plan is the memory's state a period later; a sampling planner's fan is
    rebuilt from the tick's solve inputs read through `input_of`); aliased over today's `mpc/viz`.
    racecar_dynamic_mpc runs: 16 numbers identical, 3 within, traj_plant.u differs (state identical).
  - The search extender's edge on the keyword `rollout` (a patch of one method).
  - The integrated judge lacked the open-loop case (a source with no input): added, with defect 2's
    pick (a) (the solution's step capped by the automatic step). pendulum_compare_planner runs:
    TrajOpt's simulated J 41.22 -> 42.18 (round 1 predicted 42.20 for 0.05-0.002 s), RRT 51.88 -> 52;
    wall 168 s against 35 s (single runs; to profile).

## Next
- (resumed 00:44, second attempt) The first attempt's value iteration, LQR planner, RRT, MPPI and
  optimizer files were saved uncommitted; VI was wired (NAMES swap in activate.py) and the 8 DP cases
  ran. Their differences are defect 6's intended edge fixes (min-time residual on the feasible set
  0.4728 -> 0.0006; J* edge cells), printed J values identical.
- Wire LQR planner, RRT, MPPI (done 00:55) and run their cases (cases_planners.txt; the two MPPI
  callers adapted: control_cost= -> alpha=, pick (a) of defect 8).
- Then: trajectory optimization (planner with the compiled face, round 2 trajopt 1), the optimizer;
  control; full sweep; BORROWED.md; report.

## Decisions taken during the run
- MPC block: today's `predictive.py` stays borrowed. Round 2 confirmed its architecture (planners 6);
  the round-1 prototype's block is the same three blocks but drops the JAX-traceable guard that
  pendulum_mpc_autotuning (2026-12-03) needs. Only its overlays are replaced.
