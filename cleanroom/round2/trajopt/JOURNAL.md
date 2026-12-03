# Journal: round 2, the planning problem and trajectory optimization

Batch: SYNTHESIS §5.4 "The planning problem and trajectory optimization", items 1 to 9,
at every point of round 1's spectrum (hard cut, middle, light trim). Round-1 area: trajopt.

## Done
- Worktree set up at /home/user/cleanroom-wt/r2-trajopt; briefs read (cleanroom-round2.md,
  cleanroom-run.md §1-2, SYNTHESIS, trajopt report/design/journal/prototype, check-1 §7, check-2).
- pyro read: planning/trajectoryoptimisation.py (one transcription, trapezoidal collocation,
  SLSQP, maxiter 100 by default, `dynamic_plot`, `set_initial_trajectory_guest`), plan.py,
  DP's `cf.INF` charge on leaving the sets ("TODO add option to customize this").
- Class notes: robotics notes `src/vehicle/planif_dyn.tex` define single shooting, direct
  transcription, direct collocation (Hermite-Simpson) and multiple shooting (m segments);
  dp-notes `trajectoire.tex` names "tir et collocation" (to be written).

- Rulings recovered from history: R141 (StepPlanningProblem a sibling class for natively discrete
  problems), R143 (criterion moved onto the problem), R148 and R149 (the planner compiled to a pure
  face; planner.params with "method" and "seed"; solve(params=, guess=)), R170 (one tree per planner),
  R172 and the maintainer's amendment of 2026-10-29 (penalize_failure and failure_cost, two keywords),
  R177 (X0 the start constraint, independent of the evaluation start), one-params-model rulings
  of 2026-11-05 (ruling 5: PlanningSolution.params; ruling 6: complete trees; rule 6: a tool snapshots).
- test_multiple_shooting.py: multiple shooting as one overridden method on the prototype; J 19.557344
  vs today 19.557328 (8.3e-7 relative), both success; ~30 code lines.
- test_failure_switch.py: the merged failure keyword moves a judge's mean J 16.68 -> 27.93 on a case
  shaped like teaching's boat_parking_ppo.py (failure_cost alone).
- Line counts with check-1's counter (step_problems 334, step_model 296, environment 254,
  compiled face 244, multiple shooting 110, trajopt live plot 48, program evaluators 430).

- Found after round 1: examples/pendulum_mpc_autotuning.py (added 2026-12-03, fb463e126) is a hard
  requirement with transcription="single_shooting", method="adam", n_iterations; the website's
  minilink page names "direct collocation & shooting" and material.html links the rollout-gradient
  notebook.
- Report written and returned in the result.

## Next
- None: the batch is done.

## Decisions taken during the run
- teaching and workbench are checked out on claude/* branches that contain dev-alex with no extra
  commits; read in place, no branch switched.
- The failure-keyword case is shown on a small pendulum, not by running boat_parking_ppo (PPO
  training, minutes); the script's lines were read.
