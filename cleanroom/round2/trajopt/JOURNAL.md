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

## Next
- History and usage of items 1 to 9; tests on the prototype.

## Decisions taken during the run
- None yet.
