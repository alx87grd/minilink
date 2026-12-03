# Round-2 synthesis: journal

## Done
- Worktree set up at /home/user/cleanroom-wt/r2-synthesis on claude/cleanroom-run.
- Read the brief (cleanroom-round2.md), round 1's plan §1-§2, SYNTHESIS.md, both checks.
- Read the seven batch reports (given in the task, not on the branch).
- Pyro (dev-alex, read only): checked by grep the pyro facts the batch verdicts rest on
  (GeneralizedMechanicalSystem in rigidbody.py; JointPID used by the GMC714 pendulum demo;
  the DP loop engine; dyna_plot = True; sys2game's u[j] = 0.0 on release; show/show3;
  set_initial_trajectory_guest fed by an RRT path; cf.INF with its TODO; maxiter = 100;
  dynamic_plot; Animator is_3d; PID shape refusal; linearize in deviations).
- Checked the one disagreement between batches: the array twins. Ruling R3 of 2026-10-15
  is recorded (b9454cbde), so control's reading holds over rules-sim's.
- totals_r2.py: the revised line totals, every delta named with its source.

## Next
- Return the report (the orchestrator saves it).

## Decisions taken during the run
- Core middle range rebuilt on reviewer B's blocks and math objects for both ends, since
  round 1's decision 11 already picked B's middle and round 2 confirms it.
- The finite-horizon law: the hard cut refuses a finite horizon (a few lines); the law sits
  at the middle.
- The loop engine counted at the hard cut, because a GRO860 course notebook's exercise uses it.
- Tabular learning and SAC are shown as conditional additions, not in the middle's range.
