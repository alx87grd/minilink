# Journal: round 3, stage A1 (cover the gaps)

Areas: `planning/spatial/`, `estimation/`, `interfaces/` (Gymnasium), `experimental/c_export/`.

## Done
- Worktree at /home/user/cleanroom-wt/r3-gaps-spatial on claude/cleanroom-run (b6ee49f87).
- Read the round-3, round-2 and round-1 plans and the two syntheses' parts on these areas.

- Lines measured with check-1's counter (code lines): spatial 999, estimation 206, interfaces 221,
  experimental 433 (c_export only; round 1's 1,704 predates the 2026-12-03 sort).
- usage.py / usage.txt: callers by tier (teaching read at origin/dev-alex, the newest; workbench dev-alex; jaxnet dev).
- History read: spatial (1b8a7b391 .. 497ebc10c), estimation (82f716e6b .. bafb61503), gym (e3e2eb949 .. 2e0069c7d), c_export (1647afeaf, aca71c7f2, cf1c0d4e6).
- Rulings read: geometry-module.md (A3), estimation-and-state-feedback.md, TODO Gym row, ROADMAP research lane.

- Spatial prototype (prototype/spatial.py, 110 code lines as written, 154 at line length 88)
  and test_spatial.py: values, JAX grad, tree keys, shared plant numbers, one MPPI and one SLSQP
  solve: all byte-identical with today (test_spatial.out / .json).

- Estimation prototype (135 code lines at 88 columns; 31 more for the discrete filter's slot) and
  test_estimation.py: cartpole_lqg loop and its 200-trial LQG Monte Carlo, GRO501 C5.1 gains and
  print, the drift case, the duality: all byte-identical. The discrete filter of the GRO860
  notes: gain = the notes' recursion (8e-17), block = hand (0.0), jit, closes a sampled loop in
  minilink (1.4e-13 against the hand loop).

- Gym prototype (one class 151 code lines at 88 columns) and test_gym.py: the three GRO860
  notebooks' calls, failure/horizon branches, SB3Controller: byte-identical. Today's two paths
  are one environment. The view written on the RL environment's pure step (Sys2GymOnRollout)
  is byte-identical on four problems, the cost-bound failure included. check_env fails on the
  notebook's drone env (Gaussian start outside the state box), today and prototype alike.
- c_export coverage (test_c_export.py): P, PID, PI, LQR gain, Kalman observer export and match
  (float32); tanh (MLP, NeuralPolicy) and lu (mechanical plants) refused; dynamic laws export f only.
- check_track_edges.py: the track plot and the corridor overlay compute the same edges (identical).

- Report and handoff returned to the orchestrator (report.md is saved by it).

## Next
- Nothing: stage A1's gaps agent is done.

## Decisions taken during the run
- Teaching read at origin/dev-alex (e5dbe80, newer than local dev-alex and the checked-out branch); nothing switched.
- The course lists hold 19 distinct notebook links today (the plan says 20); usage.py counts those 19.
- Plotting of the spatial area was not prototyped: its shape depends on graphics' pick (the
  figure description and Plotly ruling); its lines are estimates.
- The Gym prototype's main class keeps today's compiled step; the face on the RL environment is
  the shape recommended, tested beside it.
- The discrete Kalman filter is written only to check the slot; it is not proposed surface.
