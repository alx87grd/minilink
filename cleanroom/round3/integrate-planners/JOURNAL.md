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

- (second attempt, 00:44 on) LQR planner, RRT, MPPI wired; trajopt.py written (three transcriptions,
  the face, defect 1's maxiter 500) and wired; the judge's program on the integrated optimizer;
  control: PI/PD/PID (laws.py), one TrajectoryFeedback and lqr_finite_horizon/lqr_trajectory with the
  interval-mean Riccati (feedback.py). Spine fixes: outputs["x"] of an expose_state page reads the
  state's signal; the compile reads a nested box's input, state and outputs by path.
- Full sweep on cases_all.txt started 00:53 (the two MPPI callers adapted).
- test_c2.py written (the amendments, today vs integrated); to run after the sweep.

- Final sweep 01:2x (cases_all.txt): 31 of 31 run on the integrated prototype, as on dev-alex; the 3
  environment failures (sb3, torch, an exercise stub) fail on both sides. comparison.txt/.tsv.
- Each moved number traced to its cause (report): defect 1 (swing-up), 2 (open-loop score), 6 (VI
  edges), 7 (Riccati hold), 8 (MPPI stream), 9 (RRT record); SLSQP's sensitivity (racecar MPC);
  Adam's ε placement (MPC tuning); the r port gone from the one TrajectoryFeedback (cartpole_lqr).
- Spine fixes in C2: one evaluation a tick (MPC solved 3x a tick), upstream-only evaluation for an
  input, a record and each RK4 stage, nested boxes by path, outputs["x"] for old pages, the judge's
  constraint rows. VI's JAX engine ran in float32 (2.3 off the table): fixed (1.3e-7).
- test_c2.py both sides (test_c2_compare.txt), riccati_hold.py, swingup_record.py, first_solve.py,
  sensitivity.py, adam_eps.py, mpc_tuning_program.py, shooting_numpy_today.py, count_solves.py.
- BORROWED.md shrunk and rewritten for C2; lines.txt.

## Next
- Report and handoff (returned to the orchestrator, not written as a file).

## Decisions taken during the run
- MPC block: today's `predictive.py` stays borrowed. Round 2 confirmed its architecture (planners 6);
  the round-1 prototype's block is the same three blocks but drops the JAX-traceable guard that
  pendulum_mpc_autotuning (2026-12-03) needs. Only its overlays are replaced.
- Value iteration's default tol is today's 0.1 (the first attempt's choice, kept: the courses'
  printed J* are identical).
- MPPI: pick (a) of defect 8 (alpha=, control_cost= refused). Both callers (racecar_kinematic_mppi,
  GRO501 racecar_toward_mpc) run as adapted copies under adapted/; the originals fail by design.
- Trajopt default guess: today's default_initial_trajectory (borrowed): round 1's straight line is
  not a round-2 pick, and keeping today's isolates the other changes.
- The PID family keeps today's derivative-on-measurement (no kick in the reference form) and its
  solver hint (the automatic step reads the fastest pole); e_int_min/e_int_max and y_filt0 dropped
  (round 2's recommendation, control 11).
- Control's analysis verbs stay today's (C1 put their derivatives on the one compile); the round-1
  one-channel prototype is not swapped in: unchanged scripts reach them through facades whose
  keywords the prototype lacks (minimal=, renderer=, plots), a larger port than this stage.
- The integrated Adam keeps round 1's Algorithm-1 form (m̂ / (√v̂ + ε)); today's efficient form
  (η_k m / (√v + ε)) reproduces today's MPC tuning bit for bit (adam_eps.py). The maintainer's call.
- The trajopt equality rows follow today's order (defects state by state, then x_0): the order is
  arbitrary and matching it isolates the other changes.
- The drawing of a sampled MPC loop re-solves at each frame (the held command is not in the loop's
  state): recorded for C3, not fixed (a graphics-path question).

