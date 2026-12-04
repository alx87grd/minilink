# Stage D2, speed and size: journal

## Done
- Worktree /home/user/cleanroom-wt/r3-stress-speed at 0f911b89d.
- walls.sh: the 31 examples and course notebooks that run on both sides, today against the
  integrated prototype, alternated (A B, B A, A B), one process at a time, through C3's
  run_case.py; started with 3 repetitions (walls.tsv).

- The first wall sweep (unpinned) was discarded: the bench development ran beside it and moved
  single cases by 2-4x (swing-up 53 s today against 12.6 s in C3). Restarted pinned to cores 0,1;
  development and profiling on cores 2,3.
- Measured (profile_hot.py, cores 2,3, one run a side): the swing-up's time is SLSQP's own QP
  routine (11-12 ms a call on both sides); today stops at 100 iterations, the prototype at 179:
  the slowdown is defect 1's fix, not a slower iteration.
- probe_boundary.py: the integrated JAX f call 205-317 us against today's 17-21 us; 90 % is
  canonical()'s eager jnp.asarray. Converting on the host gives 22-44 us, one trace over 8 mixed
  calls, f identical.
- wheel_size.sh: today 1,083,684 B; constructed trees 908,910 B (spine and planners) and
  826,849 B (also graphics).

- probe_player.py (first repetition clean; the second ran beside a profile): the player takes
  9.2 s today, 27.5 s integrated, 24.0 s integrated at 100 dpi; the GIF 15.9 / 32.0 / 29.1 s.
  Both sides draw 900x675 frames (150 dpi); drawing the 305 frames in full costs 21-23 s on
  both. Cause: the integrated player redraws every frame (a plain FuncAnimation); today's
  layered frames (round 2 graphics 5, kept; BORROWED.md 6.3, not built) draw the background once.
- walls.sh bug: `one` changes the global `case`, so in repetitions 1 and 3 the second side of an
  adapted case runs the original script (the integrated MPPI callers fail on control_cost=). The
  two adapted cases are rerun after the sweep with the function fixed (walls_adapted.tsv); the
  running script is not edited (bash reads it as it goes).

- Causes traced (profiles/, one run a side on cores 2,3, beside the wall sweep):
  - drone PPO: the judge's per-trial trajectories (problem.compare) compile one XLA rollout per
    trial, 380 compiles, 108 s; the jit key holds id(rate), a closure made fresh at every run.
  - pendulum_compare_planner: the integrated VI law (value_iteration.py:459, np.asarray in ctl)
    does not trace, so compare runs every law on NumPy: 1,020 Python-loop rollouts, 107 s
    against today's batched JAX 15 s (probe_compare_trace.py).
  - cartpole_lqr: lqr_trajectory's 102 derivatives each compile the loop afresh and pay an XLA
    compile (0.29 s each, 30 s) against today's 0.05 s each (4.7 s).
  - UR5 game, faster: today's live calibration compiles an unrolled step, 48 s of XLA compile;
    the prototype's scan 8 s.
  - games: today's live loop sleeps out each frame even with no renderer; the prototype sleeps
    only with a scene, so the headless walls are not comparable.
- Hot benches started on cores 2,3 (run_hot.sh), JAX then JAX absent.

- Wall sweep done: 31 cases x 3 repetitions, cores 0,1 (walls_raw.tsv as run). The two adapted
  cases were rerun with the fixed function on cores 2,3 (walls_adapted.tsv); walls.tsv is the raw
  sweep with those two cases taken from the rerun. The sweep's final copy did not happen; the TSV
  was copied by hand from the scratchpad.
- import_time.py, 9 fresh processes a side on cores 2,3: every public name 0.787 s today against
  0.755 s with the activation; a script's first line 0.675 / 0.758 s; JAX absent 0.812 / 0.779 s.
  Within noise. -X importtime: the replaced modules' own time is 0.016-0.020 s of 0.75-0.81 s.
- Profiles of numpy_linear_systems and transfer_function_analysis: today's linear verbs take
  their matrices through a JAX jacobian (28 calls, 1.2-5.3 s) and import scipy.signal (1.2 s);
  the prototype's linear class reads its matrices.
- JAX-absent walls started (19 cases, split over the two core pairs, 3 repetitions).

## Next
- Hot-path micro benchmarks (bench_hot.py): warm (median of N in one process) and cold (first
  call, median over fresh processes), NumPy and JAX, JAX absent.
- Import time; wheel size.
- Trace each slowdown to its cause (profiles).

## Decisions taken during the run
- The run fingerprints (npz, large) stay in the scratchpad; only walls.tsv is committed.
- The wall sweep runs while the micro benchmarks are written: some noise from development runs,
  cancelled in part by running the two sides back to back. The micro benchmarks themselves run
  after the sweep, alone.
