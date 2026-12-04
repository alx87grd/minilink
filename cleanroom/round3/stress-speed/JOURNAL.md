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
