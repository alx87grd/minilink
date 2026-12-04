# Stage D2, speed and size: journal

## Done
- Worktree /home/user/cleanroom-wt/r3-stress-speed at 0f911b89d.
- walls.sh: the 31 examples and course notebooks that run on both sides, today against the
  integrated prototype, alternated (A B, B A, A B), one process at a time, through C3's
  run_case.py; started with 3 repetitions (walls.tsv).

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
