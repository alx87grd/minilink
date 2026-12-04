# Stage D1 journal: the invariants and the numerics

Worktree: /home/user/cleanroom-wt/r3-stress-invariants (detached, on claude/cleanroom-run).

## Done
- Read the brief (round-3 plan, round-2 §1-2, run plan §1-2, both syntheses, BORROWED.md,
  the integrated core, C1-C3 handoffs).

- lib.py, blocked/sitecustomize.py, run_blocked.sh.
- test_invariants.py on four runs (today, integrated, each also JAX-blocked): today 19/19 and
  16/16; integrated 16/19 and 13/16. Integrated fails: 2d (cached compile stale after a params
  rebind: ValueError where a fresh compile gives -4), 3c (multi-rate not built; today matches
  the hand loop exactly), 4c' (Compiled.step on a continuous system returns (x, dc)).

## Next
- test_grad.py (every float leaf, catalog and blocks), test_batches.py (vmap, shared part,
  retraces), test_defects.py, JAX-blocked example sweep.

## Decisions taken during the run
