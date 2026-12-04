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

- test_grad.py: 62 systems, 832 float leaves, 0 failures on both sides; rollout grad PASS.
- test_batches.py: vmap PASS both; shared spring PASS both; split under vmap/grad silently read
  at one path on the prototype (today refuses); retraces: prototype 4 in f (params leaf types
  not canonicalized), 16 in rollout (4 compiles) vs today 3 (+ two list-x refusals) and 2.
- time_boundary.py: prototype JAX f call ~200 us vs today 14-20 us (eager jnp.asarray at the
  boundary, ~70 us each).
- test_defects.py: today fails the 6 ruled-out checks; prototype passes 5.1.1/3/5/7/8, fails
  5.1.11 (pick (b) not built), last_debug (not built), discretize(loop) compiled 0.716 off,
  RRT on a non-box U (AttributeError).
- Round 2's scripts with the prototype activated (round2_on_integrated/): 15 exit 0, 12 exit 1
  (mostly API removed by pick or round-1 names); compile_forms shows the retraces too.
- Today's shared-parameter tests (92): 68 fail on the prototype; classified in the report.

## Next
- JAX-blocked sweep of the 34 examples and course notebooks, both sides (sweep_blocked.sh).
- Final reruns of test_invariants and test_defects (1a lqr, 1d, compiled discretize); report.

## Decisions taken during the run
