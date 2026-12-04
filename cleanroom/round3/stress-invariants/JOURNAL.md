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

- JAX-blocked sweep (blocked_finder: JAX absent; the brief's sys.modules["jax"] = None form trips
  SciPy's array-API helpers, runs_blocked_none/ keeps that first attempt): 19 ok on both sides,
  the same 19; the 15 others ask for JAX (12) or miss stable_baselines3/torch/an exercise (3).
  compare_blocked.py: integrated JAX-absent numbers all identical or within 4e-11 of its JAX
  runs; today's live off-road car differs (rel 3.4, the machine-calibrated step).
- Final runs: invariants today 20/20, integrated 16/20 (1d, 2d, 3c, 4c'); defects today 7/13
  (fails the 6 ruled-out), integrated 8/13 (5.1.11, core 3d compiled, last_debug, RRT non-box U,
  finite-horizon cost_to_go(t) reads stage 0; the law itself is right, probe_finite_horizon_law.py).
- time_retrace.py: prototype recompiles on each new Kp number type, 220-320 ms; today 0.

- NumPy copies (numpy_copies/, sweep_numpy.*.log, compare_runs_numpy.txt): 5 of 7 run on both;
  mpc_autotuning fails on both (today: adam refuses a constrained program; prototype: native
  descent imports jax); racecar_lqr_to_mpc fails at MPPI today, times out (1,500 s) on the
  prototype.
- Report returned to the orchestrator (the harness saves it as report.md).

## Next
- Nothing: stage done.

## Decisions taken during the run
- JAX blocked two ways: the brief's sys.modules["jax"] = None (blocked/, used for the invariant
  tests) and an import-path blocker (blocked_finder/, used for the sweeps), because SciPy's
  array-API helpers fail on the None entry.
- A check whose ruled-out pick is today is due to fail on today; the tables mark each.
- Round 2's scripts that stop on a name the pick removes were not adapted; their properties
  are tested directly.
