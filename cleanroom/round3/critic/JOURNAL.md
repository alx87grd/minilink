# Stage F2, the completeness critic: journal

## Done
- Worktree set up at f5138006a.
- Recounted: library 49,086 / wheel 48,653 / experimental 433; integrated 5,035 (graphics 1,082,
  core 1,413, simulation 347) and the 4,896 anchor sum: all as F1 states.
- Reran D1's shared-parameter copy on the prototype: 68 of 92 fail, as D1 states
  (shared_params_rerun.txt; the log itself is git-ignored).
- Read: ROADMAP §4.1-4.3, DESIGN Parameters, QUESTIONS (no-shim ruling), KNOWN_ISSUES, TODO K8/K9
  and the convergence [ask]; teaching origin/dev-alex and the new TODO on
  claude/intelligent-dijkstra-ypsvy8; pyro's GMC714 scripts; the GMC714 homework PDFs on the
  website; the GRO501 staff notebooks; jaxnet and workbench greps; D1, D2, E, C3 tables.

- bench_frozen_rollout.py: today's frozen form against the parametric form on a 1000-step JAX
  rollout, 7 alternated rounds of 5 warm calls, cores 2-3, one process: PID loop 1.19x, three-link
  arm 0.98x, UdeSRacecarDyn 1.24x (DESIGN states 13 %, 23 %, 42 %).

## Next
- Finish the few remaining checks (history of rulings), then write the revised proposal and the
  findings list, and return them.

## Decisions taken during the run
- The frozen form: F1's reason ("2 us on a call that costs tens") is refuted by the rollout bench;
  the revised pick is (b), keep, until its own line count is known.
- Parameters 4(ii): (c) is unbuilt and contradicts DESIGN's documented read-back idiom and jaxnet's
  tests/test_params.py; the revised pick is (b), the descriptors, with (c) kept as the option.
- `expose_state`: removed with its callers in one sweep, no warning period (the no-shim ruling).
