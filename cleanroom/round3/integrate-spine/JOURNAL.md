# Stage C1, the integrated prototype's spine: journal

## Done
- Worktree /home/user/cleanroom-wt/r3-integrate-spine on claude/cleanroom-run (base c21b30bc8).
- Read the round-3 plan, round 2 §1-§2, the run plan §1-§2, both syntheses (core, simulation,
  judge parts), the core A, core B, simulation and trajopt prototypes, the shared-part test.
- Teaching read from origin/dev-alex (e5dbe80, the style pass), exported to the scratchpad:
  the local checkout is one commit behind.

- Harness: run_case.py (one script or notebook unchanged, headless, seeded, fingerprinted;
  `--integrated` activates the prototype and traps any use of today's compile), sweep.sh (two
  at a time), compare_runs.py (numbers left in the namespace and printed numbers, rtol 1e-6
  of max|today| plus 1e-9; clock lines filtered).
- Baselines on dev-alex: 34 cases (15 examples, 19 course notebooks); 31 ok, 3 fail on both
  sides for the environment (stable_baselines3 and torch not installed; one exercise stub).
- The integrated package: core (system, diagram over today's wiring, compile, sampled,
  linear), simulation (simulator, live session), judge, activation. 2,017 code lines
  (check-1's counter, lines.txt).
- Sweep on the integrated prototype: 26 of the 31 run, numbers identical or within
  tolerance except where a pick moves them on purpose (eps rule, live physics step, the
  x port gone from the printed model); 5 fail on C2 surfaces (BORROWED.md §5).
- test_spine.py: seven checks of the round-2 amendments, all pass (multi-rate refused, a gap).
- measure_live.py: the live cart-pole against RK4 at 1e-5 s.
- BORROWED.md written.

## Next
- Report and handoff.

## Decisions taken during the run
- Approach: an activation module that aliases today's spine modules (minilink.core.system,
  diagram, compile, discrete, simulation, the judge) to the integrated package through a
  meta-path finder, so today's catalog plants, laws and blocks (borrowed) are built on the
  integrated base classes and scripts run unchanged.
- The math objects (costs, sets, fields, distributions, geometry) and their parameter
  descriptors (minilink.core.params) are borrowed: round 2 keeps them (decision 11, B's middle);
  the integrated System's own `params` is a plain attribute (round 2 pick 4a(a)).
- The wiring layer (wiring, operators, closed_loop, assembly, roles, topology) is borrowed:
  round 1's diagram prototypes lack the surface round 2 restores; the integrated diagram
  replaces its evaluation only (BORROWED.md §4).
- Borrowed modules call today's verbs; where a pick changes them, a patch replaces one function
  (activate.PATCHES), never the module.
- The eps pick (b) is applied by turning the eps default of the borrowed analysis and design
  verbs to None: an omitted eps is the exact derivative, a given one finite differences.
- Trajectories (npz) are kept out of git (59 MB); sweep.sh regenerates them.
