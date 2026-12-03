# Round 2, rules and simulation: journal

Batch: cleanroom/SYNTHESIS.md §5.3 (six cross-cutting rules) and §5.4 "Simulation" (eleven items).

## Done
- Read the brief (cleanroom-round2.md, cleanroom-run.md §1-2), SYNTHESIS, simulation report and design, checks.
- History of every simulation item (git log -S/-G, commit messages, the April 2026 plan
  docs/simulator_backend_refactor.md read from history, R147 in docs/reviews, sampled-path.md §8.3).
- pyro read: analysis/simulation.py (one Simulator, if/elif solvers, **solver_args to solve_ivp),
  tools/sys2game.py (wall-clock dt, one step per frame, released key -> 0).
- jaxnet read: rk4 everywhere with explicit dt; trawl_game RealtimeSimulator(sim_dt=5e-4, frame_dt=0.1,
  mode="rate"); tests/headless.py drives live sessions with renderer=None, input=None, tf=.
- test_presets.py: the 3-D car energy test passes on "scipy" and "rk4"; scipy_max not needed.
- Six rules: evidence gathered (is_3d no-op on Meshcat; renderer= has 3 values under the Plotly
  ruling; *_gain verbs imported from the root by GRO501 numpy_state_space; racecar MPPI's X is the
  whole space, U clipped in both, so the exit rule is inert there; GaussianPolicy is the v0.3 block).

- Scripts run and saved with their outputs: test_constant_u, test_released_key, test_static_leaf,
  test_mppi_exit_rule, test_host_tick_seam.
- GRO501 numpy_state_space imports lqr_gain, place_gain, kalman_gain from the root (rule 6).

## Next
- Nothing: the report is returned in the result (report_markdown).

## Decisions taken during the run
- teaching and workbench checkouts are on a claude/ branch equal to origin/dev-alex (same commit); read in place.
