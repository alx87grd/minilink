# Round 2, the other planners: journal

Batch: cleanroom/SYNTHESIS.md §5.4 "The other planners", items 1 to 7 (value-iteration
engines, finite-horizon law, approximation.py, search, RL, MPC block, LQR planner's knobs).

## Done
- Worktree set up; brief read (cleanroom-round2.md, cleanroom-run.md §1–2, SYNTHESIS §5.4 and §6,
  planners report, check-2's planners sections).
- pyro dev-alex read: planning/dynamicprogramming.py, discretizer.py, randomtree.py,
  control/reinforcementlearning.py, examples using DP/RRT.

- Item 1 (engines): history read (e5119721e 2026-06-24 "three interchangeable backends", loop = pyro's
  reference; 1e7fe1850 split method=/backend=, breaking the grid_world comment); grid_world cells 21/27/32;
  ROADMAP "deliberate ladder"; vi_engines.py timed (results below); vi_cartpole.py on 4-D.
- Item 2 (finite horizon): history read (S63 / planning#1 2026-09-23; plans-as-policies PP-D2, PP-D5,
  PP-D14, PP-D17 on 2026-11-06; dp-notes algo dp_exact); finite_horizon.py run: the prototype ignores
  the horizon, a 30-line extension reproduces today's stages to 4.5e-13.
- Item 3 (approximation.py): built 2026-09-15 for cost_to_go_function_approximation.ipynb, whose only
  user the maintainer deleted 2026-09-16 (1102c4d45) and replaced the same day with a notebook writing
  its own classes (c0a70fd65).

## Next
- Items 4 to 7: history, usage, pyro; the 4-D proto run (results/cartpole-proto-mid.txt).

## Decisions taken during the run
