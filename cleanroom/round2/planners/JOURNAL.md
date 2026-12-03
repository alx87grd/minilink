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

- Item 1 measured: results/vi-engines.txt (2-D: prototype solve = JAX solve), results/cartpole.txt
  (4-D: prototype build 361 s and 2.75 GB at 424k nodes, extrapolates to ~35 min and ~14 GB at teaching's
  2.5M nodes; JAX 9 s and 6.4 GB), results/min-time.txt (teaching's 201x201x101 grid).
- Item 4: history (rrt-search.md 2026-06-23; pyro ugv project's Dubins + RRT* Jan 2026; k-d tree
  2026-06-24, benchmark removed 2026-11-07); rrt_nearest.py: k-d tree slower on rrt_star_live's problem.
- Item 5: history (41124ece8 PPO/SAC 2026-09-10; 311c762b2 tabular/REINFORCE/AC for the ladder notebook
  2026-09-15; ladder notebooks deleted by the maintainer 2026-09-16, 1102c4d45); dp-notes chapters;
  website "PPO / SAC"; TODO's pending tabular demo ask.
- Item 6: MPC history (94188cc07 2026-10-28), PP-D7 dual rate; helpers' users counted.
- Item 7: LQRPlanner born 2026-09-17 with every knob (b2e7fa9e3), mirroring control's lqr; x_bar the
  planner's params number since 3a91fcc7c.

- Min-time grid measured: results/min-time.txt (JAX solve 6.4 s, prototype 11.0 s; builds 113 s and 83 s).
- Report returned to the orchestrator in the result (not written as a file).

## Next
- Nothing: the batch is complete.

## Decisions taken during the run
- Workbench and teaching checkouts sit on branch claude/inspiring-mayer-ks1ito whose HEAD equals
  origin/dev-alex (checked with merge-base); read in place, no branch switched.
- RRT* "path shortens" (round 1's path_cost) belongs to §5.1 decision 9, outside this batch: noted only.
- The prototype's 4-D build at teaching's full grid was not run (extrapolated from two grids) to keep the
  shared machine's memory safe.
