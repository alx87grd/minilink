# Check 2 (adversarial check of planners, control, graphics): journal

## Done
- Worktree set up at /home/user/cleanroom-wt/check-2.

## Next
- players rerun (reruns/players.txt): player today 3.0-3.5x faster than the prototype (claimed 2.8-2.9x), GIF 1.55-1.63x.
- Hard-cut import breaks found: course cartpole_lqr imports lqr_gain_schedule in its first code cell; course ode_simulation imports ground_line (no prototype helper).
- Next: report returned in report_markdown; then done.

## Decisions taken during the run
- One line counter for all three areas: check-1's count.py copied unchanged ("code" = token lines minus docstring lines); the "strip" column agrees with it on every set here.
- Reruns of control and graphics ran from scratch copies of their folders, so their committed results stay untouched; compared as JSON with times dropped.
- MPPI judged on eight seeds a side (0-7), not four, because the claim rests on a seed spread.
- The Riccati check holds A, B at the left sample on a 100x finer grid for the converged reference, with two interpolants of the plan, to see whether the reference depends on how the plan is filled in between samples.
- A regex search misses multi-line calls, so an AST search of calls and keywords (call_keywords.py) backs every keyword claim.
- count.py (copied from check-1) and count_defs.py written; every area's line claims recounted (reruns/lines-*.txt).
- search_drops.py (adapted from check-1) run: search_drops.txt.
- Planners rerun done (reruns/planners.txt): every number of the seven cases reproduced exactly; pi equal on all feasible nodes (checked from the npz).
- Findings so far (planners): grid_world (course) teaches the three-engine ladder in prose and exercise 2 (backend="loop" keyword wrong today); double_integrator_minimum_time.py (teaching) also uses backend="jax"; showcase cell 22 is the finite-horizon VI caller (swing_up horizon=6.0); racecar_toward_mpc (course) comments control_cost=1.0 as "no extra term"; mppi_bicycle names it ALPHA; teaching mpc_autotuning.py traces and tunes the MPC; RL features=/log_std_init= in 3 teaching scripts; tutorial advanced/04 prose names method="sac"; ROADMAP §4.3 GMC714 week 7 names RRTPlanner; prototype MPPI clearance seed 3 (0.054) is below today's 4-seed range.
- Findings so far (control): sys.poles() in numpy_state_space is python-control's (no break); z-domain claims of ROADMAP §3 vs §4.2 confirmed; ROADMAP §5.4 ruling 10 develops the path-tracking laws.
- Findings so far (graphics): ground_line (course ode_simulation) missing from the prototype's helpers; camera= also in tutorial core_01; sys.render in core_01; plot_input_output_map in two tutorials.
- MPPI seeds 1-7 done (reruns/mppi-seeds.txt): seeds 1-3 equal the report's table; prototype clearance below today's 8-seed minimum (0.083) on seeds 3 (0.054) and 4 (0.028); mean clearance 0.146 vs 0.178; all 16 laps clean.
- Policy evaluation cap (planners decision 3) confirmed from the npz: J_pi max 21.34 over cap 20 on 6131 nodes; the notebook names INF "cap for the plots".
- RRT* teaching scripts have no cost on their problem: planners decision 4 (rewire on the problem's cost) would leave RRT* nothing to shorten.
- TODO §4 plans approximate DP *on* approximation.py (fitted VI), not only LinearApproximator as a field.
- Control and graphics reruns done from scratch copies: results.json and the five graphics JSONs identical to the committed ones once times are dropped (reruns/compare-committed.txt).
- riccati_freeze.py: control decision 3 confirmed (left 1.204 from converged, mean 0.234; the converged K does not depend on the interpolant).
- vi_time.py rerun: today solve 12.6-13.8 s, prototype 2.0-2.5 s; build 6.8-7.6 vs 4.6-4.9 s.
- call_keywords.py (AST search of calls and keywords, multi-line calls included): call_keywords.txt.
- Rulings found that reports did not cite: Plotly stays, all three pieces (the maintainer, 2026-11-24; TODO, consolidation.md); ROADMAP §5.5 'the DP planner's three backends' a deliberate ladder; ROADMAP §5.4 ruling 10 (path-tracking laws take the plant); ruling 9 (IntegralImpedance's signature).
