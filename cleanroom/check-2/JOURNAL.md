# Check 2 (adversarial check of planners, control, graphics): journal

## Done
- Worktree set up at /home/user/cleanroom-wt/check-2.

## Next
- Wait for planners rerun; run control and graphics reruns (copies, so their folders stay untouched); read search_drops.txt and judge each drop; write the report.

## Decisions taken during the run
- count.py (copied from check-1) and count_defs.py written; every area's line claims recounted (reruns/lines-*.txt).
- search_drops.py (adapted from check-1) run: search_drops.txt.
- Planners rerun done (reruns/planners.txt): every number of the seven cases reproduced exactly; pi equal on all feasible nodes (checked from the npz).
- Findings so far (planners): grid_world (course) teaches the three-engine ladder in prose and exercise 2 (backend="loop" keyword wrong today); double_integrator_minimum_time.py (teaching) also uses backend="jax"; showcase cell 22 is the finite-horizon VI caller (swing_up horizon=6.0); racecar_toward_mpc (course) comments control_cost=1.0 as "no extra term"; mppi_bicycle names it ALPHA; teaching mpc_autotuning.py traces and tunes the MPC; RL features=/log_std_init= in 3 teaching scripts; tutorial advanced/04 prose names method="sac"; ROADMAP §4.3 GMC714 week 7 names RRTPlanner; prototype MPPI clearance seed 3 (0.054) is below today's 4-seed range.
- Findings so far (control): sys.poles() in numpy_state_space is python-control's (no break); z-domain claims of ROADMAP §3 vs §4.2 confirmed; ROADMAP §5.4 ruling 10 develops the path-tracking laws.
- Findings so far (graphics): ground_line (course ode_simulation) missing from the prototype's helpers; camera= also in tutorial core_01; sys.render in core_01; plot_input_output_map in two tutorials.
- MPPI seeds 1-7 rerun in the background (mppi_seeds.py, reruns/mppi-seeds.txt).
