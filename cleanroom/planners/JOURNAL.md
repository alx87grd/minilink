# Planners clean room: journal

## Done
- Worktree set up, PLAN.md read; requirements of the area gathered (inventories, context.md,
  the examples and the course notebooks of DP, LQR, RRT, MPC/MPPI, RL); CONSTITUTION, RULES,
  DESIGN §6 (neighbour contracts) read.
- design.md written and pushed before opening the area's code.

- Prototypes committed: value_iteration.py, lqr_planner.py, rrt.py, path_integral.py, mpc.py;
  run_requirements.py written (seven cases).
- (Second attempt, resumed from here.) The first attempt stopped before running the runner and
  before updating this journal.

- Runner results (results/run-dp-compare.txt): value iteration on the pendulum example
  byte-close (J to 7e-16 relative, 163 sweeps, policy equal on every feasible node); the
  compare-planner example: LQR K and P exact, VI table to 1e-15, VI and LQR simulated J equal
  (LQR to 4e-5 relative), RRT reaches the goal on both (nominal J 51.8 today, 49.8 prototype).
  Double-integrator and approximation notebooks: tables identical on every node feasible on
  both; they differ on the edge of the infeasible set (today caps nodes just below the
  failure cost, the prototype keeps them; today's policy evaluation exceeds the cap by g dt).
- Fixed in the prototype: the lookup policy clipped to the action box (rounding put u at
  5 + 2e-15 and the judge called the run infeasible); the MPC overlays read one plan per tick
  (800 samples were rolled out eagerly, 416 s; now 6 s).
- MPPI: the prototype's textbook path-integral term γ λ Uᵀ Σ⁻¹ ε pulls U toward zero and the
  car crawls (arc 10.1 m vs 23.1 m); with control_cost=0 the lap matches (23.17 m vs 23.14 m).
  Today's convention to be read in step 4.

- Today's MPPI reads control_cost as α in λ(1 − α) Σ uᵀΣ⁻¹ε (the example passes 1.0: the term
  off). The prototype adopted it; the lap now matches: arc 23.17 vs 23.14 m, corridor and
  clearance inside today's own seed spread (results/run-mppi.txt, four seeds each side).
- count_lines.py: wc and code lines (no blank, comment or docstring line). Area today:
  11130 / 6333 (with environment.py); prototype 1386 / 982.

- Step 4 done: today's DP, LQR, RRT, MPPI, MPC and RL read; lines in results/lines.txt; the
  inventories' executed-line tables and a grep of teaching, workbench and the tutorials for
  each feature the prototype lacks.
- Findings that bear on the textbook: today's value iteration prices an inadmissible pair at
  the failure cost plus γ J(x⁺) when x⁺ is on the grid (the prototype: the failure cost,
  terminal); its cleanup uses an absolute tolerance of 1.0 under the failure cost (10 % on
  the double integrator's cap of 10) and pins the policy there to the nominal action; its
  policy evaluation is not capped (J^π reaches 21.3 over a cap of 20). RRT's edge cost is the
  edge's duration, not the problem's cost; its edges are RK4. MPPI's control_cost is α
  (1 turns the term off).

- Added the racecar_dynamic_mpc case: today's trajectory optimization closed by the
  prototype's MPC block gives the same lap to every digit (arc 28.6352078 m, end state equal),
  overlays built (results/run-dynamic-mpc.txt).

- Value iteration timed (results/vi-timing.txt): same 1136 sweeps, the prototype's solve
  2.0-2.9 s against today's 12.3-13.3 s, build 4.4-4.7 s against 6.6-6.9 s.

- The report is written and returned to the orchestrator in report_markdown (the harness
  refuses report files from subagents; the orchestrating session saves it as report.md).

## Next
- Nothing: the work is done. A resumed attempt returns the report again from the orchestrator's
  copy (cleanroom/planners/report.md once saved). on the value-iteration, compare-planner, notebook and MPPI cases;
  fix the prototype until each passes its stated tolerance; record the numbers in results/.
- Then open the area's code (step 4), count lines, write the spectrum, return the report.

## Decisions taken during the run
- No PPO prototype: the two to four most demanding scripts are covered by value iteration,
  the four-planner comparison and MPPI in the MPC; the RL design stays on paper and its
  comparison is by reading (time budget of the run).
- RRT's tolerance restated: two random searches are judged on reaching Xf and on the plan's
  nominal J (25 %), not on the open-loop replay, which depends on the edge integrator.
- The area: planning/dynamic_programming/ (value iteration, LQRPlanner, lookup policy),
  planning/search/, planning/trajectory_optimization/path_integral.py,
  planning/trajectory_optimization/mpc/, minilink/learning/. planning/environment.py
  (RolloutEnvironment) is a neighbour's file both MPPI and RL step through: questioned, not
  owned.
- DESIGN.md §6 was read for the neighbours' contracts (problem, solution, planner base,
  compiled face) before the design; it also describes this area's current shape, so the
  design names where it agrees with it and why.
