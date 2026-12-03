# Journal: the planning problem and trajectory optimization

## Done
- Worktree set up, PLAN.md read; requirements read (inventories, context.md, the scripts, the tutorials' API tables, CONSTITUTION, RULES).
- design.md written and pushed before opening the area's code.

- Prototype written (prototype/: problem, judge, solution, trajopt, program); run_requirements.py.
- Three scripts pass on the prototype (results/*.json): cartpole swing-up (both stop at SLSQP's 100 iterations, J 11.55 vs 12.20),
  PID autotuning (J 1.32777 vs 1.32773, tuned gains within 7 % on Kp, 0.02 % on Ki, Kd), compare planner (TrajOpt plan J identical,
  38.2962; judge scores within 1-4 % nominal, MC TrajOpt 83 vs 73: the step and quadrature differ).

- Racecar MPC through the prototype's face (a receding loop written out): path length 27.3 m vs 28.6 m, mean speed 3.38 vs 3.54 m/s (within 10 %).
- Step 4 started: problems.py, evaluator.py (cost integrated beside the state by rollout_with_cost; automatic dt 0.1 tau_min), planner base, trajopt planner and transcriptions read.
  Finding: each transcription is written twice (a NumPy loop path and a JAX vmap path).

- Step 4 done: the area read; lines counted (count_lines.py: physical and code lines); usage.py counts who writes each feature (results/usage.txt).
- Design revision after reading the code: the judge integrates the cost beside the state with the core's rollout_with_cost
  (today's choice, the better quadrature) and takes the simulator's automatic step; with it the PID autotuning is byte-identical
  (J, gradient) and the compare entries LQR, VI, tracked plan are identical, nominal and on today's draws.
  Remaining differences: open-loop entries (today integrates a trajopt plan on its knot spacing, 0.2 s; reads a held RRT plan at period middles).
- Cart-pole: with maxiter 500 both converge to J = 9.97347 (prototype) vs 9.97349 (today): the same trapezoidal scheme.

- Steps 5 and 6 done in this session: the spectrum per module and the maintainer's decisions were written as report.md,
  but the harness refused the file (its guard on report files from a subagent) and asked for the content in the final
  message instead; the report's content is in this agent's final message to the workflow.

- Continuation attempt: report.md is still absent from the branch, and the comparison of step 4 (the feature list and
  line counts against today's code), the spectrum of step 5 and the decisions of step 6 exist only in the earlier
  final message; on the branch are design.md, the prototype, run_requirements.py, count_lines.py, usage.py and results/.
  Not rewritten here: the subagent instructions forbid writing report files and the earlier write was refused.
  Returned as partial.

## Next
- The maintainer (or the session holding the earlier final message) decides whether report.md is written to the branch;
  a rerun would redo steps 4 to 6 from count_lines.py, usage.py and results/.

## Decisions taken during the run
- MPC and MPPI are the other planners' area (PLAN.md §4); the face a planner offers the MPC is designed here.
- DESIGN.md not read before the design (it describes today's shapes); read with the code in step 4.
- The judge's continuous step defaults to 0.01 s when neither dt nor the solution gives one (today's automatic step unknown before reading the code).
- The racecar MPC is checked with a receding loop written out, not today's MPC block: the block calls planner.compile() and a face of eleven members.
- The judge's first design (the rectangle rule) is kept as an option in the prototype so its numbers stay visible beside the revision.
- Draws: the prototype draws the start law once from the key; today names a stream per consumer. Compared on today's draws for a like-for-like row.
- report.md not written: the harness's guard refused it; the guard was not worked around (no write by another route).
