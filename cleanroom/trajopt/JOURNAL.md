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

## Next
- Finish step 4 (compiled.py, step_problems, step_model, environment, evaluation, comparison, results, optimization/), count lines, list features the prototype lacks.

## Decisions taken during the run
- MPC and MPPI are the other planners' area (PLAN.md §4); the face a planner offers the MPC is designed here.
- DESIGN.md not read before the design (it describes today's shapes); read with the code in step 4.
- The judge's continuous step defaults to 0.01 s when neither dt nor the solution gives one (today's automatic step unknown before reading the code).
- The racecar MPC is checked with a receding loop written out, not today's MPC block: the block calls planner.compile() and a face of eleven members.
