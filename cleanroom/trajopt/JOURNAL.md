# Journal: the planning problem and trajectory optimization

## Done
- Worktree set up, PLAN.md read; requirements read (inventories, context.md, the scripts, the tutorials' API tables, CONSTITUTION, RULES).
- design.md written and pushed before opening the area's code.

- Prototype written (prototype/: problem, judge, solution, trajopt, program); run_requirements.py.
- Three scripts pass on the prototype (results/*.json): cartpole swing-up (both stop at SLSQP's 100 iterations, J 11.55 vs 12.20),
  PID autotuning (J 1.32777 vs 1.32773, tuned gains within 7 % on Kp, 0.02 % on Ki, Kd), compare planner (TrajOpt plan J identical,
  38.2962; judge scores within 1-4 % nominal, MC TrajOpt 83 vs 73: the step and quadrature differ).

## Next
- Racecar MPC section running (results/racecar_dynamic_mpc.json); then step 4: read the area's code.

## Decisions taken during the run
- MPC and MPPI are the other planners' area (PLAN.md §4); the face a planner offers the MPC is designed here.
- DESIGN.md not read before the design (it describes today's shapes); read with the code in step 4.
- The judge's continuous step defaults to 0.01 s when neither dt nor the solution gives one (today's automatic step unknown before reading the code).
- The racecar MPC is checked with a receding loop written out, not today's MPC block: the block calls planner.compile() and a face of eleven members.
