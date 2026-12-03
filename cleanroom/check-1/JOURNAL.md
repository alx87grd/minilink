# check-1 journal: adversarial check of core-a, core-b, simulation, trajopt

## Done
- Worktree set up at /home/user/cleanroom-wt/check-1.
- Read PLAN, requirements/context.md, the four reports and journals.
- One line counter (count.py, tokenize-based code lines, the strip method beside it):
  core area 20 524 / 11 219, core-a prototype 1 441 / 969 (882 without the harness),
  core-b prototype 1 571 / 1 039 (spine 838), simulation 3 433 / 2 072 (prototype 677 / 416),
  trajopt prototype 1 122 / 771 (report says 1 076 / 735: judge.py grew 36 lines after the count).
- Reruns: core-a all rows reproduced (reruns/core-a.txt); core-b 21 of 21 PASS, 18 at 0
  (reruns/core-b.txt; its run_requirements.out is not on the branch, and its PYTHONPATH needs
  the prototype folder).
- Verified: linearize(eps=0.01) ignores eps under method="auto" with JAX (A identical at
  eps 0.01 and 1e-6; 5.8e-4 from fd at 0.01). PID @ CartPole inserts a Demux on y[0], no warning.
- search_drops.py / search_drops.txt: every proposed drop grepped over examples, tutorials,
  teaching, workbench, ROADMAP/TODO; code cells separated from text in notebooks.

- Simulation rerun: the comparison section is identical to results.txt (reruns/simulation.txt).
  Offroad decision-10 evidence reproduced: against RK4 at dt 1e-4 and 5e-5, today's x(2 s) is
  off by 0.263, the prototype's by 2.6e-13.
- Trajopt rerun: every number identical to results/*.json except wall times
  (reruns/trajopt.txt, reruns/trajopt-results/). Tracked plan is 1.5e-6 relative off, not identical.
  Swing-up at maxiter 500: 179 iterations, J 9.973487 (verified on today's planner).
  Open-loop plan scored at dt None/0.2: 41.221; 0.05/0.01/0.002: 42.197/42.200/42.200.
- Transcriptions: NumPy-path 369 and JAX-path 245 code lines across the three (the saving of one
  body is at most the smaller side, not 570).
- Findings for the report: core-a LinearSystem prototype ignores x_bar (the shape ROADMAP's
  ruling 11 removed); core-a decision 13 breaks the GRO501 notebook's linearize(eps=0.01);
  trajopt drops multiple_shooting listed in ROADMAP 4.1; hard-cut drops of compile probes vs
  ROADMAP 4.1 gate 1; auto RK4 on JAX contradicts gate 2 (backs simulation decision 7);
  autowire(strict=True) in teaching/robotic/kinematic_nullspace_five_link.py, resample in three
  teaching driving scripts, expose_state in teaching/discrete_time/step_fibonacci.py: missed breaks.

- Report written and returned in report_markdown (the harness refuses report files; the
  orchestrating session saves it).

## Next
- Nothing: the work is done and the report is complete in the returned result.

## Decisions taken during the run
- Reran each prototype from a scratchpad copy where the script writes into its own folder
  (core-a numbers.json, trajopt results/), so no other agent's folder is touched. core-b and
  simulation ran in place (they write nothing there; simulation's SIM_OUT points to the scratchpad).
- One counting method for every side: tokens, docstrings out (core-a's method). The strip
  method gives the same totals on every set counted here.
