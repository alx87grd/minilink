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

## Next
- Wait for simulation and trajopt reruns; compare with results.txt and results/*.json.
- Check core-a design (group F 240 middle), trajopt numbers (2,031 row), sim claims on decision 10.
- Write the report (returned in report_markdown).

## Decisions taken during the run
- Reran each prototype from a scratchpad copy where the script writes into its own folder
  (core-a numbers.json, trajopt results/), so no other agent's folder is touched. core-b and
  simulation ran in place (they write nothing there; simulation's SIM_OUT points to the scratchpad).
- One counting method for every side: tokens, docstrings out (core-a's method). The strip
  method gives the same totals on every set counted here.
