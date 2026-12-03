# Core reviewer B: journal

## Done
- Worktree set up at /home/user/cleanroom-wt/core-b.
- Read PLAN, context.md, both inventories (core, blocks, abstraction sections), CONSTITUTION, RULES,
  the 14 examples, the GRO501 notebooks that write systems, the simulator's boundary.
- design.md written and pushed (before opening minilink/core, blocks, dynamics/abstraction).

- Prototype in prototype/minicore (system, diagram, compile, step, linear, blocks, trajectory,
  a simulate stand-in, hosted adapters for today's plants and laws). run_requirements.py: 21 of 21
  checks pass on the five scripts (output in run_requirements.out); most byte-identical.

## Next
- Step 4: read today's area (started: compile, wiring, params skimmed) and list what the prototype lacks,
  with line counts (count_lines.py: physical / code lines without blanks, comments, docstrings).

## Decisions taken during the run
- The mathematical objects under core/ (sets, distributions, costs, fields, geometry) are designed
  by shape only and judged after reading; the prototype covers the modelling-and-compile spine,
  since those objects' tools are the planning areas'.
- Outside my area I read only the simulator's boundary before the design, to learn what a
  compiled system must offer it.
- StepSystem's next-state method is `step`, not `f` (design.md said f): invariant 4 says f is a rate,
  never a next-step map. Corrected in the prototype.
- Series ids: a system's `id`, else its class name (the design said snake-cased; today uses the class
  name and the difference is cosmetic).
- An error-driven law on a plant that measures more than one channel reads the first channel, as today
  does with a Demux; the prototype slices instead. Recorded as an implicit convention for the report.
- Comparisons run today's Simulator for the solver and grid it picks, then the prototype on the same.
