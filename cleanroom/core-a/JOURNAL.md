# Journal: core modelling and compile, reviewer A

## Done

- Worktree `/home/user/cleanroom-wt/core-a` on `claude/cleanroom-run`.
- Read PLAN.md, CONSTITUTION, RULES, requirements/context.md and the core sections of both
  inventories; the ten examples, four games, the GRO501 notebooks and the core cells of the
  GRO860 ones, the core tutorials.
- design.md written and pushed before opening the area's code.
- Prototype written (prototype/: system, diagram, compile, abstraction, blocks, run, backends;
  adopt.py is the harness bridge). run_requirements.py: pendulum_classical_control passes
  (12 quantities identical or within 4e-16).
- All five scripts pass (run_requirements.out, numbers.json): pendulum_classical_control,
  cartpole_dynamic_controller (course), pendulum_pid_autotuning, racecar_kinematic_mppi,
  ode_simulation (course). Bit-identical wherever the same scheme runs; the TF canonical form,
  the 1-ulp time grid and the prototype's own noise generator are the stated tolerances.

## Next (superseded)

- Step 4 under way: counts done (count_lines.py: today 20 524 physical / 11 219 code lines; the
  prototype 1 441 / 969 incl. the 129/87-line harness). usage.py counts where names are used.
  Read: system.py, params.py (ParamTree: the racecar problem holds the plant at two paths), the
  wiring/assembly/operators/closed_loop/roles/topology outlines, compile and discrete outlines,
  the compiled-method descriptor, the step simulation facade (a runner in core/facades).
- Step 4 done: never_run.py / never_run.txt (functions no requirement runs: 1 803 lines tutorial-only,
  2 587 never run, of 20 524); counts by group; features today has that the prototype lacks, with who
  needs them. Steps 5 and 6 drafted (spectrum per group, twelve decisions with picks).
- report.md NOT written: the harness refused the file ("subagents should return findings as text,
  not write report files"). Not worked around. The findings went into the agent's final answer;
  the evidence is on the branch (design.md, prototype/, run_requirements.py and run_requirements_output.txt (the printout),
  numbers.json, count_lines.py, never_run.py and .txt, usage.py).

## Next

- Nothing left for this agent. report.md was refused a second time by the harness (resumed
  attempt, 2026-12-03: "subagents should return findings as text, not write report files");
  not worked around. The full report text (spectrum per group, thirteen decisions with picks,
  defects, what was not verified) is in this agent's final answer; the synthesis or the
  maintainer writes report.md from it. The data behind it is on the branch.

## Done in the resumed attempt

- count_groups.py and count_groups.txt: today's area by group (A leaves 1 128/509, B diagrams
  and params 4 308/2 353, C compile 3 996/2 438, D clock 1 388/716, E facades 2 323/1 378,
  F abstraction 1 301/720, F blocks 1 234/625, G objects 4 846/2 480) beside the prototype
  (1 441/969, harness 129/87).
- Checked with usage.py: `expose_state=True` is passed by one hard notebook
  (`particle_gymnasium_sb3.ipynb`, read not run) and by workbench's vehicle ladder (12 uses);
  `GeneralizedMechanicalSystem` serves `Boat2D` and `Plane3D` only, neither required;
  `NativeSampledSystem`, `exact_update`, `inline_diagram` have no caller outside the area and
  tests. Corrections to the summary below: thirteen facade mixins (not twelve), the cost
  beside the state in six functions over four modules.

## Decisions taken during the run

- Area scope read literally: everything under `minilink/core/` (the textbook objects, geometry,
  trajectory included), `minilink/blocks/`, `minilink/dynamics/abstraction/`.
- Read one catalog page (`Pendulum`) and grepped `minilink/control/` for port names before the
  design: they are consumers of the area's API, not its code.
- The prototype reaches today's catalog plants, control laws, planners, solvers and analysis tools
  through `prototype/adopt.py` (adopt a leaf; present a compiled prototype system as today's leaf).
  Adopted mechanical plants use the prototype's own forward dynamics from their H, C, g hooks.
- Read outside the area (allowed, consumers): simulation/simulator.py and its solvers, control/siso.py
  (PID), the MPC's predictive.py, planning/evaluator.py's run and cost rate.
- The scoring layer's running cost is prototyped as a block of the loop (`RunningCost`, an
  integrator of g wired from the plant's x and u), in run_requirements.py: it reproduces today's
  cost carried beside the state bit for bit. Not part of the core design; reported as evidence.
- Findings kept for the report: today's `linearize(eps=0.01)` runs forward mode under JAX, so
  the eps a course notebook passes has no effect; `PID @ plant` reads only y[0:k] of a wider y
  (today through an inserted Demux, in the prototype through a slice).
- Sampled time grid aligned to today's t0 + Δ·arange(N·S+1)/S after reading it (a formula, not a
  scheme); the racecar grid is then bit-identical.
- Speed of the JAX path measured on the autotuning gradient (jit of grad, warm, median of 5, this
  4-core machine with one other agent): today 3.5 ms, prototype 3.0 ms; first call 1.13 s vs 0.74 s.

## Summary of the findings (for whoever writes report.md)

- Prototype 1 441 / 969 lines (physical / code) carries five requirement scripts bit-identical
  where the same scheme runs; today's area 20 524 / 11 219. Only ~4 400 lines are functions no
  requirement runs: the size is layering (two evaluation paths, nine evaluator classes and three
  plans, three diagram classes, twelve facade mixins, ParamTree, the assembly layer, the cost
  beside the state in five places, a sampled runner inside core/facades).
- Spectrum estimates (physical / code): today 20 524 / 11 219; light trim ~13 400 / 7 000; middle
  (pick) ~4 600 / 2 950; hard cut ~3 100 / 2 000. Groups A-F partly measured, G (sets, laws,
  costs, fields, shaping, geometry, kinematics, trajectory) estimated only.
- Twelve decisions with picks: one compiled evaluation path (yes); one diagram class, the three
  names kept as thin subclasses (yes); parameter tree as plain dicts plus one dedupe at the solver
  boundary, and the sharing removed at its source in planning; the state always readable as x (no
  expose_state); add_output_port default "all", a dynamic y (); the cost as a block of the loop;
  facades one-line verbs, the sampled runner moved to simulation/; one linear class with an
  optional point and its step twin; GeneralizedMechanicalSystem as an N(q) hook; keep multi-rate;
  keep today's threefry noise generator; eps in linearize refused without method="fd".
- Findings: linearize(eps=0.01) ignores eps under JAX (the GRO501 notebook's eps has no effect);
  PID @ plant silently reads y[0:k]. JAX gradient speed: today 3.5 ms, prototype 3.0 ms warm.
- Not verified: G objects, closed_loop(observer=...) builder, problem.evaluate batch, games and
  animation, Manipulator, workbench ports, tutorials on the prototype.
