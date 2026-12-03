# Round 2, core-2: journal

Batch: SYNTHESIS §5.2 items 6 to 11 (linear systems, facades, expose_state and output
dependencies, operators and the loop, GeneralizedMechanicalSystem, blocks and math objects).

## Done

- Read the brief (cleanroom-round2.md, cleanroom-run.md §1-2), SYNTHESIS §1-5.2, core-a and
  core-b reports and designs, check-1 and check-2 findings for this batch.

- Item 6 (linear): history (ruling 11, 74e1bbb1c; Q1 tick laws, fb05ba41d; mixins 8c59ca58a).
  test_linear_one_class.py: the defect returns when f ignores x_bar (6.13 rad at 6 s); a
  merged StateSpace base plus a ruling-11 subclass is byte-identical to today. Verdict:
  amended (one base, LinearizedSystem kept as its subclass, the step pair likewise).
- Item 7 (facades): history (40c829791 July, per-kind mixins to avoid isinstance routers;
  0f700abbe October split by category). Real part: a verb absent where it does not apply
  (test_diagrams TestFacadeMixinMRO). Verdict: amended (one section per kind, on its class).
- Item 8 (expose_state, dependencies): 752ee0358 (filters without x for the @ roles);
  count_output_dependencies.py: 11 plant ports change meaning under an "all" default.
- Item 9 (operators, loop): sensitivity_functions.ipynb cell 22 uses disturbance=True,
  noise=True on SingleMass (the Sum insertion); test_loop_disturbance_noise.py.

- Resumed after an interruption; pyro (/home/user/sherbyrobotics/pyro, dev-alex) added as a
  source on the user's request.
- Item 10 (GeneralizedMechanicalSystem): round 1 missed two users. jaxnet builds every rigid
  body on it (RigidBody, Boat, and Door, Gate, Aquarius through RigidBody), and teaching
  dev-alex has three boat-parking scripts on Boat2DWithCurrent (cascade, MPC, PPO; added
  2026-12-03, ports of pyro's boat demos). The robotics notes teach the body-frame form
  (M_b, C_b, J(q) q̇ = ν) as its own form. Origin: pyro's rigidbody.py (2024, a sibling of
  MechanicalSystem), ported in eb5ecb004 (2026-05-11). test_mechanical_child.py: a 13-line
  child of MechanicalSystem gives f byte-identical for Boat2D, Plane3D, jaxnet's Boat, Door,
  Gate; an N = I hook keeps a pendulum byte-identical too. pos != dof: never passed (pyro or
  minilink). Verdict: (b) rejected; (c) the child, as the TODO row proposes.
- Note: teaching and workbench local checkouts are on a claude/ branch; read dev-alex through
  `git grep origin/dev-alex` and `git show origin/dev-alex:<path>`.

- Item 9: the Sum insertion and the boolean inputs were built for the sensitivity notebook
  (b92b03d4c, 1ce79431b); the GRO501 guide (core.tex 214-239) asks students to check the loop
  under a force disturbance and a speed-measurement noise on the nonlinear model: kept. The
  merge rule (test_merge_rule_plant_box.py): under B's rule a plant box built by >> loses
  the "plant" role (ids InvertedPendulum, Saturation); no caller writes `@ (a >> b)` anywhere.
  The first-channel rule: 0c5e4aaf1, taught in teaching's frequency_response.ipynb ("a Demux
  picks theta; the diagram shows exactly what was wired"); pyro refused the mismatch. autowire:
  0fc7146dd, 1 teaching, 1 workbench, tutorial core/01; expose used by the library (lqg box).
- Item 8 rerun on dev-alex exports: 28 of the 29 undeclared ports sit on plants (through
  inheritance); the default must follow the system's kind, not the port's name.
- Item 11: OutputField and IntersectionInputSet ported from workbench's dynamic supervisor
  (c94bc76e6); shaping classes from "every number a parameter" (09bf4b711, DESIGN line 564);
  the four field adapters are four textbook entries (X, U(x), g, h), all four verbs called.
- pyro read for 6-11: one StateSpaceSystem and a delta linearize (the shape ruling 11
  replaced), verbs as methods on one base with per-kind overrides, `ctl + sys` loops without
  d or n, PID refusing a mismatched y, a sibling GeneralizedMechanicalSystem.

## Next

- Write the report (returned in the result, not as a file).

## Decisions taken during the run

- One agent, one pass, few long runs (the user's request: do not drain token limits). Tests
  are small scripts only where a reason is real and the prototype can be checked against it.
