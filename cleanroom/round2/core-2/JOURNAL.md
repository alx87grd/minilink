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

## Next

- Item 9 remaining: merge rule, wider y, Demux, autowire. Then items 10, 11. Then the report.

## Decisions taken during the run

- One agent, one pass, few long runs (the user's request: do not drain token limits). Tests
  are small scripts only where a reason is real and the prototype can be checked against it.
