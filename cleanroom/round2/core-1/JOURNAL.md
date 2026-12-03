# Round 2, core-1 journal (SYNTHESIS §5.2 items 1 to 5)

Single agent (the maintainer asked for one agent to spare token limits).

## Done
- Read the brief (cleanroom-round2.md, cleanroom-run.md §1-2), SYNTHESIS §1-5.2 and §6-7,
  core-a report/design, core-b report §4-7, check-1 §3.

## Next
- History of each of the five proposals (commits, plan docs, rulings), users beyond the hard set
  (teaching, workbench, jaxnet, tutorials, tests), tests on the prototypes.

## Decisions taken during the run
- Item 3 (sampled loop): jaxnet hand-builds `SampledSystem(plant, h, substeps=100, kind="plant")`
  in a hand-wired SampledDiagramSystem (tests/test_solvers.py), because today refuses the bare
  plant there. Core A's prototype runs the case with no kind and no wrapper: net positions equal
  to 3.3e-16, full state to 2.1e-14 (test_jaxnet_sampled.py/.txt). jaxnet's femnet_tow and
  getting_started use `discretize(rig, 0.1, solver="rk4", substeps=100)`: substeps on discretize
  is needed (neither prototype keeps it). NativeSampledSystem: built for the delayed MPC law
  (94188cc07), orphaned by R176 (a6c16fffd), signature polished by Q6 (6527cab5d).
- Item 2: the interpreted DiagramSystem.f is the run path of every nested diagram compiled with
  flatten=False (default): 400 calls on a 100-step RK4 run; NumPy 2.3x slower than flatten=True
  (test_nested_reference). Not test-only as check-1 said.
- Item 1: CompiledCall's real reason is retrace avoidance (core B's bare jax.jit retraces 6 of 7
  calls; a ten-line canonical boundary: 1 trace, per call equal to today's frozen form)
  (test_compile_forms). NumPy per call: prototypes 1.2-1.6x slower, harness included
  (test_numpy_speed).
- Item 4: the shared-part defects (edit at one path, grad half, family on the plant only) all
  reproduce on core A's prototype; a 30-line once/spread restores them (test_shared_part).
  Ruling 2026-11-29 (one dict at every path) and 2026-12-01 (assignment declares numbers).
  jaxnet's NetStep `self.params = net.params` expects sharing, today copies.

## Next
- Item 5 (running cost): history (R142, e8d9f52ce), test caller-side and block forms vs today.
- Then the report.
