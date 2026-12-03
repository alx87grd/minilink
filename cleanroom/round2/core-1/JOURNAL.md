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
