# Stage C1, the integrated prototype's spine: journal

## Done
- Worktree /home/user/cleanroom-wt/r3-integrate-spine on claude/cleanroom-run (base c21b30bc8).
- Read the round-3 plan, round 2 §1-§2, the run plan §1-§2, both syntheses (core, simulation,
  judge parts), the core A, core B, simulation and trajopt prototypes, the shared-part test.
- Teaching read from origin/dev-alex (e5dbe80, the style pass), exported to the scratchpad:
  the local checkout is one commit behind.

## Next
- Baseline harness (run a script or notebook unchanged, headless, seeded; fingerprint arrays
  and printed output), baselines on dev-alex for the in-scope set.

## Decisions taken during the run
- Approach: an activation module that aliases today's spine modules (minilink.core.system,
  diagram, compile, discrete, simulation, the judge) to the integrated package through a
  meta-path finder, so today's catalog plants, laws and blocks (borrowed) are built on the
  integrated base classes and scripts run unchanged.
- The math objects (costs, sets, fields, distributions, geometry) and their parameter
  descriptors (minilink.core.params) are borrowed: round 2 keeps them (decision 11, B's middle);
  the integrated System's own `params` is a plain attribute (round 2 pick 4a(a)).
