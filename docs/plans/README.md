# Plans index

Each fact has one home; every other document links to it and never restates it.

| Doc | Answers | Holds | Never holds |
| --- | --- | --- | --- |
| [ROADMAP.md](../dev/ROADMAP.md) | Where is minilink going, and why? | the direction, the features by chapter, the releases' goals, maturity, out of scope | a step, a status, a count, course material |
| [TODO.md](TODO.md) | What is the next step, and when is it done? | every open step, by release, with its "done when"; **[ask]** on a row that waits for the maintainer | a design writeup, a landed step |
| [QUESTIONS.md](../dev/QUESTIONS.md) | Which design decision waits for the maintainer? | the open questions on architecture, API and naming, vision, performance | a detail (that is an **[ask]** in its TODO row), a ruling taken |
| **This folder** (other docs) | How will one future step be built? | the design of a step that needs a writeup | a status, the order of work |
| [DESIGN.md](../dev/DESIGN.md) | How does it work now? | the contracts, the package map, the two lanes | a plan, a date |
| [KNOWN_ISSUES.md](../dev/KNOWN_ISSUES.md) | What can a user hit today? | each defect, reproduced, with a workaround and the row that fixes it | a fixed defect |
| [CHANGELOG.md](../../CHANGELOG.md) | What must a user change between releases? | one entry per release: breaking `old` → `new`, added, fixed | the design behind a change |
| git | What happened, and why? | landed rows, deleted plan docs, the why in commit messages | — |

A ruling the maintainer takes updates the doc it changes (DESIGN, ROADMAP, TODO or the plan
doc it shapes) in the same change; the commit message carries its why. It then leaves
QUESTIONS.md.

Pyro parity rows stay in [pyro-port-remaining.md](pyro-port-remaining.md)
(the missing pieces, the name map and the examples). Landed contracts move into
[DESIGN.md](../dev/DESIGN.md) and the plan doc is deleted; one-line ideas go
to a bullet of [TODO.md](TODO.md) §6, "Ideas", first — open a plan doc only when the
design needs a writeup.

Step ids (`A3`, `P4`, `S60`, …) are global and assigned in [TODO.md](TODO.md) only. A plan doc numbers
its own steps locally (geometry-module.md's steps 1–4, cited as "steps 1–4 of geometry-module.md") or with a
prefix of its own (`CBF-1`, `NS-3`, `PP-7`, `MS-D1`), never with a bare workboard-style id. The prefix
also marks a plan's rulings and the ids it cites from an audit, so they never collide with a
workboard id: a plan's own steps (`NS-1`, `CBF-2`, `RS-3`). Workboard ids (`A5`,
`P4`, `G1`, …) stay bare. In prose, an id never opens a sentence: the plain title comes first.

## The plan docs

| Doc | Scope |
| --- | --- |
| [consolidation.md](consolidation.md) | The inputs of the maintainer's pass over the features, in one document: what the kept surface runs of the library; one recommendation per area of the repository (keep, clean, minimize, reduce to core, move, delete), judged against the three courses and the direction of the library; behind the kept surface, the twins, the reporting extras, the large drawing code, the unused options and the leftovers, each with its size, its callers and what its removal costs; the test layers with their open options (`MS-D2a`–`e`) for the clean slate. Candidates, not decisions |
| [surface-review.md](surface-review.md) | An independent review of how to reduce the library's surface, measured against the kept examples and tutorials (2026-12-03): a size and usage table by package, twelve ranked recommendations with what each would lose, what to keep, and where it differs from consolidation.md; no decision |
| [internal-consolidation-review.md](internal-consolidation-review.md) | An independent review of where the internals can be consolidated while every feature stays (2026-12-03): fifteen ranked items with the proposed shape of each, what to leave, what was not verified; no decision |
| [api-user-eye-review.md](api-user-eye-review.md) | An independent review of the public API as a user lives it, read from the README, the examples, the tutorials and the teaching repository (2026-12-03): twelve ranked frictions with counts, options and a recommendation each, a table of small inconsistencies, what to protect; no decision |
| [test-suite-review.md](test-suite-review.md) | An independent review of the unit tests (2026-12-03): what each group protects, measured redundancy and gaps, a layered design for a rebuilt suite of 13,000 to 16,000 lines with three run sketches, the order of work, what to keep as is; no decision |
| [cleanroom-run.md](cleanroom-run.md) | The plan of an overnight clean-room review: per area, the smallest design that does what the examples, tutorials and course notebooks do, proved by a running prototype, then compared with the code; the constitution as the bar, two agents at a time, saved as it goes; run on 2026-12-03 |
| [cleanroom-round2.md](cleanroom-round2.md) | The plan of the clean-room review's second round: for each proposal that drops or simplifies something, where it came from (commits, plan docs, rulings, tests), who uses it beyond the hard requirements, whether its reason was accretion or real, the old case tested on the new design; run on 2026-12-03, reports in [cleanroom/round2/](cleanroom/round2/README.md) |
| [cleanroom/](cleanroom/README.md) | The clean-room review's reports (2026-12-03): the synthesis (the library at about half its code lines at the recommended middle point, the decisions in order), the seven area reports, the two adversarial checks, the context; prototypes on `claude/cleanroom-run`; no decision |
| [plans-as-policies.md](plans-as-policies.md) | The compiled faces of LQR and value iteration on one contract (two axes: open loop or feedback, stationary or time-varying), the MPC and the follower reading the state; the rulings that shape them |
| [vehicle-models.md](vehicle-models.md) | The car family, what is left to build: the tire and slip switch (the brush law by default, one smooth slip, the longitudinal car on the tire module), the UdeS Racecar on the 3-D car, `Car3D` (the double track with quasi-static load transfer), the 3-D car's options (wheel hop, an open differential, the contact along the suspension axis), and the choices taken while building that wait for the maintainer's look |
| [native-optimizers.md](native-optimizers.md) | Native solvers as pure laws, the solve as a rollout, traced solves, implicit differentiation, least squares, constraints, convergence as stability; the stochastic program (§7); steps NS-2's rest to NS-7 |
| [estimation-and-state-feedback.md](estimation-and-state-feedback.md) | State feedback and estimation as duals: `LQGPlanner` (§5), the later estimators and their slots (§3, §6) |
| [geometry-module.md](geometry-module.md) | Workspace geometry in `core/geometry/`: the track, the scene, `mount`, the spatial fields, a catalog of courses; `planning.spatial` retires |
| [pyro-port-remaining.md](pyro-port-remaining.md) | Pyro parity, audited 2026-12-04: what minilink lacks (§1), every pyro library symbol with its minilink name (the migration guide's name map), every pyro example with its equivalent or what it needs |
| [repository-structure.md](repository-structure.md) | The repositories around minilink (the teaching one, the private ones) and what is left of the move; how each follows minilink (`main` on a release, `dev` on minilink `dev`, the log pinned by commit) and how a fix reaches a course during a term; the target tree of `tutorials/`, `examples/` and `benchmarks/` (agreed 2026-11-26) and its open points |
| [cbf-safety-filter.md](cbf-safety-filter.md) | Control barrier functions: SDF interpolation, DCBF with slacks, HOCBF, the safety-filter block; the barrier a `Field` |
| [rl-reward-scaling.md](rl-reward-scaling.md) | Automatic reward scaling for the RL planner (RS-1–RS-4) |
| [core-simplification-review.md](core-simplification-review.md) | An independent first pass on the core simplification (2026-12-07): the clean-room proposal read against the code and the course material; what is an accident of growth and simplifies, what has a reason and stays, a suggested order |
| [core-simplification-assessment.md](core-simplification-assessment.md) | Is the core as simple as it should get? The release, the clean-room prototype and the simplified tree compared area by area and across modules: where to stop, and the three structures worth simplifying (the sampled problem, the walk of a diagram, the orchestrators that run a system over time) |
| [graphical-simplification.md](graphical-simplification.md) | A plan to consolidate `minilink/graphical/` with no demo feature lost: the code with no caller, one mechanism for geometry that changes in time, one outline per primitive for the flat renderers, and the questions that wait for the maintainer |

Landed or superseded plan docs are deleted. Their history is git.
