# The clean-room review, round 2: why each piece exists

**What it is:** the plan of a second automatic run over the clean-room review's proposals
([cleanroom/SYNTHESIS.md](cleanroom/SYNTHESIS.md) §5.2 to §5.4, about 70 of them). For each
proposal that drops or simplifies something, it asks why that thing was built, and whether the
proposed design is better because the old one grew layer by layer, or worse because the first
review missed a good reason.  
**Why:** the first round judged each area against a strict set of requirements (the examples and
the course notebooks). A feature built for a case outside that set, or to fix a defect that set
never meets, looks like accretion from there. The maintainer found one such case on the first
proposal he read; there are probably others.  
**Where it sits:** between the clean-room review and the decisions (TODO §1.12). Nothing in the
library changes.  
**Status:** run on 2026-12-03; the reports are in [cleanroom/round2/](cleanroom/round2/README.md). No decision taken yet.

## 1. The question, per proposal

For every proposal that drops, merges or simplifies something, at every point of its spectrum
the area report recommends:

1. **Where it came from.** The commits that built it and their messages (the why of a change
   lives in its commit message), the plan doc of the time (deleted plan docs are read from
   history: `git log --all -- docs/plans/<name>.md`, then `git show <commit>:<path>`), the
   ruling that shaped it (DESIGN, ROADMAP, TODO, QUESTIONS, KNOWN_ISSUES, and their history),
   and the tests added with it: a test that failed before the change encodes its reason.
2. **Who uses it, beyond the hard requirements:** the tutorials, all of the teaching repository,
   all of workbench (its `log/` entries are frozen and only counted), the research repository
   `alx87grd/jaxnet` (below), the tests, the benchmarks, the docs, and the roadmap's planned
   work.
3. **The reason, classified:**
   - **accretion:** added for one case that no longer needs it, a second way kept beside the
     first, a layer that only connects two others, an option nobody passes;
   - **a real reason:** a defect it fixed, a ruling, a requirement outside the hard set
     (research, a contrast a course teaches), a measured performance need, a guarantee the
     constitution asks for;
   - **mixed:** part of it is each.
4. **The test.** Where the reason is real, reproduce the case it was built for against the
   proposed design (the area's prototype on `claude/cleanroom-run`, or a minimal script on
   it): does the new design handle it, or bring the old defect back? A claim either way comes
   with the script and its output.
5. **The revised verdict:** confirmed, amended (what has to be kept, and its lines), or
   rejected; and, where the real reason could be met more simply than today, that simpler
   shape.

**jaxnet, read only.** `alx87grd/jaxnet` (towed fishing gear: boat, warps, doors, a
finite-element net, underwater planes, controllers, as one minilink `DiagramSystem` under JAX,
animated in Meshcat, with a live game) is a research user of minilink outside the course: its
blocks build on `GeneralizedMechanicalSystem`, `System`, `DynamicSystem`, `DiagramSystem`,
`SampledSystem`, `SampledDiagramSystem`, `StepSystem`, `discretize`, `Gain`, the kinematics
(`SE`, `Rx`, `Ry`, `Rz`, `translation`), `array_module`, `evaluation_order_of`, the animation
primitives and meshes, `RealtimeSimulator` with `PygameInput`, `MathematicalProgram`,
`Optimizer`, `Gaussian` and `linearize`. Its `dev` pins minilink `dev` and imports by deep
paths. It is evidence of what the library is for,
weighed like workbench: not a hard requirement, never edited, its demos and tests run only to
check a case (its `tests/` mirror each demo headless). The checkout is `/home/user/jaxnet`.

**The most recent branch of every repository.** Usage is read where the work is newest: minilink
`dev-alex` (merged into `claude/cleanroom-run` before the run, so each worktree holds today's
library and examples beside the prototypes), teaching `dev-alex`, workbench `dev-alex`, and
jaxnet `dev`. A repository's `main` or older branch is read only to date a feature's history.

The bar is the plan of round 1 ([cleanroom-run.md](cleanroom-run.md) §1 and §2): judgement
over usage counts, the constitution first, and the bar no reason to keep what exists only
because of the order it was built in. Round 2 is not a defence of today's code: a piece whose
history shows accretion is confirmed for removal as firmly as a piece with a real reason is
kept.

## 2. What an agent weighs to judge a feature

Each source answers a different question; a verdict names the sources it rests on.

| Source | Where | What it tells |
| --- | --- | --- |
| The vision and the bar | minilink `docs/dev/CONSTITUTION.md` (§1, the five invariants, §5's precedence), `docs/dev/RULES.md` | what the library is for, and what a simpler design may not cost |
| The rulings | DESIGN, ROADMAP, TODO, QUESTIONS, KNOWN_ISSUES, and their git history | what the maintainer already decided about this piece, and why |
| The feature's history | the commits that built it and their messages; the plan doc of the time, deleted ones read from history; the tests added with it | the case it was built for: the defect, the request, the measurement |
| The class notes | `alx87grd/dp-notes` (GRO860, dynamic programming to reinforcement learning, the course's path from LQR to PPO; branch `master`), `alx87grd/gro501-guide` (GRO501, systèmes asservis: the course guide and staff kit), `alx87grd/notes-modelisationetcommande` (GRO501's notes in progress), `alx87grd/notes-robotique-udes` (the robotics notes: manipulators, their kinematics, statics, dynamics, control and planning; robotic vehicles, their modelling, analysis, optimal control, control and planning; the foundations of spatial mechanics (positions, orientations, poses, velocities, statics, dynamics); the mathematical toolbox; branch `dev`); LaTeX, read only, in `/home/user/<repo>` | what the courses teach: the methods, the contrasts, the order of ideas, the vocabulary a name should follow; where the notes cite minilink, the call they show |
| The predecessor | `SherbyRobotics/pyro` (read only, branch `dev-alex`, in `/home/user/sherbyrobotics/pyro`): the library minilink replaces, with `dynamic`, `control`, `planning`, `analysis`, `kinematic` and its examples; `docs/plans/pyro-port-remaining.md` tracks what was ported | how a feature looked before minilink, which pyro capability a minilink piece was built to carry over, and what the GMC714 scripts still run on |
| The maintainer's own framing | `alx87grd/alx87grd.github.io` (the personal website, read only, branch `master`): the minilink project page `projects/minilink.html`, the teaching material page `material.html`, the GRO860 and GMC714 course pages, the research projects | how the maintainer presents minilink and its place among his research and courses; which minilink notebooks and pages the site links to students |
| The courses | teaching `courses/*.md` and their notebooks, all of teaching's topic folders | what students run, and the topics teaching is growing into |
| The research | workbench (`prototypes/`, `courses/`; `log/` only counted), jaxnet | what minilink is used for beyond the course, and what that use leans on |
| minilink's own use | `examples/`, `tutorials/`, `tests/`, `benchmarks/` | the hard requirements, the soft ones, and what a test protects |
| The direction | ROADMAP §3 (the releases and the path to v1.0), §2, TODO §4 onward | planned work a design must not block |
| Round 1 | `cleanroom/<area>/` (design, prototype, report), the checks, the synthesis | the proposal itself, its measured lines, and a prototype to test the old case on |
| The test | a script on the prototype, run headless | whether the new design handles the case the history names |

## 3. The batches

One agent at a time (the maintainer's choice, 2026-12-03: the same work spread over more hours,
so the usage limit is met less often), each a batch of proposals, in this order:

1. Core architecture: §5.2 items 1 to 5 (one compiled evaluator, the interpreted reference, the
   sampled loop, parameters, the running cost).
2. Core architecture: §5.2 items 6 to 11 (linear systems, facades, `expose_state` and
   dependencies, operators and the loop, `GeneralizedMechanicalSystem`, blocks and math objects).
3. The cross-cutting rules (§5.3) and simulation.
4. The planning problem and trajectory optimization.
5. The other planners.
6. Control and analysis.
7. Graphics.
8. The round-2 synthesis.

Seven investigators and one synthesis. The synthesis writes one table (each proposal, its
origin, the reason, the test, the verdict), the cases where round 1 missed a real reason, the
revised line totals per area and in all, and the decisions as they now stand, in order.

## 4. How it runs

As round 1 ([cleanroom-run.md](cleanroom-run.md) §6), with what that run taught:

- the branch `claude/cleanroom-run`, each agent in its own worktree, writing only under
  `cleanroom/round2/<batch>/`, a journal, a push at every milestone;
- reports are returned in the agent's result (the harness refuses report files written by
  subagents) and saved by the orchestrating session;
- the workflow resumes from its cache after a usage limit, and an hourly check-in in this
  session relaunches it and saves the reports;
- the library, `dev-alex`, `dev` and `main` are never touched.

When it is done, the round-2 synthesis and the seven reports move to
`docs/plans/cleanroom/round2/` on `dev-alex` on the maintainer's go.
