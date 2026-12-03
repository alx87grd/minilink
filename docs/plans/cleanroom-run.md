# The clean-room review: plan of the overnight run

**What it is:** the plan of an automatic overnight run that asks, area by area, how minilink
would be built from scratch to do what its examples, tutorials and course notebooks do, proves
each answer with a running prototype, and only then compares it with the current code.  
**Why:** the four reviews of 2026-12-03 ([surface-review.md](surface-review.md),
[internal-consolidation-review.md](internal-consolidation-review.md),
[api-user-eye-review.md](api-user-eye-review.md), [test-suite-review.md](test-suite-review.md))
audited the code they were given ("is this used?", "can this be merged while every feature
stays?"). None asked whether a transcription, a solver backend or a renderer is needed at all.
This run starts from the requirements instead.  
**Where it sits:** an input of the consolidation and the core cut (TODO §1.12, ROADMAP §5.4).
Nothing in the library changes during the run.  
**Status:** run on 2026-12-03; the reports are in [cleanroom/](cleanroom/README.md), the
prototypes on the branch `claude/cleanroom-run`. No decision taken yet.

## 1. The requirements (the maintainer's ruling of 2026-12-03)

The strict scope, to be widened later if a middle ground is wanted. The hard requirements:

- the scripts in `examples/` (the ten flagships and the four games in `examples/game_mode/`);
- the 20 notebooks on the two course lists of the teaching repository
  (`courses/gro501.md`, `courses/gro860.md`).

The 18 notebooks in `tutorials/` are not a hard requirement: they are traced, and what they use
beyond the hard set is reported, but a tutorial is rewritten to fit the library, not the
reverse. Everything else (the rest of the teaching repository, workbench, `experimental/`,
`examples/triage/`) is not a requirement either. A drop that breaks one of them is reported with the
file it breaks, never avoided. The roadmap's planned features (ROADMAP §4, v0.5 onward) are
"do not design them out, do not build them".

### Judgement, not a usage count

The requirements say what must keep working; they do not decide on their own whether a feature
is needed. A count of today's callers is evidence, never the verdict: a feature used by one
notebook may be the heart of a chapter, and one used by many may be a convenience a better
design makes unnecessary. Before judging an area, each reviewer reads what the maintainer is
doing and where it is going:

- **the vision:** CONSTITUTION §1 (one toolbox, one model; code that reads like a textbook);
- **the teaching:** the two course lists and their notebooks, read as a syllabus (which ideas
  each course builds on, which comparisons it actually teaches), and a glance at the rest of the teaching repository
  for the topics it is growing into;
- **the research:** what `alx87grd/workbench` builds on minilink;
- **the direction:** ROADMAP §1 (the releases), §4 and the path to v1.0, and the planned
  features in TODO §4 onward.

Each necessity judgement in a report says, in a sentence or two, what the feature is for in
that picture: which idea it teaches or which planned work it carries, or why neither needs it.
A planned feature that a fresh design should make easy is a design constraint; one the
direction does not need is not a reason to keep code.

## 2. The bar: the constitution first, lines last

Fewer lines is a measure, never the goal (the maintainer, 2026-12-03). A from-scratch design
is judged against CONSTITUTION in its own order of precedence (§5): equation-path purity,
compositional closure, the continuous contract, domain readability, then functionality per
line, then a single path. Concretely, a proposal is rejected, however many lines it saves, if
it:

- makes an equation read less like the textbook (§1.2), or hides it behind a programmatic
  abstraction;
- trades a textbook verb on a System (`compute_trajectory`, `linearize`, `lqr`, `solve`) for a
  generic or configurable entry point (§4.1, §4.2);
- merges two things a student learns as two (a plant's page, a law's method) into one clever
  shared helper;
- couples modules that are separate today, or adds a hidden registry, switch or backend state
  (§4.4);
- breaks the five contract invariants (§2) or the two-audience guarantee (§3).

The bar is not a reason to keep things. The library was built layer by layer, and each layer
was shaped by what existed when it landed: the maintainer expects room to improve within these
constraints, and the reviewer is to find it. Where a piece exists because of the order things
were built in (an option added for one demo, a second backend kept beside the first, an adapter
between two layers that a fresh design would make one, a record that only feeds another record)
rather than because a requirement needs it, the reviewer says so and shows the simpler shape.
A from-scratch design that ends up identical to today's code in an area has to say why, piece
by piece.

Each report scores its proposed shape on simplicity, readability, modularity and the verb
interface beside the line count, and a drop that saves lines while costing one of them is
listed with that cost, as the maintainer's decision.

## 3. The method, per area

Each clean-room reviewer works in this order, and the order is the point:

1. **Read the requirements first:** the requirements inventory (below), the scripts of its
   area, the textbook mathematics, CONSTITUTION and RULES. Not the library's internals, not the
   earlier reviews, not `consolidation.md`.
2. **Design from scratch** the smallest version of the area that serves those scripts: its
   public calls, its internal pieces, which options exist. Written down before any code.
3. **Prove it with a prototype** on the area's two to four most demanding scripts: the
   prototype replaces the area's own code on the script's path and may call today's minilink
   for everything outside the area. Numbers are seeded and compared with today's run, with the
   tolerance stated (byte-identical where the same scheme runs; a stated relative tolerance on
   costs and final states where a scheme changes).
4. **Only then open the current code** and list every feature, option, backend and internal
   layer the prototype does not have, with the measured line counts on both sides and what
   needs it (a hard requirement, a tutorial, another teaching file, nothing).
5. **Lay out a spectrum for every module and feature**, not one verdict. The maintainer decides
   later; the reviewer recommends but never narrows the choice. At least three points:
   - **hard cut:** only what the hard requirements need, the prototype's shape;
   - **middle:** the hard cut plus what the tutorials and the course's neighbouring notebooks
     use, or one alternative kept where the textbook teaches the contrast;
   - **light trim:** today's features, with the layering and duplication removed.

   Each point states the lines (measured where the prototype covers it, estimated and marked
   so otherwise), what is lost, which files break, and how it scores on simplicity,
   readability, modularity and the verb interface.
6. **Report** the proposed shape, the spectrum per module, and the decisions that are the
   maintainer's (every public name or behaviour), with the reviewer's pick on each.

## 4. The areas

| Area | Package paths | Reviewers |
| --- | --- | --- |
| Core modelling and compile | `minilink/core/`, `minilink/blocks/`, `minilink/dynamics/abstraction/` | two, independent (AGENTS.md, a core object's shape) |
| Simulation | `minilink/simulation/` | one |
| The planning problem and trajectory optimization | `planning/problems.py`, scoring and evaluation, solution, planner base, `planning/trajectory_optimization/`, `minilink/optimization/` | one |
| The other planners | dynamic programming, search, MPC and MPPI, `minilink/learning/` | one |
| Control and analysis | `minilink/control/`, `minilink/analysis/` | one |
| Graphics | `minilink/graphical/` | one |

The catalog plants are left out: their equations stay on their pages, and which plants the
requirements use falls out of the inventory mechanically.

## 5. The run

At most two agents at a time (the machine has four cores; the workflow's own cap is two).
Fixed waves, so a resumed run replays the same order:

| Wave | Agent 1 | Agent 2 |
| --- | --- | --- |
| 1 | Requirements inventory: minilink's examples and tutorials | Requirements inventory: the course notebooks |
| 2 | Core, reviewer A | Core, reviewer B (neither sees the other) |
| 3 | Simulation | The planning problem and trajectory optimization |
| 4 | The other planners | Control and analysis |
| 5 | Graphics | Adversarial check of waves 2 and 3 |
| 6 | Adversarial check of waves 4 and 5 | — |
| 7 | Synthesis draft | — |

Twelve agents in all. **The inventory** runs every requirement script headless with tracing
on and records, per script: every public minilink call with the keyword values actually passed
(transcription, backend, solver, renderer, planner options), the library modules and lines it
executes, and the catalog plants it uses. Notebooks that need Stable-Baselines3 (not installed
here) are read, not run, and marked so. **The adversarial checks** re-run each prototype's
scripts to confirm the claimed numbers, recount the claimed lines, and search the teaching
repository, workbench and the roadmap for whatever each proposed drop would break. **The
synthesis** lines the six areas up into one document: the spectrum per area and the library's
total at each point (hard cut, middle, light trim), the proposed shape, the
total, and the decisions in the order the maintainer should take them.

## 6. Saving as it goes

Nothing lives only in an agent's context or on this machine:

- **The run's branch:** `claude/cleanroom-run`, cut from `dev-alex`. Every agent works in its
  own git worktree (`/home/user/cleanroom-wt/<area>`, detached), writes only under
  `cleanroom/<area>/`, and pushes to that branch after rebasing its own commits on the
  remote's (the folders are disjoint, so this never conflicts). The library, `dev-alex`,
  `dev` and `main` are never touched.
- **Each area's folder:** `JOURNAL.md` (what is done, what is next, decisions taken),
  `design.md`, `prototype/`, `run_requirements.py` (the prototype against today's code, with
  numbers), `report.md`.
- **A commit and push at every milestone** (the design, each script passing on the prototype,
  the comparison, the report) and at least every 30 minutes of work.
- **Resume from the journal:** an agent's first action is to read its folder on the remote
  branch; if a journal exists it continues from its "next" line instead of starting over.
- **The workflow resumes itself:** a completed agent's result is cached, so a run stopped by a
  usage limit is relaunched from where it stopped. An hourly scheduled check-in into this
  session looks at the run; if it stopped unfinished it relaunches it, and once the run is
  done it removes itself.

## 7. When the run stops and asks

The run is read-only on the library, so it rarely needs to: it stops only when a push to the
run's branch is refused, or the disk fills. A prototype that cannot reproduce today's numbers
is recorded as such in its report, not a reason to stop. Choices a reviewer makes on its own are
logged in its journal under "decisions taken during the run".

## 8. In the morning

The synthesis draft, the six area reports and the two checks are on `claude/cleanroom-run`.
The reports (not the prototypes) move to `dev-alex` under `docs/plans/` on the maintainer's go,
and the decisions are then taken one at a time.
