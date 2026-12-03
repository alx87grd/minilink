# The clean-room review, round 3: proof before the decisions

**What it is:** the plan of a third automatic run. Rounds 1 and 2 designed each area from
scratch, proved it on its own scripts, then checked each proposal against its history and its
wider use. Round 3 tries to break the result: it covers what no round reviewed, re-runs every
claim on today's `dev-alex`, makes the areas' prototypes work together, stress-tests them
against the constitution, and ends with one consolidated proposal where every number and every
claim says how it is known.  
**Why:** the maintainer wants the consolidation proposal bulletproof before he takes the
decisions. Three weaknesses remain after round 2:
- each prototype ran alone, with today's minilink around it; no run shows the pieces fit;
- about a third of the area lines are estimates, and the unreviewed areas (about 11,800 lines)
  are held constant;
- the examples changed after both rounds ran (the demo clean-up and the style pass of
  2026-12-03).

**Where it sits:** after [cleanroom-round2.md](cleanroom-round2.md), before the decisions
(TODO §1.12). Nothing in the library changes. The round-2 picks are used as working choices to
build and test with; a pick is not a decision, and where a test shows a pick fails, the report
says so and names the alternative.

## 1. The stages

One agent at a time, in this order. Each stage reads everything the stages before it wrote.

### A. Cover the gaps (two agents)

The rounds 1 and 2 method, combined, on what no round reviewed: the requirements, a design
from scratch, a prototype where it pays, the current code, the history and wider use of each
piece, a spectrum, a verdict.

1. `planning/spatial/` (tracks, scenes, clearance and corridor fields; 999 lines),
   `estimation/`, `interfaces/` (Gymnasium) and `experimental/c_export/`.
2. The catalog plants (6,369 lines) and the catalog skins (1,934 lines): which plants the
   courses, the research and the roadmap need, each plant's page against the textbook form,
   and the shapes each skin uses against graphics' proposed seven.

### B. Re-verify on today's `dev-alex` (two agents)

Adversarial: each claim is presumed wrong until reproduced.

1. **The numbers.** Re-run every round-1 `run_requirements.py` and every round-2 test script
   on today's `dev-alex`, the changed examples included. Recount every line figure with one
   stated counter. Each figure is marked measured, recounted, or estimate.
2. **The reasons.** For every one of round 2's verdicts: re-read the primary source it cites (the
   commit, the deleted plan doc, the ruling, the notebook, the jaxnet file, the class notes)
   and confirm or refute it. Look for the opposite error too: an "accretion" with a reason
   round 2 also missed, and a "real reason" that is in fact a convenience.

### C. Make the pieces work together (three agents)

The round-2 picks at the middle point, assembled in `cleanroom/integrated/`: the prototypes
swapped in together, not one at a time, so a script runs on the new core, simulator, judge,
planners and control at once, with today's minilink only for what no prototype covers
(written down as a list, which shrinks with each agent).

1. The spine: the core (the round-2 pick where the two core reviewers differ), simulation and
   the judge, joined; the examples and course notebooks that need only these run end to end.
2. The planners, trajectory optimization and control on that spine; every example and every
   course notebook runs.
3. Graphics on it, then the full sweep: the 14 examples, the 20 course notebooks, the 18
   tutorials (soft), jaxnet's demos and tests, the workbench prototypes; each against
   `dev-alex`, seeded, with the tolerance stated. Every failure is either fixed in the
   integrated prototype or recorded as a finding against a pick.

### D. Stress tests (two agents)

On the integrated prototype, against the constitution and RULES:

1. **The invariants and the numerics.**
   - The five contract invariants as tests: every object a System; purity on the equation
     paths; compositional closure (a diagram's `f` equals the hand-written equation, nested
     and multi-rate included); the continuous contract primary; everything that runs on JAX
     also runs with JAX blocked.
   - Every float leaf's `jax.grad` against a central difference, catalog-wide.
   - Batches (`vmap`) against loops; shared parameters at two paths; retraces counted on
     the number types a student passes.
   - The defects round 2 names, each reproduced as a test that fails on the pick it rules
     out.
2. **Speed and size.** On the examples' and course notebooks' hot paths: the integrated
   prototype against `dev-alex`, alternated, the median of N, warm and cold, with and without
   JAX; import time; the wheel's size.

### E. A blind readability review (one agent)

Pairs of the same equation path (a plant's `f`, a law, a planner's loop, a transcription's
defect, the simulator's step), today's and the prototype's, shown unlabeled and in random
order, judged against RULES §5, CONSTITUTION §1.2 and `planning/dynamic_programming/dp.py`.
The reviewer scores each and says which it would teach from. Where the prototype loses, that
is a finding.

### F. The consolidated proposal (two agents)

1. **The proposal.** One document, `cleanroom/FINAL.md`:
   - the recommended library, area by area: the shape, the public surface, what goes and what
     stays, each with its reason and its evidence;
   - the lines at each point of the spectrum, each figure marked measured, recounted or
     estimate;
   - the decisions in order, with their dependencies (what has to land together), what each
     costs the courses and the research users, and the migration order;
   - a risk register: what could still go wrong, how it would show, and the test that would
     catch it.
2. **A completeness critic**, briefed with the proposal and the plan only: what is claimed
   but unverified, which source was not read, which requirement was not run, which ruling
   is contradicted. What it finds is fixed in `FINAL.md` where the evidence exists, and
   listed as open where it does not.

## 2. What the agents weigh

As round 2 ([cleanroom-round2.md](cleanroom-round2.md) §2): the vision and the bar, the
rulings, the feature's history, the class notes (GRO860, GRO501, the robotics notes), the
maintainer's website, the courses, the research (workbench, jaxnet), pyro, minilink's own use,
the direction, rounds 1 and 2, and the tests. Each on its newest branch.

## 3. How it runs

As round 2:
- the branch `claude/cleanroom-run`, brought up to today's `dev-alex` first;
- each agent in its own worktree, writing only under `cleanroom/round3/<stage>/` (the
  integrated prototype under `cleanroom/integrated/`, written by stage C's agents in turn);
- a journal, a push at every milestone;
- reports returned in the agent's result and saved by the orchestrating session;
- the workflow resumes from its cache after a usage limit, and an hourly check-in
  relaunches it and saves the reports;
- the library, `dev-alex`, `dev`, `main` and every read-only repository are never touched.

Twelve agents, one at a time.
