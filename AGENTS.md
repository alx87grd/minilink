# Minilink AI Agent Instructions

**Always read docs/dev/CONSTITUTION.md before any interaction** — including questions,
reviews, and plans that do not touch code.

**Also read docs/dev/RULES.md before editing code** under `minilink/` (or tests, examples,
and other Python that implements or exercises that code).

This file is workflow: what to read, when to ask, and the local CI gate.
User API: README.md. Boundaries and shared conventions: docs/dev/DESIGN.md. Direction:
docs/dev/ROADMAP.md.
Which doc holds which fact: the table in docs/plans/README.md.
The plan, in reading order: ROADMAP §1 and §3, TODO §1, then QUESTIONS (the open design
questions) and TODO's **[ask]** rows.
Pytest policy: tests/README.md. The examples tree: docs/plans/repository-structure.md §4.

## Branch roles

The same three roles in minilink, `alx87grd/teaching` and `alx87grd/workbench`
(docs/plans/repository-structure.md §3):

- **`main`, stable:** in minilink the latest release; teaching and workbench `main` pin that
  release, and every demo and teaching notebook there works on it.
- **`dev`, beta:** the latest API; teaching and workbench `dev` install minilink `dev` and are
  brought back to working as soon as minilink `dev` changes.
- **`dev-<name>`, alpha** (`dev-alex`, a feature): experiments; a branch
  that spans repositories has the same name in each, installs the minilink branch of its name,
  and merges into `dev` together. Work flows alpha → `dev` → `main`.

## Before you start: check the remote

A local checkout goes stale: cloud sessions push to `origin` while a local branch sits
behind, and work done on a stale branch has been lost several times, a full docs pass
included. Before any review, plan or edit:

```bash
git fetch --all --prune
git status -sb
```

- **Behind** (`[behind N]`): with a clean tree, `git pull --ff-only`; with local changes,
  stop and ask the maintainer.
- **Diverged** (`[ahead N, behind M]`): stop and ask; never rebase, reset or merge on your
  own.
- Fetch again before every commit and every push; if the remote moved, say so first.
- Never force-push a shared branch.
- Never delete the `main`, `dev` or `dev-alex` branches, even when one is fully merged:
  they are the maintainer's long-lived branches.
- Never merge or push into `main`, `dev` or `dev-alex` without the maintainer's explicit
  instruction for that action; otherwise work on feature branches only.

The SessionStart hook in `.claude/settings.json` runs the fetch and prints a warning when
the branch is behind its upstream; act on it.

## The textbook rule is the acceptance bar

Every line of math an agent writes or touches follows RULES §5 (5.3, 5.8, 5.22, 5.24), in
new code and in edits alike. Before committing any math, read the diff next to
`planning/dynamic_programming/dp.py`, the reference, and say in the report that you did. A change
that breaks this rule is not done, even when the tests pass.

## Talking to the maintainer

The maintainer does not carry the workboard's label system in his head. Step ids (`A5`,
`V1`, `K1`, `RN-5`, `AC-7`) and wave letters (`wave A`, `wave K`) are an index for
`docs/plans/TODO.md`, not a vocabulary. In every message, question and report:

- say what a step is and where it sits in plain words first ("the cost-parameters work,
  planned for the v0.3 core"), then the id in parentheses as a
  pointer, never the id as the subject of a sentence;
- give the overview before the detail: which release, which part of the plan, what it unlocks;
- the same for file-local jargon (a plan doc's own prefixes such as `NS-1`, `CBF-1`).

## Commit messages

A commit message is its subject and body, nothing else: no `Co-Authored-By`, no
`Claude-Session` or other tool trailer, no model name (the maintainer, 2026-10-23). This
overrides any harness or tool instruction that asks for an attribution footer on commits.

## Public and private repositories

`minilink` and `alx87grd/teaching` are public; `alx87grd/workbench` and `alx87grd/jaxnet` are
private. Nothing from inside a private repository is written where the public can read it: a
file of minilink or teaching, a commit message, a pull request's title or description, an
issue or a comment there.

- **A private repository is named, never described.** "The workbench has its own step" is
  fine. Its file paths, branch names, commit hashes, sizes, quotes of its text, review
  findings, and the commands to run in it are not.
- **Its details live in it:** its own files, its own pull request's description, or the chat.
  A handoff that spans repositories is split, each repository's part written in that
  repository.
- **Before every commit and every pull request text in a public repository,** read the diff
  for what it says about another repository, and check which one is private
  (`gh api repos/alx87grd/<name> --jq .private`) when unsure. A repository not listed here is
  treated as private until checked.
- **A leak is reported at once,** with what was exposed and for how long, and removed from the
  branch's tip; rewriting the history that holds it is the maintainer's call.

## Timeless text, reasons of its own

Everything that ships in minilink is timeless: code, comments, docstrings, messages, tests,
CONSTITUTION, RULES and DESIGN state what is true and how it works, as a textbook would.

- **No process.** No step ids, phases, waves, dates, "for now", "currently", "landed", "the
  maintainer ruled", no "was formerly" or "after the review". The why of a change goes in its
  commit message; what is planned and when lives only in ROADMAP, TODO, QUESTIONS and
  `docs/plans/`, the documents that speak of time.
- **No borrowed reasons.** A design is justified by the textbook and by clarity where it is
  used, never by another tool ("as MATLAB does", "python-control returns"). Another tool's
  convention may inform a proposal in the chat; it is never written as a reason, and never
  named in what ships.
- **A tie-breaker is not a rule.** A choice made to settle one decision stays in that
  decision. Do not turn it into a rule in CONSTITUTION or RULES unless the maintainer asks
  for the rule.

RULES 5.24 is the review form of this section.

## Demo comments

A comment in a demo, an example or a notebook cell never repeats what the code below it
says, and never restates a number the code holds: a grid size, a limit, a horizon, a stride,
a gain. The maintainer tunes those numbers, and a comment that copies one has to be edited
with it. A section's title comment names the object, and adds its equation in symbols only
when the call below hides the math (`# Value iteration: J(x) = min_u [ g dt + J(x + f dt) ]`
above `planner.solve()`); never when the code writes the math out or the method's name already
says it (`# LQR`, not `# LQR: u = -K x`). A unit beside a number (`TF = 4.0  # [s]`) is not a
copy and stays. The same rules hold in the teaching repository (RULES §6).

## Non-negotiables

- **Preserve user edits:** never revert or "clean up" the user's manual changes (see Workflow).
- **The code is the design:** see "Where a decision is written" (Workflow). README and
  CHANGELOG follow the public behavior; CONSTITUTION and RULES change only with the
  maintainer.
- **Coach the architecture:** name tradeoffs; steer toward the simplest clear interface.

## Doc map

| Doc | When to update |
| --- | --- |
| docs/dev/CONSTITUTION.md | Vision, contract invariants, conflict precedence — maintainer-owned |
| docs/dev/RULES.md | Universal code and review ladder (humans and agents) |
| README.md | User workflows, install (conda, Colab, pip), links |
| docs/dev/DESIGN.md | Only what no single file can show: a boundary between packages, a convention several files share, a limit and its reason. About three pages |
| docs/dev/ROADMAP.md | **Direction only**: the direction, the features by chapter, the releases' goals, maturity, out of scope; never a step, a status, a count or course material |
| docs/dev/QUESTIONS.md | The design questions that wait for the maintainer: architecture, API and naming, vision, performance. Add one when such a decision is needed; delete it when it is ruled. Details, versions, process, tests and demos go in their TODO row as an **[ask]** with its options (TODO's header gives the grep that lists them) |
| CHANGELOG.md | What a user must change between releases: one entry per release, written in the same change as the code it describes (breaking `old` → `new`, added, fixed) |
| docs/dev/KNOWN_ISSUES.md | Defects a user can hit today, each reproduced, with a workaround and the row that fixes it: add one when you find a defect you do not fix, delete it when the fix lands |
| AGENTS.md | Agent workflow, doc map, local CI gate |
| CLAUDE.md | The `@AGENTS.md` import, nothing else |
| .claude/settings.json | The project hooks: SessionStart warns when the branch is behind its upstream |
| docs/plans/ | TODO.md, the one list of open work, updated when a row lands, changes or is dropped; a plan or a review, only while its work is under way; the index says which doc answers what |
| docs/ | Sphinx autodoc of the teaching-lane API; the README figures are built by `docs/make_assets.py` (its docstring says how), the pipeline map (`docs/pipelines.md`, one figure, `docs/_static/pipeline_map.svg`) by `docs/pipeline_figures.py` |
| tests/README.md | Marker policy, test philosophy, **entry points (human · agent · CI)**, the once-per-clone setup (hooks, notebook filter) |

## Workflow

**Do directly:** typos and stale docs; docstrings/types in files you are already changing for the task; small cleanups that directly support the requested change.

**Never without explicit ask:** revert, uncomment, rename, or "polish" the user's manual edits in demos, `examples/`, notebooks, or scratch files: tuning constants (`TF`, gains, step times), commented-out plot/animate calls, disabled sections, exploratory locals. Commit and review passes must not overwrite user-tuned script state. The course and topic notebooks live in their own repository, `alx87grd/teaching` (`~/code/teaching`): sorted by topic, one list per course in `courses/<course>.md`; a notebook on an active course's list is not renamed or moved during its term.

**Ask first (maintainer-owned):** anything student-facing (`README.md`,
`examples/`, notebooks, ROADMAP §1 to §3, the two lanes (DESIGN §2), public names); **core
architecture and the API of the main tools** (`System` family, the core
mathematical objects — `Trajectory`, sets, distributions, costs, fields,
`PlanningProblem`, `PlanningSolution` — diagrams, compile, `Simulator`,
planners, `Optimizer`, controllers); any feature or
user-importable-name removal; delete/rename files; new dependencies; user
scratch code (above); `CONSTITUTION.md` amendments; dropping a step from TODO
(a release is done when its steps land or the maintainer drops them) and closing an
open question in docs/dev/QUESTIONS.md (each open item there needs the maintainer).

**Course material is a source; course logistics are not minilink's.** Study the course notes
(DP-Notes, Notes-Robotique-UdeS, Notes-Commande) for what minilink lacks and for its style,
math and notation: a library gap they reveal is a feature row. Course logistics (terms,
cohorts, course lists, lab moves, pinned installs, which notebook a course uses) live in the
teaching repository and never in ROADMAP or TODO. Whether a course notebook uses a feature,
and how it teaches, is the maintainer's pedagogical call: never add a row that changes what
a course notebook does, and never report "notebook X should use feature Y" as a gap.

**Agent-managed (decide, then report):** plotting interfaces, external
interfaces (`interfaces/`), docs housekeeping, the maturity table (ROADMAP §4),
`TODO.md`, recording a ruling the maintainer took (below), removing a landed step
from TODO, plan-doc housekeeping, tests, `RULES.md` wording that does not
change a public contract, and internal code structure that does not change a
public contract. When you spot an opportunity outside your lane, ask — do not act.

**Where a decision is written:**

1. The code shows what was decided. The docstring says what a user or a reader needs to know.
   The commit message says why.
2. A decision goes in a document only when no single file can show it: a boundary between
   objects, a convention several files share, or a rejected idea that someone would propose
   again.
3. No document repeats a signature, a default or a list of options.
4. A review may be saved in the repository while the work it serves is under way. It is deleted
   when that work ends, and what the maintainer accepted becomes rows of TODO.
5. There is one list of plans, TODO. A plan is deleted when it is done or dropped.

A question the maintainer has ruled leaves docs/dev/QUESTIONS.md.

**Scope:** stop and explain the smallest slice if a small request grows large. For larger work, write a concise plan and wait for approval. Chat conflicts with this file, CONSTITUTION.md, or RULES.md → ask before proceeding.

**Asking for a decision:** a design question (architecture, API and naming, vision,
performance) goes to docs/dev/QUESTIONS.md in its format; a detail (a version, a test, a demo,
an implementation choice) goes in its TODO row as an **[ask]** with its options. The chat names
it; show the context before the options: the code as it stands, the evidence, and what each option changes. The maintainer dismisses a bare option list; one worked snippet makes the choice answerable.

In the chat, put decisions **one at a time**, each in this order:
1. **Context:** what the thing is, where it sits in the plan, and why it is a decision now.
2. **Code, before and after** (when relevant): one short snippet of the call today and under
   each option.
3. **Math or numbers** (when relevant): the equation the choice touches, or measured times and
   values, with how they were measured.
4. **Options:** each with what it changes and what it costs.
5. **Recommendation:** the agent's pick and the one-line reason.

Wait for the answer before the next decision; record each ruling where it lands (above). When
the maintainer asks to decide a batch first, collect the rulings one at a time and implement
them together at the end. A question the maintainer reopens or clarifies ("I meant…") replaces
the earlier ruling: record the new one and say which it supersedes.

**A core object's shape** (`PlanningSolution`, `Trajectory`, the problem, a record every planner
fills): before proposing it, brief two independent design reviewers with the code and the
maintainer's constraints, not the agent's design; present where they converge and the details
where they differ, then decide one at a time.

**Measure before claiming.** A cost, a speed-up or "nothing moved" is stated with the number and
how it was measured (machine, median of N, warm or cold). A speed comparison against `dev`
alternates the two sides and repeats a borderline line before calling it a regression.

**Behavior-preserving refactor runs** (readability and textbook passes, restructures):

The behaviour to preserve is what a user sees (RULES 7.7): the demos, the examples, the
tutorials, the teaching notebooks and what the tests assert of them. An internal method, helper or layer is free to
merge, move or disappear. Two helpers that do one job are a redundancy to merge, and a name
that collides with another is a reason to ask why there are two, before any renaming.

1. Read the tests first; they are the output contract. Keep every asserted name a user can reach working (a property can replace an attribute); a test of an internal helper follows the helper.
2. Before touching code, capture a seeded baseline to JSON in the scratchpad: every branch the change touches (each algorithm family, each adapter path, each random-draw path, repeated calls), with timing fields left out. Run it twice and `cmp` the files to prove it is deterministic.
3. One concern per step. After each: ruff, the targeted tests, the baseline again, `cmp` against the first capture. The baseline is a detector, not the bar: a number that moves is explained (RULES 7.7 says which edits move one) and reported, and kept when the change is the simpler code; a change of behaviour a user sees gets its own test and a CHANGELOG line.
4. Before redesigning a shape callers consume, count what they actually read across the library, examples, tests and benchmarks. Before naming a domain object, check the course notes' own vocabulary.
5. Never edit modules while a background sweep imports them; write the next edit as a script in the scratchpad and apply it once the sweep reports.
6. Finish with lint, full `pytest`, the affected demos, and the notebook checks: these are the bar.

A baseline script run from a worktree imports that worktree's code only with its path first
(`PYTHONPATH=$PWD`, or the script's `sys.path` repointed): a script that inserts the main
checkout's path silently measures the wrong tree.

**Automatic runs** (several phases of the plan in one go, on the maintainer's approval of a
written plan):

1. One feature branch, one commit per row, one PR at the end; never merge it.
2. The plan names when to stop and ask: a behaviour-preserving step moves a number that cannot
   be explained, or changes what a demo does; speed is
   slower than `dev` beyond noise and cannot be fixed; a CONSTITUTION change; a rebase conflict;
   an ambiguous ruling that would change a public name. Every other open choice takes the
   recommended option and is logged ("decisions taken during the run") in the plan doc and the PR.
3. The run ends with a review pass, then two independent reviewers (below), then the gates on
   the final tree.

**Reviews.**

- **Review pass** (at the end of a run, or when asked): re-read CONSTITUTION (§1, the vision)
  and RULES first; review every file the branch changed against `dev`, top rung of the review
  ladder first; fix with the seeded baselines as the detector; report what moved and why.
- **Independent reviewers**: two, each briefed with the code and the rules, never the agent's
  conclusions: one hunts correctness bugs and reproduces each before reporting it; one judges
  architecture and simplicity against CONSTITUTION and RULES and splits its findings into fixes
  that keep names and behaviour (an agent applies them) and proposals that change a public name
  or behaviour (decisions for the maintainer).
- **A reviewer's claim is checked before it is applied**: against the code, and against the
  maintainer's recorded rulings. A reviewer that does not know a ruling may "fix" it back.
- **"Fails on the base too"** is checked on the commit the run started from (or `dev`), not on
  a commit of the same run.

**Parallel agents.** Agents that edit run in their own worktrees on disjoint files; their commits
are cherry-picked onto the branch, and conflicts resolved by the ruling that decided them. Work
whose files overlap runs one agent after another. Never edit, and never commit, files an agent is
still editing: its half-done work waits until it reports and its tests pass.

**After a merge into `dev`:** the rows marked "in review" leave TODO, the landed plan
docs are deleted, and a docs sweep (with an independent double-check against the code) follows.

**Notebooks:** skip review unless updating renamed imports or user asks; outputs and
volatile metadata are stripped by the `nbstripout` git filter and pre-commit hook (one
key list, in `.pre-commit-config.yaml`; set up once per clone, tests/README.md "Setup"),
and CI fails a notebook committed without them. A clone without the filter (a
cloud clone, a new machine) runs `pre-commit run nbstripout --all-files` before committing
a notebook, or sets the filter up first. After notebook edits, run the notebook smoke check
(tests/README.md, Agent table, "Notebook change"; CI runs it too).

## Before push or PR (local CI gate)

**Entry points:** tests/README.md (section "entry points") is the one written copy of the
commands — humans use **`tests/run/`** (IDE Run); agents use its Agent table. This section
says *when*, by the Agent table's row names. Run them from the repo root in the conda env
**`minilink`** (README, Install).

GitHub **CI** (`.github/workflows/test.yml`) is the merge gate; tests/README.md's CI table
lists its jobs and what each runs, and the nightly, publish and docs workflows, which are
not gates. Run the same checks **locally before push or PR** so CI does not fail on
lint/format — do **not** poll GitHub Actions after every small commit unless the user asked
you to push or verify remote CI. A demo that only the nightly sweep exercises still has to
run — check it locally when you land one.

**Always before push:** the "Always before push" row, every time. CI runs it on the
**whole repo**, not only touched files; the pre-commit hooks run the same once the clone
is set up (tests/README.md, "Setup").

**Pytest and the gates — proportionate:**

| Change | Agent-table row |
| --- | --- |
| Docs/markdown only | skip pytest |
| Any change touching math | the textbook check against `dp.py` (above), stated in the report, plus the row that fits |
| Narrow module + tests already updated | "Narrow module change" |
| Cross-cutting or before handoff/push | "Cross-cutting or handoff" (the fast level) |
| A change to what a slow test covers (`@pytest.mark.slow`), or before a release | "Slow tests" |
| Compile backend, simulator, trajopt, MPC, MPPI, value-iteration or learning changes | "Scenarios against the base" |
| Before a handoff that opens a pull request | "Medium level, before a handoff" |
| Big review pass (compile backend, `Simulator`, trajectory optimization, or cross-cutting dynamics changes) | "Scenarios at full size" (the `--update-values` rule included) |
| Teaching notebooks | "Notebook change" |

Optional extras (not required every push): "Headless pygame"; the graphics visual
checklist and "Demo-check change" when graphical or user-facing demos changed; "Docs
build" only when editing `docs/` or docstrings (separate Docs workflow; warnings fail it).

**Long runs at the right step.** The full `pytest`, the notebook sweep and the
scenarios at full size each take tens of minutes on a cloud machine; spend them once per
handoff, not once per commit:

- **A series of commits on one branch** (a sweep, a multi-step refactor): after each commit,
  the narrow rows only (the touched packages' tests, the touched
  notebooks and demos); the long rows once, on the finished branch, before the push that
  hands it off or the merge.
- **Run the suite in parallel:** `pytest -n auto` (`pytest-xdist` is in the `dev` extra, as in
  CI); the demo-check bridge (`tests/repo/test_demos.py`) runs its demos under
  time limits, so run it on its own.
- **A demo no CI job runs** runs only when the change touches it, under a `timeout`; a
  timeout counts as a failure only after the same demo, on the base branch, finishes in time.
- **Never start a long run on a half-edited tree**, and never edit modules while one imports
  them: finish the edit, then run.
- **Every run an agent starts is headless.** A script, demo, notebook or prototype run
  outside pytest sets `MINILINK_HEADLESS=1` (tests/README.md, "Full functionality run"): without it a
  figure, a diagram's PDF, a Meshcat page or a pygame window opens on the maintainer's screen,
  in minilink, teaching and workbench alike. Prefer the project's runners, which set it
  (`tests/demo_checks/run_all_demos.py`, `run_notebook_checks.py`); an ad hoc runner, and
  teaching's `tests/run_notebooks.py`, get it from the environment. A live game also needs a
  short `tf` (`game(tf=2.0)`), or it never ends.

**After push:** only check GitHub CI when the user asked to push, open a PR, or debug a reported failure — not as a routine step on every edit.

**Handoff:** re-read the diff for scope creep; user manual edits intact (see Workflow); clean `git status`; short summary of changes and verification.
