# The core simplification: the follow-up run

The second opinion on the overnight run ([core-simplification-run.md](core-simplification-run.md))
kept the branch whole. The maintainer then ruled, one at a time (2026-12-08), on three
changes of that run that traded one form for another, and on the eleven decisions its
checklist left waiting (its §8.1). Each ruling below is a section; "The automatic run", at
the end, is the order they land in, the gates and when a step stops.

The rules of the first run hold: one commit per step, byte-identical against the seeded
capture (`benchmarks/manual/core_capture.py`) unless a step lists the numbers it moves, no
slower than the branch's tip, every run headless, and the textbook check against
`planning/dynamic_programming/dp.py` for every step that touches math.

## 1. Value iteration's tables: split by backend

**Ruling.** The NumPy loops are written out where they were; the JAX side keeps one chunked
builder.

- **Changes:**
  - `terminal_cost`, `running_cost_table` (`dp.py`) and the successor table
    (`discretizer.py`) show their NumPy loops again, "for all state nodes, for all control
    actions", as on `dev`.
  - The JAX tables keep one chunked `vmap` builder for the three of them (today's
    `fill_by_chunks`), under a plain name, as machinery.
  - `pair_table`, its `xp` switch, `fill_by_loop` and the `like` templates of the NumPy side
    leave.
- **Stays:** `backward_step_loop`; every option of the planner; the masked backup; the one
  out-of-bound branch.
- **Why:** the duplicated JAX chunk loop (three copies of about 60 lines) was accidental and
  is machinery; the NumPy loop is the textbook on the page, and hiding it behind a callback
  saved few lines.
- **Bar:** the value-iteration capture byte-identical on both backends, every table and
  chunk path. About +40 lines against the branch, about −80 against `dev`.

## 2. The evaluators: one class per kind, under the two base names

**Ruling.** The maintainer's first design returns: a class per kind of system, no
`if self.plan is None` switch. The two names `compile` returns stay as the bases.

```
FlowEvaluator            the step model on f: step, rollout, rollout_batch
├── DynamicEvaluator     a leaf: its own f and ports
├── StaticEvaluator      a static block: outputs alone
└── DiagramEvaluator     a flow diagram: the plan's signal sweep

StepEvaluator            a leaf step system
└── StepDiagramEvaluator a tick or sampled diagram
```

- **Changes:**
  - Each of the 11 switch sites (6 in `evaluators/flow.py`, 5 in `evaluators/discrete.py`)
    is split: each half moves to its class. `init_leaf` and `init_diagram` become the
    constructors.
  - The `absent` list and its check in `CompiledMethod.__get__` leave: a static block's
    class has no `f`, `step` or `rollout` to mark.
  - `require_params`' `self.plan is not None` test leaves with the switch.
  - `compile()` picks the class by the system's type.
- **Stays:**
  - the tick-diagram and sampled-diagram evaluators as one class (the run's real
    deduplication), and the one step plan;
  - the four changes built on the merged files: the read-only `layout`,
    `rollout(running_cost=)`, the removed forwarders, the Jacobian helpers' plain names;
  - `isinstance(ev, FlowEvaluator)` and `isinstance(ev, StepEvaluator)` for every evaluator
    of that time model, so the tests and DESIGN hold as written; DESIGN and CHANGELOG gain
    the subclass names.
- **Not a revert:** `git revert` of the merge commit does not apply over the four later
  changes; the split is written by hand.
- **Bar:** byte-identical: the seeded capture, and the A/B of the merge commit on both
  backends (a leaf, a static block, a PID loop, a nested diagram: `f`, outputs, signals,
  rollout with a record, the running cost, Jacobians, families, parameters). About the same
  line count as the branch.

## 3. The three mixins: two stay, the fastest mode moves to `System`

**Ruling.** `InspectDisplayMixin` (the display triple of the six abstract bases) and
`IntersectionMixin` (the two intersections' four shared members) stay. `FastestModeMixin`
leaves: `System` owns the pair, and a plant states its physics alone.

```python
class Pendulum(MechanicalSystem):

    def fastest_mode(self) -> float:
        """The time constant of the swing about the hanging rest, in seconds."""
```

- **Changes:**
  - `System` holds the `solver_info` property pair (the getter writes `fastest_mode()` into
    `smallest_time_constant`, the setter keeps the plant's own hints) and a default
    `fastest_mode()` that returns the stored hint.
  - `Pendulum`, `CartPole`, `DynamicBicycle` and `SuspensionCar3D` lose the mixin from
    their header and keep their `fastest_mode()`.
  - `FastestModeMixin` leaves `core/system.py`.
- **Stays:** the hint's meaning and the automatic step rule; the nine classes that compute
  their hints their own way keep their own property pair (`blocks/basic.py`,
  `blocks/sources.py`, `state_space.py`, `wiring.py`, `sampled_system.py`, `observer.py`,
  `modelbased.py`, `stochastic.py`, `siso.py`).
- **Why:** of the three mixins it is the only one in a file a student reads as the model of
  a plant; with the pair on the base, the plant overrides `fastest_mode()` as it overrides
  `f` or `h`.
- **Bar:** byte-identical; `solver_info` of every catalog plant and block read before and
  after (the dict's content and key order), and the automatic step of each.
- **[ask]** Do the nine other pairs follow, each as a `fastest_mode()` override where its
  hint is the smallest time constant alone? Not part of this step.

## 4. The judge's step: the automatic step for every answer, and a plant that says it has no dynamics

The first of the overnight run's waiting decisions (its §8.1, item 1). Two rulings, landed
together: the second removes the cost that made the run revert the first.

### 4.1 One rule for the judge

**Ruling.** With `dt` omitted, `problem.evaluate` and `problem.compare` run a continuous
loop on the simulator's automatic step, a block and a planner's solution alike. A given `dt`
and a sampled loop's own clock are kept.

- **Changes:** the special case for a solution leaves `planning/evaluator.py` (`step_of`
  reading `solution.dt`); the docstrings of `evaluate`, `compare`, `PlanningSolution.dt`
  and the trajectory planner's `solve` say the one rule.
- **Not chosen:** a required `dt` (about three quarters of the calls in the tutorials, the
  examples and the tests omit it, and `problem.evaluate(planner.solve())` is the one-line
  form); the finer of the two steps; the finer step only for a plant that declares a time
  constant.
- **Numbers that move, on purpose:** the default J of every planner's answer scored without
  a `dt`. The run lists each before and after (the tests, the tutorials' tables, the seeded
  capture's `compare_planners` and `evaluate` cases) and re-pins the capture. From the
  overnight run: the pendulum swing-up's J 439.7 → 393.7.

### 4.2 A plant with no dynamics says so

**Ruling.** The default of a plant that says nothing stays 1 ms (`Δt = 0.1 τ_min`, so
0.1 ms): slow and safe for a plant nobody described. A plant that declares an infinite time
constant has no dynamics of its own, and takes a coarser step of its own.

- **Changes:**
  - `automatic_step_of` (`core/system.py`): an infinite `smallest_time_constant` no longer
    falls back to the 1 ms default; it takes the step of a plant with no dynamics.
  - The plants whose `f` has no mode declare it, `fastest_mode()` returning `inf` (step 3):
    the kinematic models and the integrators (`HolonomicMobileRobot`, `KinematicBicycle`,
    `UdeSRacecar`, `DoubleIntegrator`, `TripleIntegrator`, `SpeedControlledDrone2D`,
    `ConstantSpeedHelicopterTunnel`). Chosen by their physics, each checked by the run:
    `FiveLinkManipulator` and `LongitudinalSlipCar` read an all-zero spectrum at their
    nominal point only, and are not on the list without that check.
  - `FloatingSingleMass` already declares `inf`: its automatic step moves with the rule.
- **[ask]** The step of a plant with no dynamics: 10 ms recommended (the holonomic robot's
  RRT path, tens of seconds long, is scored in thousands of steps, not hundreds of
  thousands).
- **Later, optional:** the plants on the default whose fastest mode is ordinary
  (`Acrobot`, `DoublePendulum`, the rotating cart-poles, the one- and three-link
  manipulators, `MountainCar`, `QuarterCar`, `VanDerPol`, the boats, drones, rocket and
  planes) each declare their `fastest_mode()`. Estimated from the linearization at the
  nominal point: 0.17 s and slower. `TwoLinkManipulator` and `UR5Manipulator` read 2 to 3 ms
  there: the 1 ms default is right for them.
- **Evidence:** of the 50 catalog plants built with no argument, 21 declare a time constant
  and 29 are on the default; the overnight run measured the holonomic robot's RRT path
  scored in 0.034 s on its own step and 15 s on 0.1 ms, for J 94.195 → 93.897.
- **Bar:** an intended change of numbers: the automatic step of each plant that declares
  `inf`, before and after; every other plant's step unchanged; the holonomic robot's path
  scored in well under a second.

## 5. One judge, and a run that is not finite reports −inf margins

The second waiting decision (the overnight run's §8.1, item 2).

**Ruling.** The step judge (`step_evaluation`, `planning/step_model.py`) is scored by the
continuous one (`score_run`, `planning/evaluation.py`, renamed by step 6), and the one judge
reports `−inf` for both margins of a run that is not finite.

- **Changes:**
  - `step_evaluation` builds its rows through the one judge (the overnight run's kept
    patch); a flag says the running cost already holds the terminal `γᴺ h`.
  - In the one judge, after the margins are computed on the safe zeros:
    `feasibility_margin = where(finite, feasibility_margin, −inf)`, and the same for
    `reachability_margin`. The replacement is on the output, so the function still traces
    under JAX.
- **Numbers that move:** a continuous run that is not finite reports `−inf` where it
  reported the zero state's margins (the overnight run's example: 3.0 and 1.0). Nothing else:
  `failed`, `reached` and `J` are the same on both sides, a step run's margins are `−inf` as
  today, and every finite run is byte-identical (`rtol 1e-12` on the step side if the sum's
  order moves a bit, said in the commit).
- **Test:** a diverging run on each side, its two margins `−inf`, `failed`, not `reached`,
  `J` the cost bound plus the failure cost.

## 6. Vocabulary: a run is a trajectory, a score is an evaluation

**Ruling.** As a noun for what a simulation returns, "run" is not the textbook's word: it is
a trajectory (RULES 2.5 says so already). "Score" doubles a word the library owns:
`problem.evaluate` returns an `Evaluation`.

| Today | Becomes |
| --- | --- |
| `score_run(problem, traj)` | `evaluate_trajectory(problem, traj)` |
| `score_runs`, `score_runs_jax`, `score_runs_numpy` | `evaluate_trajectories`, with its two forms |
| `plant_run_of`, `plain_plant_run_of`, `controller_run_of`, `step_run_of`, `drawn_runs_of`, `subsystem_run`, `one_run_of` | the same names on `trajectory` / `trajectories` |
| `require_one_run`, `require_one_run_axis` | on `trajectory` |
| the shape `(n_runs,)` of `Evaluation`, the local `n_runs` | `(n_trials,)`, `n_trials` (RULES 2.7's word for the count) |
| `nominal_score_of`, `score_entries` | `nominal_evaluation_of`, `evaluate_entries` |
| `scored_trajectory` (the cost shortcuts' helper) | a name without "scored", chosen by the run |
| `ProblemEvaluator.score` | a name on `evaluate`, chosen by the run |

- **Scope:** the names (functions, arguments, attributes, about 30). In docstrings and
  comments, the noun in the files the step touches; the verb in a sentence ("run the
  simulation") is plain English and stays. No blind sweep of the 700 occurrences.
- **Locked:** "score" and the noun "run" join the retired words of
  `tests/unittest/test_vocabulary.py`, and RULES 2.7 gains their line.
- **Its own commit,** apart from step 5: byte-identical, the tests that import the old names
  (`test_engine.py`, `test_last_answer.py`, `test_vocabulary.py`) and DESIGN's two lines
  follow. No tutorial, example or README names them.
- **[ask]** The method names where "run" is the verb (`ProblemEvaluator.run`,
  `run_on_the_clock`, `run_ticks`, `run_dense`, `stepped_run`): the textbook verb is
  "simulate". Not part of this step.

## 7. Multiple shooting: one row order on both backends

The third waiting decision (the overnight run's §8.1, item 3).

**Ruling.** The defects `(n, N)` become the program's equality rows state by state,
`d.reshape(-1)`, on NumPy as on JAX and as in collocation.

- **Changes:** `MultipleShootingTranscription.defect_rows` loses its `array_module(d) is np`
  branch; the one-line method, now the same in both transcriptions, moves to their shared
  base and the two copies leave.
- **Numbers that move, on purpose:** NumPy multiple-shooting plans, at the solver's
  round-off: on the pendulum the same 23 iterations, J by 8e-11 relative, the plan's samples
  by up to 5e-5 relative (the overnight run's measure). The seeded capture's NumPy
  multiple-shooting case is re-pinned; JAX and collocation are byte-identical.
- **Bar:** `tests/unittest/test_transcriptions.py` (NumPy equals JAX, multiple shooting
  equals single shooting, the three converge) passes unchanged.

## 8. The continuous plan stays one level deep

The fourth waiting decision (the overnight run's §8.1, item 4).

**Ruling.** A flow diagram's plan is not walked by path: a nested diagram stays one block of
its parent's plan. Two plan builders remain, one per time model.

- **Why:** the continuous `compile()` is not complicated for symmetry with the step side
  (CONSTITUTION §5, rank 3); `flatten_diagram(diagram)` is the tool for a flat flow diagram;
  flattening would rename the internal signal keys that linearization, the wire Jacobians,
  `record=` and the live plot read, with no user asking for it.
- **Changes:** none. The overnight plan's line "one plan builder walks nested diagrams by
  path" holds for the step plan alone; DESIGN says so already.

## 9. A sampled loop's first call does not import SciPy

Found by the timing of the branch on the maintainer's machine (2026-12-08).

- **Defect:** the first call of a sampled loop on NumPy takes 0.27 s on the branch against
  0.03 s on `dev`, once per process: `simulation/discrete/step_runs.py` imports
  `clock_runner.py`, which imports `scipy.integrate` at its top, so a loop that integrates
  its plant with a fixed-step formula pays SciPy's import. The second call is the same on
  both (0.02 s).
- **Fix:** `scipy.integrate` is imported where the host runner calls it.
- **Bar:** the seeded capture byte-identical; `core_speed.py --cases sampled_loops` cold
  back to `dev`'s (0.30 s against 0.46 s, median of 7).

## 10. RRT keeps a state-dependent input set

The fifth waiting decision (the overnight run's §8.1, item 5).

**Ruling.** The overnight plan's step "RRT refuses a state-dependent input set with a
`TypeError`" is withdrawn: there is nothing to refuse. RRT draws its motion primitives from
the set's bounding box and tests every sample of an edge in `U(x)`
(`edge_is_free`), two tests build it on such a set, and a set with no bounding box is
refused already.

- **Changes:** none.
- **The failure that exists** is another one and keeps its home: a search whose result is
  the root alone cannot be scored (KNOWN_ISSUES, with its TODO row).

## 11. RRT's record: `J`, the path's full cost

The sixth waiting decision (the overnight run's §8.1, item 6).

**Ruling.** The branch stands: `record.path_length` is the tree's edge lengths, and
`record.J` is the path's cost on the problem, the running cost and the terminal cost, `NaN`
without a cost or for the root alone. It supersedes the overnight plan's wording
(`record.cost`, the running cost alone): RULES 2.7 names a record's cost by its quantity,
a search's path on the problem is `J` as on every planner's record, and `cost` for a scalar
is a retired word.

- **Changes:** none.

## 12. The step evaluator's rollout takes the cost and the record as arguments

The seventh waiting decision (the overnight run's §8.1, item 7, and the first proposal of
its item 10).

**Ruling.** As on the flow evaluator, the running cost and the recorded signals are
arguments of the one per-tick `rollout`; the dense run keeps its own verb, since it returns
another grid and another shape.

```python
StepEvaluator.rollout(x0, u_seq=None, params=None, *, n_steps=None, t0=0.0,
                      running_cost=None, record=())
StepEvaluator.rollout_dense(...)
```

- **Changes:**
  - `rollout` gains `record=`; with `running_cost=` it returns each tick's recorded signals
    from the cost's own pass, as `cost_rollout(signals=True)` does today.
  - `rollout_with_cost` leaves; its one caller, the problem evaluator, calls
    `ev.rollout(..., running_cost=rate, record=...)`.
  - `cost_rollout` stays as the body behind the argument (the augmented state
    `z = [x; C]`), called by `rollout` alone; its `signals=` flag becomes the record.
- **To check in the step:** today's `signals=True` returns the whole signal buffer, and
  `record=` on the flow side takes signal names. The judge reads its signals through the
  layout: it names what it needs, or asks for all of them in the form the flow evaluator
  already takes.
- **Not chosen:** one method with `dense=`, a flag that changes the shape of the answer;
  one argument order on both evaluators (the flow one takes `dt` and a solver, the step one
  has neither).
- **Bar:** byte-identical; it is the same one pass.

## 13. Six small leftovers

The ninth waiting decision (the overnight run's §8.1, item 9); its item 8, `pair_table`, is
step 1.

| Leftover | Ruling |
| --- | --- |
| `stage_cost_at` on the sampled cost | **Leaves.** `c(x, u, k)`, the textbook name, calls `stage_cost_law(t_k)(x, u)`; the chain `c` → `stage_cost_at` → `stage_cost_law` loses its middle link. Tutorial `core/04`'s table loses its row; one CHANGELOG line. |
| `RealtimeSimulator(max_steps=)` and `.last_traj` | Stay: `last_traj` is the one last answer of RULES 2.4, `max_steps` bounds a live session by frames. |
| The two intersections' identical `__init__` | Stay apart: their parameter descriptors differ. |
| `compile_program_evaluator` as a function | Stays: the optimizer's counterpart of `compile()`. |
| `DigitalSystem(pid, 0.01)` is named `Discretized(PID)` | **Fixed:** a law built directly is named as `pid % 0.01` is, `PID % 0.01`. A display name; no number moves. |
| A plant nested in a box on a finer base clock is integrated on that clock (it was refused) | Accepted, with one test that pins it. |

## 14. Four housekeeping changes from the overnight run's last review

From the tenth waiting decision (the overnight run's §8.1, item 10). One commit each,
byte-identical, no number and no behaviour moves.

| Today | Becomes |
| --- | --- |
| `_USER_SOLVER_MODES` (`simulation/simulator.py`), imported by `planning/evaluator.py` and a test | `SOLVER_PRESETS`: a table read across packages carries no underscore |
| `MathematicalProgramEvaluator.call` (no caller), and three ways to a decision vector (`vector`, the `decision_vector` method, the `decision_vector` function) | `call` leaves; one way to a decision vector stays |
| `decision_bounds(problem, *, boxes_only=False)`, whose one call passes `True` | the option leaves; the bounds are a true box's, as that call asks today |
| `core/assembly.py` imports `costs.unique_term_id` as `unique_id` | one helper, `unique_id`, beside the wiring; `core/costs.py` imports it |

## A rule of this run: a tutorial follows the API

A name listed or used in `tutorials/` is not thereby a name to keep (the maintainer,
2026-12-08). A step judges a name by its callers in the library and by the textbook's
vocabulary; when a name leaves or changes, its tutorial is edited in the same commit.

## 15. Trajectory optimization's read-back on the program's own rollout

From the tenth waiting decision (the overnight run's §8.1, item 10): three of its
proposals, one step.

**Ruling.** The trajectory a transcription hands back is read from the program it solved.

- **Changes:**
  - Single shooting's `reconstruct_result` rolls the optimized inputs out with the
    program's own rollout (the one `J` is computed on); `make_rollout` and `rollout_loop`
    leave (about 50 lines). `x_{k+1} = RK4(x_k, u_k, u_{k+1})` is then written once.
  - `dynamics=` has one meaning on a transcription, the plant's `f(x, u, t, plant)`, in
    `transcribe` and in `reconstruct_result` (which reads the state rates `ẋ_k` of its
    record with it); the bound form `(x, u, t)` leaves the signature.
  - `reconstruct_result(params=)` leaves: no caller passes it.
- **Numbers that move, on purpose:** NumPy single shooting's returned states, at round-off
  (the read-back went through the compiled plant's rollout); JAX is byte-identical. Bar:
  `rtol 1e-9` on the returned trajectory, the NumPy capture re-pinned with step 7's.
- **Textbook check** against `dp.py` (RULES §5): the step touches the rollout's equation.

## 16. Three proposals of the last review, left as they are

From the tenth waiting decision (the overnight run's §8.1, item 10). No change; the reason
of each, so it is not proposed again.

- **The two builders of a sampled loop's `{substeps, solver}`** (`plant_knobs_of` in
  `planning/evaluator.py`, `stepped_run` in `simulation/discrete/step_runs.py`) do not
  disagree: one writes the default solver as `None`, the other as `"rk4"`, and the compile
  reads `None` as `"rk4"`. Two five-line functions with different inputs; merging them
  would make planning import a simulation helper.
- **The default `record="plant"`** finds the plant by the reserved name on a flow diagram
  and by its type on a sampled loop, by design (`core/roles.py`): in a flow diagram any
  block could be the plant, in a sampled loop it is the one continuous block.
- **One loop-or-scan helper** for the compiled stepping, the transcription's scan and the
  first-order loop: they carry different things (recorded signals, a map over knots, a
  stop on a tolerance); one helper would couple three packages for a few lines.

## 17. The graphics package: a read-only review, after this run merges

The eleventh waiting decision (the overnight run's §8.1, item 11).

**Ruling.** Not part of this run. Once the core follow-up is merged, one or two read-only
reviewers look at `minilink/graphical/` (17 % of the library, untouched by the overnight
run) for the one pattern that paid off on the core: the same thing written twice for two
backends, and dead code. The maintainer rules on their findings before any edit. A figure
has no seeded capture: a graphics run needs its own bar (the visual checklist).

## 18. JAX value iteration disagrees with the loop at the edge of the feasible set

Found by the full test suite on the maintainer's machine (2026-12-08, Apple M4 Max,
`jax 0.10.2`, `jaxlib 0.10.1`, `numpy 2.5.0`): 3307 passed, 1 failed, the demo-check bridge
left out.

- **The red test:**
  `tests/unittest/test_dynamic_programming.py::test_the_jax_backup_is_the_loop_written_out_at_the_edge_of_the_feasible_set`,
  every time, alone, with its file, in parallel, and with `JAX_ENABLE_X64=1`. The overnight
  run reports it green on its cloud machine.
- **What is known:**
  - It is red from the commit that added it (`56b69a98`, the defect fix), not from the
    restructure: the defect-fix prefix `132825d3` and the tip `a4f3e229` give the same
    numbers.
  - On the edge problem (a 15 × 15 grid, 5 actions, `dt = 0.1`), the JAX solve and the loop
    agree on every node after 1 sweep, differ on 3 of 225 after 2, on 152 after 30 (the
    cost-to-go by up to a factor of 420). The NumPy table and the loop agree to the bit.
  - The successor and admissibility tables are not the cause: `compute_transition` on
    NumPy and on JAX gives the same `x_next` to the bit and the same two masks.
- **The cause:** the JAX tables tested "the successor is on the grid" a second time, on
  the fractional index, `(x⁺ − x_lb) / Δx ≤ shape − 1`. A successor exactly on the grid's
  upper edge reads an index one rounding above the last node: the pair is admissible by
  the grid's own test (`x_next_ok`), and its arrival cost was zeroed. Seven pairs at three
  nodes on the edge problem; the too-cheap values then spread one step per sweep.
- **The fix:** the second mask leaves `dp_jax.py`. An admissible pair's successor is on the
  grid by the grid's test, and the backup does not read the arrival of the others. The
  seeded capture's value-iteration and planner-comparison cases are byte-identical: none
  of their successors lands on the upper edge.

## 19. The three slowdowns the overnight run measured on its cloud machine

From the overnight branch's last commit (`2963bb60`, its plan's verification): its A/B
against `dev` on a four-core cloud machine, the two sides alternated, found three cases over
its limits (5 % warm, 10 % cold) and left them unprofiled.

| The overnight run's line | Here |
| --- | --- |
| A sampled loop's first call, 0.43 → 0.55 s (+28 %) | Section 9: the `scipy.integrate` import, fixed by this run's second step. |
| NumPy trajectory optimization, the same iterations on both sides: direct collocation 0.481 → 0.509 s (+6 %), multiple shooting 1.913 → 2.125 s (+11 %), per solve, median of 9. Its suspect: the program the two backends share runs its JAX forms (the loop in place of `scan`, the `where` guards) on NumPy. | Not reproduced on the maintainer's machine: the two NumPy solves alone, `dev` against the tip `a4f3e229`, three alternated rounds, median of 5 solves after a warm-up, the same 17 and 23 iterations: direct collocation 0.281 / 0.284 / 0.281 s against 0.283 / 0.275 / 0.282 s, multiple shooting 1.171 / 1.165 / 1.195 s against 1.202 / 1.180 / 1.168 s. No step. |
| The linear design's repeated calls, 1.41 → 1.51 s (+7 %) | 0.99 on the maintainer's machine (7 alternated rounds). Read again in the final A/B; no step. |

---

# The automatic run

The steps above, in one go, on the maintainer's approval of this plan (AGENTS.md,
"Automatic runs").

## R1. Branch and commits

- A new branch, `core-simplification-followup`, cut from `core-simplification`'s tip
  `a4f3e229` (the maintainer, 2026-12-08): the overnight work stays as it is, and the
  follow-up is reviewed alone. Every step is one commit (a step that says so, several),
  pushed when it lands. One pull request at the end, into `core-simplification`; the run
  never merges it, and `core-simplification` goes into `dev` after it, on the maintainer's
  instruction.
- Teaching and workbench: a branch of the same name, `core-simplification-followup`, cut
  from their `core-simplification`, updated for every name that leaves or changes, never
  merged by the run. Workbench is private: its details stay in its own commits and in the
  chat.
- Never more than two sub-agents at a time. Every run headless (`MINILINK_HEADLESS=1`).

## R2. The order

Byte-identical steps first, so the seeded capture stays a strict gate as long as it can;
the steps that move a number on purpose last, each with its list of before and after and
one re-pin.

| # | Step | Section | Bar |
| --- | --- | --- | --- |
| 0 | Baselines on the tip: the seeded capture twice (`cmp`), the full `pytest -n auto` (what is red is recorded and is not the run's), the A/B speed check of the tip against itself (the noise) | | |
| 1 | JAX value iteration at the edge of the feasible set: the red test of section 18, diagnosed and fixed | 18 | the test green on the maintainer's machine and in CI |
| 1b | A sampled loop's first call does not import SciPy | 9 | byte-identical; cold time back to `dev`'s |
| 2 | The four housekeeping changes, one commit each | 14 | byte-identical |
| 3 | The leftovers: `stage_cost_at` leaves, a law's display name, the finer-clock test | 13 | byte-identical |
| 4 | Vocabulary: a run is a trajectory, a score is an evaluation; the retired words locked | 6 | byte-identical |
| 5 | One judge; a trajectory that is not finite reports `−inf` margins | 5 | finite runs byte-identical; the two margins listed |
| 6 | The evaluators: one class per kind under the two base names | 2 | byte-identical, with the leaf / static / loop / nested A/B |
| 7 | The step evaluator's `rollout(running_cost=, record=)`; `rollout_with_cost` leaves | 12 | byte-identical |
| 8 | Value iteration's tables split by backend | 1 | byte-identical; textbook check |
| 9 | The fastest mode on `System`; the mixin leaves | 3 | byte-identical; every `solver_info` read before and after |
| 10 | Multiple shooting's row order, then the read-back on the program's rollout | 7, 15 | `rtol`; one re-pin of the NumPy trajectory-optimization cases; textbook check |
| 11 | A plant with no dynamics says so | 4.2 | intended: each automatic step that moves, listed |
| 12 | The judge's one rule | 4.1 | intended: each default J that moves, listed; the last re-pin |
| 13 | The callers in teaching and workbench | R1 | their notebooks, scripts and demos as on their `dev` |
| 14 | Docs: DESIGN (the evaluator classes, the judge's step, a plant with no dynamics), RULES 2.7 (the two retired words), CHANGELOG, KNOWN_ISSUES, TODO (the rows of R5) | | |
| 15 | Review pass, then two independent reviewers (one correctness, one architecture), each claim checked against the code and against these rulings before it is applied; then the gates of R4 on the final tree | | |

## R3. When a step stops

A step stops, is left unlanded and logged, and the run goes on with the steps that do not
depend on it (7 depends on 5 and 6; 12 on 11; 13 to 15 on what landed), when:

- a byte-identical step moves a number, or an `rtol` step moves beyond its bar;
- a test green on the baseline turns red and the step cannot fix it;
- the A/B check finds it more than 5 % slower warm or 10 % slower cold than the tip
  `a4f3e229`, confirmed on a repeat with the two sides alternated;
- a public name, default or behaviour outside this plan would change;
- CONSTITUTION would need an edit;
- step 11's check finds that a listed plant has dynamics after all (it is taken off the
  list, the others go on), or step 12 moves a default J by more than the integration error
  can explain (more than 20 % on a problem the run then names).

Every other open choice takes the recommended option and goes in the log of R6: the step of
a plant with no dynamics (10 ms), the names left to the run in section 6
(`scored_trajectory`, `ProblemEvaluator.score`), the form of the record in section 12.

## R4. The gates

- **After each commit:** ruff (check and format), the touched modules' tests,
  `test_vocabulary.py`, the seeded capture (`cmp` against the pin, but the numbers the step
  lists), the touched demos and notebooks.
- **After step 9**, the last byte-identical one: the full `pytest -n auto`.
- **On the finished branch:**
  - the full `pytest -n auto`, and the demo-check bridge on its own;
  - the slow tests; the regression gates, full local;
  - every minilink demo and example, and the notebook checks;
  - the teaching branch's notebooks and scripts; the workbench branch's demos;
  - the seeded capture, the final pin;
  - `benchmarks/manual/core_speed.py`, the tip `a4f3e229` against the finished branch,
    alternated: 5 rounds on the twelve short cases, 1 round on value iteration and the
    planner comparison. On the maintainer's machine `dev` against `a4f3e229` read, warm:
    every case within 3 %, but trajectory optimization (1.63) and the cart-pole swing-up
    (1.71), whose solver now converges (about 180 iterations for 100, the same time per
    iteration), and a sampled loop's first call (step 1).

## R5. The rows the run adds to TODO

- **[ask]** The nine other `solver_info` pairs as `fastest_mode()` overrides (section 3).
- **[ask]** "Run" as a verb in method names: "simulate" (section 6).
- **The plants on the 1 ms default** declare their `fastest_mode()` (section 4.2).
- **The graphics package's review** (section 17).

## R6. Decisions taken during the run

(The run's log: each open choice, the option taken and why; each number that moved, before
and after; what stopped.)

- **Step 0, the baselines.** The seeded capture twice on the tip with step 1's fix:
  byte-identical, all 14 cases. The full pytest on the tip `a4f3e229`: 3307 passed, 1 failed
  (step 1's test), 2 skipped, the demo-check bridge left out.
- **Step 1, the red test.** Cause and fix in section 18. The capture's value-iteration and
  planner-comparison cases byte-identical with and without the fix.
- **Step 2, housekeeping: three of four landed.** `decision_bounds(boxes_only=)` **stopped**
  (R3, a test green on the baseline would turn red): the option has a second caller the
  ruling did not count, `test_planning.py`, which reads the default (any set's bounding box)
  and asserts an intersection of a box and a callable set gives the box's finite bounds.
  Removing the option changes what the public method returns for such a set. Left as it is;
  an **[ask]** for TODO.
- **Step 3, the leftovers.** A plant nested in a box under a finer base clock: its states
  equal the box's run alone on the same step (`rtol 1e-9`), pinned by one test.
- **Step 4, the vocabulary: names chosen by the run.**
  - `score_run` → `evaluation_row`, not `evaluate_trajectory`: that name is taken by the
    public function that builds an `Evaluation` from the row.
  - `require_one_run`, `require_one_run_axis`, `one_run_of`, `run_axis` →
    `require_one_trial`, `require_one_trial_axis`, `one_trial_of`, `trial_axis`: they are
    about the tree's leading axis, whose count is `n_trials`.
  - `scored_trajectory` → `evaluated_trajectory`; `ProblemEvaluator.score` →
    `evaluate_trial`.
  - Left, public names outside the ruling's table, an **[ask]** for TODO with the verb's:
    the MPC module's `plant_run` (a tutorial and `docs/make_assets.py` call it), the RL
    record's `scored_gamma`, the module `simulation/discrete/step_runs.py`.
  - The benchmarks' `n_runs` is a count of timing repeats and stays.
- **Step 5, one judge: the shared part is the verdict.** `evaluation.verdict(finite, the two
  margins, raw_cost, failure_cost, cost_bound)` holds the `−inf` margins, `failed`,
  `reached`, the `+inf` cost and `J`; the continuous judge and the step judge both end on
  it. The step judge still computes its own margins: its inputs are `u_0 … u_{N−1}` (N
  pairs), and passing its trajectory to the continuous judge would add the pair
  `(u_{N−1}, x_N)` of the held last input to `U`'s margin, which a state-dependent input set
  reads differently. Finite trajectories byte-identical on both sides.
- **Step 6, the evaluators: a flow diagram's class sits under the leaf's.** The plan drew
  the three flow classes side by side under `FlowEvaluator`, with the step model on the
  base. A static block's evaluator must have no `f`, `step` or `rollout` (two tests and
  the C export read `hasattr`), and it is a `FlowEvaluator`. So the base holds a lone
  block's faces (its `outputs`, its layout), `DynamicEvaluator` holds `f` and the step
  model, and `DiagramEvaluator` is a `DynamicEvaluator` whose `f` sweeps the plan, as
  `DiagramSystem` is a `DynamicSystem`. `StepDiagramEvaluator` is a `StepEvaluator`, as
  drawn. Bar: the A/B of a leaf, a static block, a PID loop, a nested diagram, a step
  leaf, a clocked law and a sampled loop on both backends, every number identical; the
  two intended differences are a static block's `rollout_batch` and a step leaf's
  diagram verbs (`tick`, `block_input`, `plant_input`), which each class no longer has.
- **Step 7, the record's form on the tick rollout.** With `running_cost=`, `record=` takes
  names (`"path/block:port"`, `"plant:u"`) and the run returns their values stacked,
  `(N + 1, r)`, in the order named. The judge names every block output in the signal
  buffer's order, so its record is the buffer it read before, and nothing else of its run
  changes. A record without a running cost is refused: `rollout_dense(record=)` records a
  plain run.
- **Step 8, value iteration's tables.** The three NumPy loops are `dev`'s, line for line;
  the JAX side has one builder, `table_by_chunks`, and its two cost tables live in
  `dp_jax.py`. `terminal_cost(xp=)` and `running_cost_table(xp=)`, the overnight run's
  argument, leave with the switch. +26 lines against the branch. Textbook check: the diff
  read next to `backward_step_loop`.
- **Step 9, the fastest mode on `System`.** The setter keeps a copy of the dict it is given,
  as the mixin did. `solver_info` (content and key order), the automatic step and a write
  to `smallest_time_constant` read back, for the 77 `System` classes the library builds
  with no argument: identical before and after. The full pytest after this step, the last
  byte-identical one: 3321 passed, 2 skipped.
- **Step 10, the defects' row order and the read-back.** One commit. On the pendulum
  swing-up (20 intervals; each transcription on each backend, before and after): NumPy
  multiple shooting moves, same 23 iterations, J by 1.1e-10 relative, the states by up to
  1.3e-5 relative and the inputs by 2.3e-5; every other plan's states and inputs are
  bit-identical, NumPy single shooting included (the plan expected round-off there: the
  program's rollout and the compiled plant's write the same RK4). The state rates `dx` of
  a JAX plan move by 4e-16: they are read through the system's own `f`, the one meaning of
  `dynamics=`, and were read through its compiled form. Beyond the plan: `plant_functions`
  and `dynamics_function` (the bound form's builders) become one `plant_function`, and
  `defect_rows`, one line read once, is written where it is read. A JAX read-back no longer
  compiles the plant: 21 ms → 0.3 ms per call for collocation, 74 ms → 47 ms for single
  shooting. Textbook check: the diff read next to `dp.py`; `x_{k+1} = RK4(x_k, u_k,
  u_{k+1})` is written once, in `rollout_function`.
- **Step 10's capture.** Two cases re-pinned: `trajopt` (NumPy multiple shooting, and the
  `dx` of the JAX plans at 4e-16) and `cartpole_swingup` (the JAX plan's `dx`, 2e-15); the
  other twelve identical.
- **Step 11, a plant with no dynamics.** The [ask] of §4.2 takes its recommended value:
  `NO_DYNAMICS_STEP = 0.01`. The seven plants are checked on their `f`: each state rate is
  an input or another state, no state feeds back on itself. The automatic step moves
  0.1 ms → 10 ms for ten of the 77 classes built with no argument: the seven, and the
  three that already declared `inf` (`Integrator`, `PI`, `FloatingSingleMass`); the other
  67 are unchanged. **Beyond the plan, for the maintainer to confirm:** a diagram's rule
  dropped the infinite time constants before taking the smallest, so a loop around the
  holonomic robot fell back to the 1 ms default; it now keeps them, and a diagram whose
  every declaring block declares `inf` reports `inf` (a block that says nothing still
  counts for 1 ms). Without it the ruling does not reach the judge's loop. Its cost: a
  feedback loop closed around integrators alone is stepped at 10 ms, which resolves a
  closed-loop mode down to about 0.1 s. The full pytest passes unchanged (3321 passed).
- **Step 11's capture.** One case re-pinned, `mppi`: the kinematic racecar under its
  sampled controller is integrated at 10 ms and recorded on 101 points (it was 10001); its
  states at the common times agree to 2e-10. The other thirteen identical.
- **Step 12, the judge's one rule.** `step_of` leaves `planning/evaluator.py`. Eight
  tests pinned the superseded rule (a solution evaluated on its planner's step, the
  ruling of 2026-11-08) and now state the new one: `problem.evaluate(solution)` equals
  `problem.evaluate(solution.controller)`. The default J that move, in the tests: the
  pendulum swing-up plan 439.71 → 393.68 (−10.5 %, under the 20 % bound of R3); value
  iteration's law on the pendulum 23.3852 → 23.3780 (−0.03 %); the small grid laws
  0.93459 → 0.93446 and 1.38638 → 1.38599; the RL laws by under 0.03 %. The holonomic
  robot's RRT path (NumPy, median of 3): 0.08 s on the automatic step, 7.9 s on the
  0.1 ms it took before step 11, the same J to 1e-13. The full pytest: 3322 passed,
  2 skipped, in the same 85 s.
- **Step 12's capture.** One case re-pinned, `compare_planners`: the default J of each
  answer moves by 0.004 % (LQR), 0.03 % (value iteration), 1.6 % (RRT) and 2.3 % (trajectory
  optimization); on the Monte Carlo draws by up to 6.0 % (RRT). All under R3's 20 %.
- **Step 13, teaching and the workbench.** Teaching calls no name this run changed
  (searched on its `core-simplification` branch), so no branch is cut there. Teaching's
  checks on this tree: 20 notebooks passed and 7 long ones skipped; 49 scripts passed and 5
  skipped. The workbench has its own step, recorded in it.
- **Step 15, the two reviewers.** The correctness reviewer found no breach of a ruling. Its
  findings and the architecture reviewer's, each checked against the code:
  - Applied (names and behaviour kept): a lone step system refuses `running_cost=` and
    `record=` in words (it raised a bare `AttributeError`, and ignored the record);
    `dense_points` is a property of both step evaluators (`dense_points_of` and its
    `getattr` leave); `hold_block` is written in the two constructors; `cost_rollout`
    loses the defaults nobody passed; the docstrings and DESIGN name the automatic step by
    its rule, not by `0.1 τ_min`; the Euler notice does the same; CHANGELOG gains the four
    internal names it missed.
  - Not applied: collocation's read-back through `program_params` (it would refuse a
    problem without a cost); moving `f_and_subsystem` under the internal banner.
  - To TODO: the nearest-node rounding of JAX value iteration and the zero-step recorded
    rollout (both older than the branch), a hint written on a plant that states its
    `fastest_mode()`, and the retired nouns left in docstrings.
  - For the maintainer: the 10 ms step of a loop around integrators (the correctness
    reviewer measured J off by 6.7 % at a closed-loop 100 rad/s and divergence at 300);
    the name `NO_DYNAMICS_STEP`; `evaluate_trajectories` against `evaluate_trials`; two
    helper names shared by unrelated functions; the judge's record of every signal by name.
- **The review fixes' capture:** all fourteen cases identical.
- **Ruled after the reviews: the step of a system with no time constant of its own is
  1 ms** (`NO_DYNAMICS_STEP = 0.001`), and a diagram of such blocks takes it; a plant that
  declares nothing keeps its 1 ms time constant, a 0.1 ms step. This replaces the 10 ms of
  step 11. On the double integrator under `K = [ωn², 1.4 ωn]`, J on the automatic step
  against J at 0.1 ms: equal to six digits at 20 rad/s, +0.0006 % at 100, +0.01 % at 200,
  +0.05 % at 300 (at 10 ms: +6.7 % at 100, divergence at 300). The holonomic robot's RRT
  path (NumPy, median of 3): 0.80 s, against 0.08 s at 10 ms and 7.9 s at 0.1 ms. The full
  pytest: 3329 passed, 2 skipped.
- **Ruled last, and it replaces step 11 and the 1 ms of the entry above: one rule for the
  automatic step.** The maintainer asked for the whole hint system to be simpler: the
  `dt=` given, else `0.1 τ_min` of the blocks that state a time constant, else a
  library-wide 1 ms. As built: a system that states nothing has `τ = ∞`
  (`DEFAULT_SMALLEST_TIME_CONSTANT` leaves); `automatic_step_of` takes `DEFAULT_STEP`,
  1 ms, for `∞`; a diagram's `τ` is the plain smallest over its blocks, with no test of
  which block "declared"; `NO_DYNAMICS_STEP` and the seven `fastest_mode() → inf`
  overrides of step 11 leave, since saying nothing now means the same.
  - Automatic step of the 77 classes built with no argument: 53 move 0.1 ms → 1 ms, the
    24 that state a time constant are unchanged.
  - The 31 catalog plants now on the default step, RK4 at 1 ms against 0.1 ms over 2 s
    from a perturbed start: 27 end within 1e-6 (`TwoLinkManipulator` 4e-8 and
    `UR5Manipulator` 2e-6, so neither needed a hint first); the two planes differ by 0.3
    to 0.7 % and are not converged at 0.1 ms either; `LongitudinalTorqueCar` converges at
    no step tried (KNOWN_ISSUES).
  - One behaviour beyond the wording of the ruling: in a diagram, a stateful block that
    states nothing no longer pins the loop to the default; the loop takes the step of
    the blocks that state a time constant.
  - Left for its own review (QUESTIONS, "How does a system state its time constant?"):
    a plain number against a method, the ten property pairs, a hand-written hint on a
    plant that computes its own. The two TODO [ask] rows on these fold into it.
  - The full pytest: 3329 passed, 2 skipped. Eight tests of the old default restated.
- **Three names ruled after the reviews.** The judge's `evaluate_trajectories` (and its
  `_jax`, `_numpy` forms) → `evaluate_trials`: they simulate the trials of a parameter
  tree, and the name pairs with `evaluate_trial` and `n_trials` (this departs from the
  letter of section 6's table, on the maintainer's ruling). The sampled diagram's
  `plant_trajectory_of(loop, rollout)` → `plant_and_trajectory_of` (it returns the pair;
  `planning.evaluation.plant_trajectory_of(problem, traj)` keeps the name), and the
  judge's method `require_one_trial(params)` → `one_trial_tree` (the function
  `require_one_trial(n)` keeps the name). The judge checks once, at construction, that a
  sampled loop's outputs span its whole signal buffer: its record of them all is then the
  buffer. The full pytest: 3329 passed.
- **Final gates, on the finished tree.** Lint and format; full pytest 3329 passed, 2
  skipped; the demo-check bridge with the slow demos, 10 passed and 1 skipped; the slow
  tests, 11 passed; the regression gates on the CI flags; the notebook checks, 18 passed;
  the docs build with warnings as errors; teaching on this tree, 20 notebooks passed and 7
  long ones skipped, 49 scripts passed and 5 skipped. The seeded capture: thirteen cases
  identical to the pin, `mppi` re-pinned (the kinematic racecar's loop recorded at 1 ms).
  The workbench's checks are its own step.
- **Speed, the starting tip `a4f3e229` against the finished branch** (Apple M4 Max, each
  case in a fresh process, median of 3 alternated rounds, ratio branch / tip, cold then
  warm): simulation 0.99, 1.00; sampled loops 0.64, 0.96 (the SciPy import out of the
  first call); linear design 1.00, 1.01; linearize 0.99, 1.00; trajectory optimization
  0.96, 0.99; cart-pole swing-up 1.00, 1.00; traced MPC 1.00, 1.00; MPPI 0.95, 0.96 (the
  racecar's loop at 1 ms); racecar MPC 1.00, 0.99; value iteration 0.99, 1.00; PPO 1.00,
  1.00; SAC 1.01, 0.94; optimizer 0.99, 1.00. Nothing slower beyond noise. The planner
  comparison is not timed (12 minutes a call).

