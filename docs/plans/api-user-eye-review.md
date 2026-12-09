# The public API as a user lives it: an independent review

**What it is:** the report of an independent reviewer (2026-12-03), asked to read the README,
the examples, the tutorials and the teaching repository as a user would, before any library
source, and to say where the public API causes friction. It was briefed with the code and the
rules, not with an agent's conclusions.  
**Written against** release `0.4.0`: a name or file the core simplification has since merged, moved or removed is cited as it was (CHANGELOG, "Unreleased").  
**What it is not:** a decision. Nothing here has been applied; every change suggested below
touches a public name or behaviour, so every one is the maintainer's.  
**Where it sits:** an input of the v0.4 consolidation (TODO §1.12), beside
[surface-review.md](surface-review.md) (what to drop) and
[internal-consolidation-review.md](internal-consolidation-review.md) (what to simplify inside).
Several findings touch questions already open in [QUESTIONS.md](../dev/QUESTIONS.md); the
report says where.

## 1. Summary

**The frictions that matter most, in order:**

1. **The initial state has three homes that do not follow each other.** `plant.x0`, `compute_trajectory(x0=)` and `PlanningProblem(x0=)` are separate, so the same start is written twice in 33 of the 53 files that build a problem.
2. **Bounds are a two-step ritual with asymmetric spellings.** Users mutate the plant's ports, then hand the same bounds back to the problem (`U=plant.input_box` in 60 of 76 problem constructions). The state box has two names, and the value-iteration grid falls back to the plant for the state but not for the input.
3. **A planner and its solution answer the same questions.** The corpus splits between `planner.controller` (18) and `solution.controller` (10), and several views exist only on the planner, so scripts keep both objects.
4. **A no-argument plot can silently simulate something else.** `plant.plot_trajectory()` after a loop run draws a fresh 10 s open-loop run of the plant alone, with no warning.
5. **Naming a member of a diagram takes a different form in each tool.** `traj.of("plant")` takes only a string, `compute_cost(of=plant)` takes the object, and `signals=` has four spellings.
6. **Ordinary tasks need deep imports.** Drawing an MPC loop needs `minilink.planning.trajectory_optimization.mpc` in 11 files, which RULES 4.2 forbids.
7. **Writing your own controller is taught nowhere in `tutorials/`.** It rests on three things known by heart: the port names, `dependencies=`, and `u` meaning "this block's inputs".

**What is strongest and should be protected:**

- `controller @ plant`, `>>` and `%`, then the same three verbs (`compute_trajectory`, `plot_trajectory`, `animate`) on every system.
- `PlanningProblem` + `Planner(problem).solve()` + `problem.compare(...)`: one task, many methods, one judge.
- `problem.replace(...)`, and laws given where a number goes (`x0=Uniform(...)`).
- The error messages, which name the fix.
- No file in the whole corpus reaches into a private attribute.

## 2. How the reviewer worked

**Read first, before any library source:**
- `README.md`, the 10 scripts in `examples/`, the 4 games in `examples/game_mode/`.
- All 18 notebooks under `tutorials/`: the three basics notebooks with their prose, the other fifteen code cells only.
- In the teaching repository: eight course notebooks in full (five of them on the two course lists) and four of the scripts. The rest of that repository was counted, not read.

**Then, as yardsticks:** CONSTITUTION in full, RULES §2–§4, QUESTIONS, ROADMAP §2 "Breaking changes so far" (in git at `d7e18716`), and targeted parts of DESIGN and the library source to check whether each friction is deliberate.

**Counted:** a corpus of 109 files (14 examples and games, 18 tutorials, 77 teaching notebooks and scripts; 104 import minilink), with grep and one syntax-tree pass over every call. Counts are given as "occurrences in files". They are mechanical: a commented-out line can count, so read them as ±1 or 2.

**Ran:** six small scripts (headless, no training) to see defaults, signatures and the errors a student would hit. Every "this raises" or "this silently does" below was observed.

**Not done:** the examples and notebooks were not run end to end, and no mathematics was written.

## 3. Findings, ranked by harm times spread

### 3.1 The initial state has three homes that do not follow each other

**Evidence.** `.x0 =` on a system appears 92 times in 65 files. `PlanningProblem(x0=...)` appears 62 times in 40 files. 33 of the 53 problem files do both.

`tutorials/basics/03_plan_and_sample.ipynb`:
```python
problem = PlanningProblem(plant, x0=np.array([0.4, 0.0]), cost=cost, horizon=4.0)
...
plant.x0 = np.array([0.4, 0.0])
fast_loop = (hand_tuned % 0.01) @ plant
```
`examples/cartpole_lqg.py`: `plant.x0 = np.array([-0.5, np.pi + 0.2, 0.0, 0.0])`, then `PlanningProblem(plant, x0=plant.x0, ...)`.

Two course notebooks define a helper only to manage this (`teaching: optimal_control/cartpole_lqr.ipynb`):
```python
def simulate(controller, x0, tf=TF):
    """Close the loop on a fresh cart-pole and simulate from x0."""
    plant = CartPole()
    plant.x0 = np.array(x0)
    loop = controller @ plant
```

Observed:
- The problem snapshots `plant.x0` at construction; a later `plant.x0 = ...` does not move `problem.x0`.
- `solution.controller @ plant` starts from `plant.x0`, not from the problem's start. With problem `x0=[2, 0]` and `plant.x0=[0.3, 0]`, the loop started at `[0.3, 0]`.
- `compute_trajectory(x0=)` on a loop wants the whole diagram state: `(PID(Kp=1.) @ Pendulum()).compute_trajectory(tf=1.0, x0=[1.0, 0.0])` raises `x0 must have shape (4,)`.

The keyword is therefore used in only 2 files (5 calls), all with stateless controllers, and once as `x0=np.zeros(vi_loop.n)` (`tutorials/core/08_planners.ipynb`).

**Why.** `System` stores a nominal `x0` (CONSTITUTION §4.3). The problem is declarative and owns its own start. A diagram's state stacks every subsystem's.

**Options.**
- A. Let `compute_trajectory(x0=)` on a loop accept a plant-sized state, the other subsystems keeping their own `x0`. Additive, breaks nothing.
  ```python
  # before
  plant.x0 = np.array([0.4, 0.0]); loop.compute_trajectory(tf=4.0)
  # after
  loop.compute_trajectory(tf=4.0, x0=[0.4, 0.0])
  ```
- B. A one-line way to run a controller from the problem's own start that returns the loop's trajectory. `J = problem.compile(c); J.trajectory()` exists but is two concepts deep. Additive.

**Recommendation.** A, medium-high confidence. It removes most of the 92 mutations over time without breaking one. The tutorials should also say once that the problem's `x0` and the plant's are separate.

### 3.2 Bounds: set on the plant, handed back to the problem, under asymmetric names

**Evidence.**
- `inputs["u"].lower/upper`: 84 occurrences in 38 files. `state.lower/upper`: 77 in 30 files.
- 60 of 76 `PlanningProblem(...)` calls (44 of 53 files) then pass the identical expression `U=<sys>.input_box`. No file passes a set built directly.

`examples/pendulum_value_iteration.py`:
```python
plant.inputs["u"].lower[0] = -TORQUE
plant.inputs["u"].upper[0] = TORQUE
plant.state.lower = np.array([-10.0, -10.0])
plant.state.upper = np.array([10.0, 10.0])
...
problem = PlanningProblem(plant, cost=cost, U=plant.input_box)
```

Three asymmetries inside this ritual:

1. **Two names for the state box.** DESIGN §4 writes `X=plant.state_box`. The corpus writes `plant.state.box` 13 times and `plant.state_box` 3 times (README and showcase only). `examples/cartpole_swingup_trajopt.py` mixes the two families in one call: `X=plant.state.box, U=plant.input_box`.
2. **`input_box` is not a box.** It is a `BoxInputSet`, so `tutorials/core/04_costs.ipynb` writes `cost.g_max(plant.state.box, plant.input_box.box)`.
3. **The grid falls back for the state only.** `StateSpaceGrid.state_bounds` reads `self.sys.state.box` when `problem.X` is unbounded, so 11 of the 15 value-iteration files omit `X=` and still get a grid from the plant. With `U` omitted the same planner raises "Declare it on the problem (U=plant.input_box ...)". RULES 4.3 says a planner reads `problem.X.bounding_box()`, "never `sys.state.box` ... behind the problem's back": the state fallback is a rule violation that the examples now depend on.

**Why.** The ruling of 2026-10-24 ("`U` unconstrained unless declared") and the one of 2026-11-05 (`sys.state.box`, `sys.input_box`). `state_box` is an alias in `minilink/core/system.py` line 175.

**Options.**
- A. One spelling for the state box. Keeping `plant.state_box` (DESIGN's, parallel to `input_box`) moves 13 call sites; keeping `plant.state.box` moves 3 plus DESIGN and README.
- B. Make the grid symmetric: either both bounds must be declared (11 files gain `X=plant.state_box`), or the rule and the error message say that both fall back.
- C. Show `U=BoxSet([-5.0], [5.0])` once in the basics, since it already works, so a student is not led to believe the plant must be mutated first.

**Recommendation.** A with `state_box`, and B "declare both". High confidence on A, medium on B: it adds an argument to 11 files but removes a hidden source of numbers.

### 3.3 A planner and its solution answer the same questions

**Evidence** (mirror counts across the corpus):

| Read | on the planner | on the solution |
| --- | --- | --- |
| `.controller` | 18 | 10 |
| `.plot_trajectory` | 8 | 8 |
| `.animate` | 8 | 12 |
| `.plot_cost_to_go` | 19 | 1 |
| `.plot_control_law` | 12 | 0 |

- 15 files call `planner.solve(...)` and discard the result.
- `planner.last_solution.record...` is reached 6 times in 4 teaching files, e.g. `J_star = planner.last_solution.record.J`.
- Method-specific views exist only on the planner (`plot_tree` 5, `animate_cost_to_go` 5, `plot_learning_curve` 8), so `tutorials/showcase_minilink.ipynb` keeps two objects per method:
  ```python
  vi = vi_planner.solve(record_history=True)
  vi.plot_cost_to_go()
  vi_planner.animate_cost_to_go()
  ```
- The result's variable name drifts: `solution` 9, `plan` 3, `lqr` 3, `vi`, `opt`, `trajopt`, `reference`. `plan = planner.solve()` (basics 03, a solution) and `plan = planner.solve().trajectory` (`examples/cartpole_swingup_trajopt.py`, a trajectory) share a name. `lqr = LQRPlanner(problem).solve()` shadows the function `lqr` in `examples/pendulum_compare_planner.py` and `tutorials/advanced/02_optimal_control.ipynb`.

**Why.** Deliberate: RULES 2.4 (the planner keeps `last_solution` for its convenience verbs) and the `Planner` docstring ("returns and stores the `PlanningSolution`, and mirrors it").

**Options.**
- A. Keep the mirror, but teach one form (the solution) in README, tutorials and examples. No API change; about 40 call sites of style.
- B. Give the solution the method-specific views too (`solution.animate_cost_to_go()`, `solution.plot_tree()`), so a script never needs the planner after `solve()`. Additive.
- C. Remove the mirror from the planner. Breaks about 75 call sites, most of them in teaching.

**Recommendation.** A now, B if cheap, never C. Medium confidence. The harm is two dialects, not a wrong result.

### 3.4 A no-argument plot can silently simulate something else

**Evidence.** The two styles are nearly even: `plot_trajectory()` 77 against `plot_trajectory(traj)` 59; `animate()` 53 against 50.

The trap, observed:
```python
loop = PD(Kp=20., Kd=4.) @ plant
loop.compute_trajectory(tf=2.0)
plant.plot_trajectory()   # no error, no warning: a new 10 s open-loop run of the plant alone
```
The same happens on a system that never ran (`Pendulum().plot_trajectory()`). `tutorials/advanced/03_mpc_and_mppi.ipynb` writes the correct form, `pendulum.plot_trajectory(traj.of("plant"))`, 10 times, which shows how easy the wrong one is.

**Why.** RULES 2.4 makes `sys.traj` the one allowed "last answer". The silent simulation when there is none is in the plotting facade.

**Options.**
- A. With no run yet, a no-argument plot or animation raises: "no trajectory yet: call compute_trajectory, or pass traj". This is in the spirit of RULES 4.12 (a default that changes what is reported is announced). It breaks any script that relies on the implicit run; none was found by reading, but they were not counted.
- B. Keep the implicit run and warn once.

**Recommendation.** A, medium confidence. A silent wrong figure in front of a class is worse than an error.

### 3.5 Naming a member of a diagram has a different form in each tool

The naming half of this is already open in QUESTIONS ("subsystem / block / role / of"), and should be settled first. What this review adds is the type inconsistency.

**Evidence.**
- `traj.of("plant")` takes only the string (18 uses). `tl.of(loop.of("plant"))` raises "this trajectory records no <Pendulum, n=2> role".
- `loop.compute_cost(cost, of=plant, traj=traj)` takes the object (15 uses in teaching).
- `signals=` has four spellings: bare names `("x", "u")`; `"id:port"` strings `("plant:x", "controller:u")`; object pairs `((target, "y"), (arm, "p"))` in 7 files; and a set literal `{"plant:u"}` in one teaching file.
- `record=("plant:u",)` is a fifth place with the string form.

**Options.** Every keyword that names a member accepts both the id string and the object (additive); or one form only, which breaks the 7 object-pair files or the 15 `of=plant` calls.

**Recommendation.** Accept both everywhere, and document the `"id:port"` string as the canonical form. Medium confidence.

### 3.6 Deep imports for ordinary tasks

**Evidence.** RULES 4.2: student code imports "never through internal paths".

| Import | Files |
| --- | --- |
| `from minilink.planning.trajectory_optimization.mpc import mpc_animation_overlays` | 10 (2 examples, 2 tutorials, 6 teaching) |
| `plot_sampled_futures`, `plant_run` from the same path | 2 each |
| `from minilink.graphical.catalog import racecar_skin_3d` | 10 |
| `from minilink.simulation.realtime import PygameInput` | 3 of the 4 games |
| `from minilink.control import ModelPredictiveController` (never at the root) | 14 |

`examples/racecar_dynamic_mpc.py` needs five import lines from four packages for one MPC lap.

Some names arrive by two doors in sibling files: `lqg` from `minilink` (basics 02) and from `minilink.control` (`examples/cartpole_lqg.py`); `Sphere`, `circuit_waypoints` and `from_waypoints` from `minilink.planning` and from `minilink.core.geometry`.

The overlay call also needs three objects that all come from one loop, in 10 files:
```python
overlays = mpc_animation_overlays(traj, mpc, loop=closed_loop, scene=scene, track=track)
car.animate(lap, overlays=overlays, renderer="meshcat")
```

The root exports 163 names; the corpus uses 99. `ModelPredictiveController` (14 files) is absent from the root, while `margins` (3 files) is present. QUESTIONS already lists the MPC, `MPPIPlanner` and `array_module` exports.

**Options.**
- A. Export the three MPC drawing helpers from a facade (`minilink.planning` or `minilink.control`). Additive; the 11 files then shorten.
- B. Make the overlay a method of what already holds the pieces, e.g. `closed_loop.animate(traj, overlays=mpc.overlays(traj, closed_loop, scene=scene))`. Changes 10 call sites.

**Recommendation.** A as part of the open export question. High confidence that the current path is a rule violation; which facade is the maintainer's call.

### 3.7 Writing your own controller rests on things known by heart, and no tutorial shows it

**Evidence.** No notebook in `tutorials/` contains `add_input_port`. 11 teaching files do, including two on the GRO501 list.

`teaching: control/cartpole_static_controller.ipynb`:
```python
class CustomController(System):
    def __init__(self):
        super().__init__()
        self.add_input_port("y", dim=4)
        self.add_input_port("r", dim=1, nominal_value=0.0)
        self.add_output_port("u", dim=1, function=self.ctl, dependencies=("y",))
    def ctl(self, x, u, t=0, params=None):
        y = self.ports(u, "y")
```

Three things the student must know:
1. **The port names are the wiring.** `y`, `x`, `r`, `e` in and `u` out drive `@` (DESIGN §4, "the port names are the declaration"; RULES 4.9).
2. **`dependencies=` has three spellings in the corpus** (`()`, `("y",)`, `"all"`), and its default `()` is wrong for every static control law. Omitting it raises at simulation time. The message is very good: "output 'u' of 'Ctl (controller)' moves with input 'y', which its dependencies () do not declare; add 'y' to them ...".
3. **Inside `ctl(self, x, u, ...)`, `u` is the block's stacked inputs, not the command.** `teaching: dynamic_programming/double_integrator_policy_evaluation.ipynb` has to comment it: `p, v = u  # the block's input is the plant state`.

A related silent convention: a scalar law on a vector output takes component 0. `PID(Kp=1.0) @ CartPole()` (4 outputs) builds and runs with no message, through a visible `Demux`. DESIGN states it; basics 02 does not.

**Why.** Deliberate: one signature `(x, u, t, params)` for every system, no controller base class, ports as declaration.

**Options.**
- A. Teach it: one section in the basics or in `core/01_systems` with exactly this class and one sentence on component 0. No API change.
- B. Default `dependencies="all"` on an output port with a function. Correct by default; costs a conservative algebraic-loop check where an author did not narrow it.

**Recommendation.** A certainly. B is worth weighing: a student's first controller should not need the keyword. Medium confidence on B.

### 3.8 The quadratic cost is always built through a factory, and its matrix rules differ from `lqr`

**Evidence.**
- `QuadraticCost.from_system(...)`: 50 calls. `QuadraticCost(...)` directly: 0. In 46 of the 50, `Q` and `R` are both given, so the system argument only supplies `x_bar` and `u_bar` defaults (the nominal point, zero on most plants).
- A scalar weight is written as a matrix about 40 times: `R=0.1 * np.eye(1)`, `R=np.diag([0.01])`, `R = np.array([[1.0]])`.
- `QuadraticCost.from_system(p, R=0.1)` raises "R must have shape (m, m)" and `Q=[1.0, 0.1]` raises "Q must have shape (n, n)", while `lqr(p, np.eye(2), 1.0)` accepts the scalar.
- On a plant with disturbance ports the same `R` has two shapes in one script (`examples/cartpole_lqg.py`):
  ```python
  R = np.array([[0.1]])
  gain = lqr(plant, Q, R, x_bar=x_up)
  ...
  cost = QuadraticCost.from_system(
      plant, Q=Q, R=np.diag([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]), x_bar=x_up
  )
  ```
  The same appears in `tutorials/core/05_problem.ipynb`: `R=np.diag([1.0, 0.0, 0.0])`.

**Why.** `from_system` (`minilink/core/costs.py` line 212) sizes `R` on the system's whole stacked input `m`. `lqr` works on the command port.

**Options.**
- A. `from_system` sizes `R` on the command port and puts zero weight on `d` and `n`. Breaks the 2 call sites above; `teaching: control/lqg_monte_carlo.py` was not opened and has to be checked.
- B. `Q`, `R`, `S` accept a scalar or a 1-D diagonal on both the cost and the designs. Additive.

**Recommendation.** B (high confidence, purely additive), and A (medium): six-by-six with five zeros is the kind of line a student copies without understanding.

### 3.9 `lin.A()` is a method, and forgetting the parentheses gives a NumPy error about dimensions

**Evidence.** 14 uses, all in the form `np.linalg.eigvals(lin.A())` or `A, B, C = model.A(), model.B(), model.C()`.

Observed:
```python
np.linalg.eigvals(plant.linearize(x_up).A)
# LinAlgError: 0-dimensional array given. Array must be at least two-dimensional
plant.linearize(x_up).A @ v
# ValueError: matmul: Input operand 0 does not have enough dimensions ...
```

**Why.** Deliberate: `A(t=0.0, params=None)` follows "one signature" so that time-varying and parameter-dependent models read the same (`minilink/dynamics/abstraction/state_space.py`).

**Options.** Keep it and warn once in basics 02, beside the first `lin.A()`. Or point students to a matrices-returning verb for `A, B, C, D` at a point (`linearize_matrices` exists in `minilink.analysis`, not at the root).

**Recommendation.** Keep the method (it is the constitution's rule) and add the warning sentence. Low cost, medium benefit.

### 3.10 The operating point is positional on some verbs and keyword-only on their siblings

**Evidence.**
- `linearize(sys, x_bar, ...)`, `controllability`, `observability`, `margins`, `region_of_attraction`, `plot_bode`, `jacobian(of, wrt, x_bar, ...)` take it positionally.
- `lqr`, `kalman`, `lqg`, `place`, `luenberger` are `(sys, Q, R, *, x_bar=None, ...)`.

So `plant.linearize(x_up)` works (9 of 13 linearize calls are positional), and `lqr(plant, Q, R, x_up)` raises "lqr() takes 3 positional arguments but 4 were given".

The corpus is mixed on the same verb:
- `region_of_attraction(balance, x_bar=up)` (README) against `region_of_attraction(loop, x_eq)` (`examples/pendulum_classical_control.py`).
- `plant.jacobian(of="f", wrt="x", x_bar=x_up)` and `plant.jacobian("f", "d", x_up)` in the same file, `examples/cartpole_lqg.py`.

**Option.** One rule for every verb that takes an operating point (keyword-only is the safer one; it breaks about 15 positional call sites), or leave it.

**Recommendation.** Keyword-only everywhere, low-medium confidence. It is a small break that removes a guess.

### 3.11 The tuning pipeline ends with a hand conversion

**Evidence.** Five verbs between a problem and tuned gains; the last is always the same line (6 of the 8 files that call `.program(`):
```python
J = problem.compile(diagram)
program = J.program(wrt, params=start)
best = Optimizer(program).solve()
tuned = program.unpack(best.z)
print(J.evaluate(tuned)); J.loop.plot_trajectory(J.trajectory(tuned))
```
`OptimizationResult` has `J, z, success, n_iterations, message, raw_result, solve_time_s, stats` and no parameter tree.

**Why.** The optimizer is generic over `MathematicalProgram` and returns the vector (CONSTITUTION §4.6, arrays first).

**Option.** When the program was built from a tree, the result also carries `best.params`. Additive.

**Recommendation.** Add it, medium confidence. The pipeline itself (`J(p)`, `jax.grad(J)`, a program, an optimizer) is one of the best ideas in the library and should not otherwise change.

### 3.12 Three rollout faces with different argument orders, returns and index orders

The index-order part is already open in QUESTIONS ("A batch of runs as one `Trajectory`"), and should be decided before the freeze. Corpus evidence of the cost:

```python
traj.x[:, -1]                                   # Trajectory: (state, time)
xs = evaluator.rollout(x0, None, 0.0, dt, params, n_steps=n_steps); theta = xs[:, 1]   # (time, state)
t, swings = plant.rollout_batch(starts, tf=5.0, dt=0.005, backend="jax")   # returns (t, xs)
x_paths = evaluator.rollout_batch(x0s, dt=0.01, n_steps=100)               # returns xs only
```
(`tutorials/advanced/05_differentiable.ipynb`, README, `tutorials/core/06_compile_and_evaluate.ipynb`.)

What this review adds to the open question: the positional `None, 0.0, dt, params` of `evaluator.rollout`, and the two return shapes of `rollout_batch` (the system's and the evaluator's).

**Recommendation.** Keyword-only after `x0` on the evaluator's rollout, and one return shape for the two `rollout_batch`. Medium confidence.

## 4. Small inconsistencies

| What | Where (count) | Suggested single form | Call sites affected |
| --- | --- | --- | --- |
| The run a plot draws is `trajectory=` on a planner, `traj=` elsewhere; RULES 2.7 says `traj=` | `planner.plot_control_law(trajectory=traj)` (4); `plot_cost_to_go` has the same keyword | `traj=` | 4 |
| First parameter of `mpc_animation_overlays` is named `rollout`; RULES 2.7 retires `rollout=` for a run | library signature | `traj` | 0 (positional everywhere) |
| Colour cap: `jmax=` on `plot_cost_to_go`, `vmin/vmax` on `System.plot_control_law` and on the grid's plot | `jmax` 20, `vmax` 3 | one of the two | up to 20 |
| No horizon written three ways (all mean infinite) | omitted (13), `horizon=np.inf` (14), `horizon=None` (4) | omit, or `np.inf` | about 4 |
| A point target written two ways | `Xf=x_up` (2), `Xf=SingletonSet(x_goal)` (5) | either; the array form is shorter | 2 to 5 |
| `Step` call shapes | `Step(final_value=[0.5], ...)` list (7), scalar (many), positional `Step(x_up, np.zeros(2), step_time=1.0)` (3) | keywords; scalar or array by the port's size | 3 |
| A constant source has no value argument | `bias = Source(1); bias.params["value"] = np.array([0.3])` (basics 02) | `Source(value=[0.3])` | 1 or 2 |
| Catalog parameter keys for the same quantity | `"m"`, `"I"`, `"l"` on the pendulums; `"mass"`, `"inertia"` on drone, rocket, `SingleMass`, `MountainCar`; corpus reads `["m"]` 9 times and `["mass"]` 12 | one convention (the breaking-release moment; also the keys of `distributions={"plant": {"m": ...}}`) | about 30 |
| Design verbs return tuples the user indexes | `controllability(model)[1]`, `_, n_ctrb = controllability(plant, x_eq)` (4 of 4 uses want the rank); `gm, pm, w_pc, w_gc = margins(L)` | keep (arrays rule); document the order where used | 0 |
| Two ways to drive the reference | `closed_loop(c, plant, reference=Step(...))` (10) and `Step(...) >> c @ plant` (13 files) | keep both; teach `>>` first and `closed_loop` for `d`, `n`, observer | 0 |
| Two ways to start a game | `sys.game(joystick_axes=...)` (2), `RealtimeSimulator(sys, input=PygameInput(...)).run()` (2) | `sys.game(...)` with `input=` | 2 |
| Meshcat with and without `is_3d=True` | `animate(renderer="meshcat")` 19, of which 4 also pass `is_3d=True` | say which one decides | up to 4 |
| Examples restate a default while the common choice is not the default | `transcription="direct_collocation"` in 15 of 24 planners (it is the default); `backend="jax"` in 20 of 24 (the default is `"numpy"`; open in QUESTIONS, item 9) | drop the restated default; consider the backend default | 15 |
| `verbose=False` passed although it is the default | 15 occurrences, mostly teaching | delete | 15 |
| Problem facts: methods or properties | `problem.goal_point()`, `problem.horizon_kind()`, `problem.cost_bound()` against `problem.is_stochastic`, `problem.start_law`, `problem.X0` | properties for facts without arguments | few (core 05 only) |
| A wrong-size `x0` or a misspelled `params` key is accepted on assignment | `p.x0 = [2.0]` fails only at the run; `p.params["mass"] = 2.0` on a pendulum is silently ignored | check `x0` on assignment; the key is ordinary dict behaviour, mention it once | 0 |

Already ruled or already open, so not re-reported:
- `max_iterations` against `n_iterations` against `options={"maxiter": ...}` (RULES 2.7: a cap, an exact count, the external solver's own knob).
- `u_min/u_max` against `lower/upper`, and `key` against `seed` (RULES 2.7).
- The draw verbs `realize` / `sample_x0` / `sample_params`, and `method=` meaning four things (QUESTIONS; to take first).

## 5. What is good and should not be disturbed

- **The composition grammar.** `pid @ plant`, `C >> H`, `(mpc % 0.1) @ car`, `target >> controller @ arm`. 222 uses of `@` in 76 files; one line reads as the block diagram. Manual `DiagramSystem` wiring appears in only 18 files, where the topology needs it.
- **Three verbs on every system.** `compute_trajectory`, `plot_trajectory`, `animate` work identically on a hand-written class, a catalog plant, a loop and a sampled loop. Basics 01 needs only 6 imported names and 5 verbs.
- **The planning triple.** `PlanningProblem(plant, x0=, cost=, X=, U=, Xf=, horizon=)` reads as the textbook statement. `Planner(problem, ...).solve()` is uniform over five planners. `problem.compare(LQR=lqr, VI=vi, TrajOpt=trajopt, PD=hand_tuned)` takes solutions and plain controllers alike and prints one table.
- **`problem.replace(...)`** for variants (14 uses), and stochastic parts given where the number goes (`x0=Uniform(...)`, `distributions={"plant": {"m": Uniform(0.8, 1.2)}}`).
- **`J = problem.compile(controller)`** as a differentiable function of the parameter tree, with paths as names (`"controller.Kp"`). README §4 is the clearest page of the project.
- **Error messages that name the fix.** "ModelPredictiveController is a tick law ... write (ModelPredictiveController % dt) @ Pendulum"; "Unknown signal(s): q. Available signals: x, u, y, theta, dtheta"; "re-run with record_history=True to animate"; "Declare it on the problem (U=plant.input_box ...)".
- **The vocabulary of RULES 2.7 holds in the corpus.** `x_bar`, `horizon`, `n_steps`, `dt`, `n_trials`, `key` and `renderer` are used consistently; no retired word was found.
- **No private reach.** Not one `obj._name` in 109 files.
- **`PlotResult`.** `show=False`, then `.axes`, `.save(...)`, `.show()` is one consistent way to customize any figure.

## 6. What was not verified

- **End-to-end runs.** The examples, notebooks and any training were not executed; behaviour claims come from the six small probes only.
- **Reliance on the implicit run (3.4).** Whether any corpus file depends on a no-argument plot simulating by itself was not counted.
- **Teaching scripts.** Most of the 49 teaching scripts were counted, not read. Some carry old paths and may be less current than the course notebooks; the cited course notebooks and the tutorials were weighted more.
- **DESIGN.** Read in targeted parts, not in full. A ruling the reviewer did not find may make another of these frictions deliberate; `docs/plans/` was not searched for rulings.
- **Call-site numbers.** "Call sites affected" are estimates from the same mechanical counts, not from a trial migration.
- **`teaching: control/lqg_monte_carlo.py`.** Whether it writes the padded `R` of finding 3.8 was not checked.
- **Tutorial prose.** For the core and advanced notebooks only the code cells were read, so "no tutorial says X" is firm for the basics and for `add_input_port` (searched), less firm for prose elsewhere.
