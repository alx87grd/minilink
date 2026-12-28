# Known issues

Defects and surprising behaviour a user can hit in the code today, each reproduced. An entry
names the symptom, a minimal reproduction, a workaround, and the workboard row that fixes it
(or the design question it waits on, in [QUESTIONS.md](QUESTIONS.md)). The fix is planned work
in [TODO.md](../plans/TODO.md); this list is the index, and an entry leaves it when its fix
lands. Last checked against the code: 2026-12-08, every entry read in the code and the NumPy-only ones
reproduced (a cloud machine without JAX or SciPy); the
full reproduction, 2026-11-18 (NumPy 2.5, JAX 0.12).

## Composition and control

### `ComputedTorque` cannot drive an underactuated plant
- **Symptom:** `ComputedTorque(CartPole()) @ CartPole()` fails at wiring: "Port dimension
  mismatch: controller:u has dim 2, plant:u has dim 1". The law outputs one torque per
  coordinate, which fits only when `B = I`; the boat (body-frame velocities)
  is refused as not mechanical.
- **Workaround:** a fully actuated plant, or the allocation `u = B⁺ τ` in a custom block.
- **Fix:** the one-mechanical-family work (TODO §2, S32), postponed until the maintainer
  reviews the mechanical hierarchy: a model-based law then refuses an underactuated plant at
  construction, with a clear message.

### A misspelled key in a block's `params` is ignored
- **Symptom:** `plant.params["mass_typo"] = 3.0` is accepted; the block keeps reading its own
  keys, so the change has no effect and nothing says so.
- **Workaround:** a checked spelling: every tree a tool or a composite takes is checked
  against the structure it enters, so `problem.params = p`, `planner.solve(params=p)` or
  `sim.solve(params=p)`, with `p` a copy of the tool's own tree edited, raises on a misspelled
  key and names the known ones. Or read the key back (`plant.params["m"]`) after a change.
- **Fix:** none: the bare item write on a leaf stays a plain dict write, by the maintainer's
  ruling of 2026-11-05 (DESIGN §4, "Parameters", rule 5).

## Simulation

### `LongitudinalTorqueCar` does not converge on a fixed step near standstill
- **Symptom:** from its default start (0.01 m/s), `LongitudinalTorqueCar().compute_trajectory(
  tf=2.0, solver="rk4")` gives another wheel speed at each step tried: 0.0, 0.056 and
  0.034 rad/s at `dt` = 1 ms, 0.1 ms and 0.01 ms. The wheel-slip mode near zero speed is far
  faster than the steps. Reproduced on NumPy, 2026-12-08.
- **Workaround:** an adaptive solver, `solver="scipy"`, which gives 0.033 rad/s.
- **Fix:** TODO §1.14, the row "`LongitudinalTorqueCar` near standstill".

## Planning

### The grid-world notebook names the loop engine with `backend=`
- **Symptom:** teaching's `dynamic_programming/grid_world_value_iteration.ipynb` suggests
  uncommenting `backend="loop"` to run the per-node loop; the planner then refuses the
  backend. The engine is chosen by `method=` (`"table"` or `"loop"`); `backend=` picks the
  array module (`"numpy"` or `"jax"`).
- **Workaround:** `DynamicProgrammingPlanner(..., method="loop")`.
- **Fix:** merged in teaching's `dev`, which passes `method="loop"`; it reaches teaching's
  `main` with the next release pin.

### An MPC loop linearized at rest misses its warm start
- **Symptom:** an MPC block marks "no plan yet" by its memory equal to the default guess
  (`warm_guess`: `fresh = all(z == z_default)`). At rest the real plan equals that guess, so
  `linearize_matrices(loop, method="jax")` at the zero state differentiates the "no plan"
  branch and finds no dependence on the memory, while `method="fd"` steps off it and finds
  the shift (≈ 1 on the diagonal): the two Jacobians differ by up to 1 on the pendulum with a
  network inside and a gradient-descent MPC around it (found 2026-12-03). With an Adam MPC the
  same point is also singular: Adam's step divides by the gradient's size, which vanishes at
  rest (JAX and finite differences then differ by about 10⁵).
- **Workaround:** linearize with the memory holding a plan (its entries off the default guess,
  `1e-3`), or `warm_start=False`; for poles,
  a gradient-descent MPC (`method="gd"`) rather than Adam.
- **Fix:** **The MPC's "no plan yet" flag** (TODO §1.1).

### MPPI refuses a plant whose matrices are lists
- **Symptom:** `MPPIPlanner(problem, dt=0.1).solve()` on `LTISystem([[0.0]], [[1.0]])`
  raises JAX's `TracerArrayConversionError`: the lists stay lists in the plant's `params`,
  and the traced solve cannot turn them into arrays. Trajectory optimization accepts the same plant.
- **Workaround:** arrays: `LTISystem(np.array([[0.0]]), np.array([[1.0]]))`.
- **Fix:** **A plant's list matrices under MPPI** (TODO §1.1).

### Value iteration on a precomputed grid freezes a time-varying plant
- **Symptom:** `StateSpaceGrid` precomputes one transition table by default
  (`precompute=True`) and value iteration reads it at every stage, so a plant whose `f` reads
  `t` is solved as if time stood still, at `t = 0` on `backend="numpy"` and at the final time
  on `backend="jax"`: the two cost-to-go differ, and neither is the time-varying plant's.
  `solution.record.frozen_at` names the final time on both. Reproduced on a pendulum forced
  by `2 sin(3t)`, 2026-12-25.
- **Workaround:** `precompute=False` on the grid, with a finite horizon: the tables are built
  at each stage's time, the same on both backends.
- **Fix:** TODO §3, the D3 hardening row "The time a precomputed value-iteration grid is read
  at".

## Messages and small surprises

### A linear model's matrices are methods
- **Symptom:** `plant.linearize().A` is a bound method; the matrix is `plant.linearize().A()`.
  A student who writes `np.linalg.eigvals(lin.A)` gets NumPy's "0-dimensional array given";
  the library's own verbs (`lqr_gain(lin.A, …)`, `controllability_matrix`, the linear
  analysis on arrays) refuse it with the call to write, `sys.A()`.
- **Workaround:** call it: `lin.A()`, `lin.B()`.
- **Fix:** none: the matrices stay methods `A(t, params)` on every linear model (the
  maintainer's ruling 11 of 2026-11-10), and NumPy's own message cannot name the call.

## The compiled evaluators

### A compiled evaluator's `jacobian` reads the system's live numbers, its `f` the compiled ones
- **Symptom:** after `ev = plant.compile()` and `plant.params["m"] = 5.0`, `ev.f(x, u, t)` is
  unchanged (the numbers frozen at the compile) but `ev.jacobian("f", "x", x, u)` changes: with
  `params=None` it reads the system's current numbers. Its docstring says it reads the compiled
  ones. Reproduced on `Pendulum`, NumPy, 2026-11-12.
- **Workaround:** pass `params=ev.params` to `jacobian`, or compile again after changing a number.
- **Fix:** none planned yet; found by the check of the core notebooks.

### An evaluation's rates are float32 beside float64 costs
- **Symptom:** on the JAX backend `evaluation.feasibility_rate`, `reachability_rate` and
  `success_rate` are float32 (a mean of booleans), while `mean`, `std` and `worst` are
  float64. Reproduced 2026-11-12.
- **Workaround:** `float(evaluation.feasibility_rate)`.
- **Fix:** none planned yet.
