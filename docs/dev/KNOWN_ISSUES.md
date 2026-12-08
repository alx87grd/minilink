# Known issues

Defects and surprising behaviour a user can hit in the code today, each reproduced. An entry
names the symptom, a minimal reproduction, a workaround, and the workboard row that fixes it
(or the design question it waits on, in [QUESTIONS.md](QUESTIONS.md)). The fix is planned work
in [TODO.md](../plans/TODO.md); this list is the index, and an entry leaves it when its fix
lands. Last checked against the code: 2026-12-04, every entry read in the code and the NumPy-only ones
reproduced (a cloud machine without JAX or SciPy); the
full reproduction, 2026-11-18 (NumPy 2.5, JAX 0.12).

## Composition and control

### `ComputedTorque` cannot drive an underactuated plant
- **Symptom:** `ComputedTorque(CartPole()) @ CartPole()` fails at wiring: "Port dimension
  mismatch: controller:u has dim 2, plant:u has dim 1". The law outputs one torque per
  coordinate, which fits only when `B = I`; the boat and the 3-D plane (body-frame velocities)
  are refused as not mechanical.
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

### A discretized plant run with a finer `dt` fails
- **Symptom:** `discretize(Pendulum(), 0.1).compute_trajectory(tf=0.5, dt=0.01)` raises
  `ValueError: x must have shape (n, N) where N == t.size`. The run integrates a copy refined
  to ten substeps a period (`with_steps`), while the count of dense points it keeps is read
  from the original block's one substep (`dense_points_of`,
  `simulation/discrete/step_runs.py`). Without `dt=`, or with `compute_rollout(5, dt=0.01)`,
  the run is right. Reproduced on NumPy, 2026-12-08.
- **Workaround:** put the substeps in the block, `discretize(plant, 0.1, substeps=10)`, and
  run it without `dt=`; or `compute_rollout(n_steps, dt=0.01)`.
- **Fix:** TODO §3, the D3 hardening row "A discretized plant run with a finer `dt`".

### `LongitudinalTorqueCar` does not converge on a fixed step near standstill
- **Symptom:** from its default start (0.01 m/s), `LongitudinalTorqueCar().compute_trajectory(
  tf=2.0, solver="rk4")` gives another wheel speed at each step tried: 0.0, 0.056 and
  0.034 rad/s at `dt` = 1 ms, 0.1 ms and 0.01 ms. The wheel-slip mode near zero speed is far
  faster than the steps. Reproduced on NumPy, 2026-12-08.
- **Workaround:** an adaptive solver, `solver="scipy"`, which gives 0.033 rad/s.
- **Fix:** TODO §1.14, the row "`LongitudinalTorqueCar` near standstill".

### A continuous loop's `record="all"` leaves out the plant's input
- **Symptom:** for a continuous loop `controller @ plant`,
  `loop.compute_trajectory(tf=1.0, record="all")` records `controller:u`, `plant:x` and
  `plant:y` but not `plant:u`, and `traj.of("plant").u` is empty. The sampled loop
  `(controller % 0.05) @ plant` records `plant:u`, and so does `problem.evaluate(...,
  trajectories=True)`. Reproduced on NumPy, 2026-12-08.
- **Workaround:** read the signal wired to the plant's input (`traj.signals["controller:u"]`
  here), or score the loop with `problem.evaluate(controller, trajectories=True)`.
- **Fix:** TODO §3, the D3 hardening row "The plant's input in a continuous loop's record".

## Planning

### The grid-world notebook names the loop engine with `backend=`
- **Symptom:** teaching's `dynamic_programming/grid_world_value_iteration.ipynb` suggests
  uncommenting `backend="loop"` to run the per-node loop; the planner then refuses the
  backend. The engine is chosen by `method=` (`"table"` or `"loop"`); `backend=` picks the
  array module (`"numpy"` or `"jax"`).
- **Workaround:** `DynamicProgrammingPlanner(..., method="loop")`.
- **Fix:** the notebook's edit on teaching's `core-simplification` branch, which passes
  `method="loop"`.

### A tree search that never leaves its root cannot be scored
- **Symptom:** when an RRT or RRT* result is the root alone, `problem.evaluate(solution)`
  raises `ValueError: u_seq must have shape (N, 1), got (222, 0)`. Two ways to get there, on
  the pendulum (`x0 = [0, 0]`, horizon 10 s, `X` and `U` the plant's boxes, a quadratic
  cost): the start already in the goal set (`Xf = BallSet([0, 0], 0.3)`, RRT*: `success`
  true), or a search that adds no edge (`Xf = BallSet([π, 0], 0.3)`,
  `RRTStarPlanner(problem, seed=0, max_iterations=300)`, or RRT with `max_iterations=0`:
  `success` false, the best effort the root). The plan is one sample with no step
  (`solution.dt` is `None`), and `Tree.extract_trajectory` builds its input with no channel
  (`u` of shape `(0, 1)`), which the controller's `TrajectorySource` carries. The record
  itself is right: `solution.record.J` is `NaN`. Reproduced on NumPy, 2026-12-08.
- **Workaround:** check `solution.trajectory.x.shape[1] > 1` before scoring; for a search
  short of its goal, more iterations (`max_iterations=`).
- **Fix:** TODO §3, the D3 hardening row "A tree search whose result is the root alone":
  the root-only path holds the plant's nominal input.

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
  `1e-3` in `tests/unittest/test_differentiable_loops.py`), or `warm_start=False`; for poles,
  a gradient-descent MPC (`method="gd"`) rather than Adam.
- **Fix:** **The MPC's "no plan yet" flag** (TODO §1.1).

### Value iteration on a time-varying plant differs between NumPy and JAX
- **Symptom:** a `DynamicProgrammingPlanner` on a finite horizon, with a plant whose `f`
  reads `t`, gives a different cost-to-go on `backend="numpy"` and `backend="jax"` (a
  pendulum forced by `2 sin(3t)`, `t0 = 0.7`, horizon 2 s, a 15 × 15 grid, 5 inputs,
  `dt = 0.1`: `J` summed over the grid 8522.32 on NumPy, 8727.43 on JAX). The JAX engine
  builds its transition tables once, at the final time, and uses them on every stage
  (`solution.record.frozen_at` says so); NumPy, on a grid without `precompute`, builds them
  at each stage's time. Reproduced 2026-12-08, JAX.
- **Workaround:** `backend="numpy"` for a plant that depends on time.
- **Fix:** TODO §3, the D3 hardening row "Value iteration on JAX at each stage's time".

### Value iteration with nearest interpolation differs between NumPy and JAX
- **Symptom:** a `DynamicProgrammingPlanner(..., interpolation="nearest")` gives another
  cost-to-go on `backend="jax"` than on NumPy at some nodes: an arrival exactly halfway
  between two nodes is rounded away from zero on JAX and to the even index on NumPy, so
  the two read different nodes. Reproduced on a 15 × 15 pendulum grid, 5 actions,
  `dt = 0.1`: 28 of 225 nodes differ after two sweeps, 2026-12-08. Linear interpolation,
  the default, agrees.
- **Workaround:** `interpolation="linear"`, or `backend="numpy"` with nearest.
- **Fix:** TODO §3, the D3 hardening row "Value iteration's nearest node on JAX".

### A hand-wired loop on a discretized plant cannot be scored
- **Symptom:** a `SampledDiagramSystem` wired by hand, `Gain(K) % 0.1` around
  `discretize(Pendulum(), 0.1)`, is refused by `problem.evaluate(loop)`: "the loop has no
  plant integrated inside its period to carry the stage cost (...): discretize the plant with
  solver='rk4' or 'euler' to score the loop". The plant is already integrated by RK4, so the
  advice cannot be followed. The same loop around the continuous `Pendulum()` is scored.
  Reproduced on NumPy and JAX, 2026-12-08.
- **Workaround:** wire the continuous plant into the loop (the sampled loop integrates it), or
  score the law itself, `problem.evaluate(Gain(K) % 0.1)`.
- **Fix:** TODO §3, the D3 hardening row "A hand-wired loop on a discretized plant".

### A cost of shape `(1,)` is reported as "not JAX-traceable"
- **Symptom:** a `CostFunction` whose `g` returns an array of shape `(1,)` (for instance
  `xp.reshape(x @ x + u @ u, (1,))`) makes `TrajectoryOptimizationPlanner(...,
  backend="jax")` raise `RuntimeError: MathematicalProgram function 'J' is not
  JAX-traceable`, though the cost traces; the real fault, the shape, is only in the chained
  exception. On NumPy the same cost fails with NumPy's own "only 0-dimensional arrays can be
  converted to Python scalars". Reproduced on the pendulum, direct collocation and single
  shooting, 2026-12-08.
- **Workaround:** return a scalar from `g` and `h` (`x @ x + u @ u`, or `value[0]`).
- **Fix:** TODO §3, the D3 hardening row "A cost's shape checked before its trace".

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

### A gradient in a time-shaped parameter fails when `t` is a Python float
- **Symptom:** `jax.grad` of `Sine().h(x, u, t, params)` in `params["omega"]` (or `"phase"`)
  raises `TracerArrayConversionError` when `t` is a Python float such as `0.3`: the block
  picks its array module from `t` alone, so the traced parameter meets NumPy. With `t` a JAX
  array the gradient is right. The independent test review reports the same failure for the
  time grid of a scheduled `QuadraticField` (`matrix_at`). `Sine` reproduced 2026-12-03, JAX,
  a cloud machine.
- **Workaround:** pass `t` as a JAX array (`jnp.asarray(0.3)`); a compiled evaluator already
  does.
- **Fix:** **The array module read from the parameters too** (TODO §1.1).

## Tooling

### The basin of a region of attraction takes minutes without JAX
- **Symptom:** `plot_region_of_attraction(sys, region, basin=True)` simulates one run per
  point of a 201 × 201 plane. With JAX the runs are one batched, compiled call; on NumPy
  they run state by state, about ten minutes for the saturated pendulum loop (a cloud
  machine, 2026-11-25), with nothing printed meanwhile.
- **Workaround:** install JAX (`pip install "minilink[full]"`), or draw without `basin=True`.
- **Fix:** the hardening row of TODO §3 ("The basin plot on NumPy"): a coarser plane on
  NumPy, or one vectorized NumPy rollout over the plane.
