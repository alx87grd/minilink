# The planning problem and trajectory optimization, designed from scratch

**What it is:** the clean-room design of the area "the planning problem and trajectory
optimization" (PLAN.md §4): the problem, the one judge that scores a controller on it, the
solution and the planner base, trajectory optimization, and the program and optimizer it lowers
to. Written before the area's library code was opened (PLAN.md §3, step 2); the inputs were the
two requirement inventories, `context.md`, the requirement scripts, the tutorials' own API
tables (the public surface as a reader meets it), CONSTITUTION and RULES.  
**Out of the area, used as given:** the core (`System`, diagrams, compile, `Trajectory`, costs,
sets, distributions, fields), the simulator, the other planners (LQR, value iteration, RRT, MPPI,
RL) and the MPC block. The MPC and MPPI are the other planners' area; the face a planner offers
the MPC is this area's, so it is designed here.

## 1. The requirements of the area

### 1.1 Hard (the 14 example scripts and the 20 course notebooks)

| Need | Who | What it asks of the area |
| --- | --- | --- |
| A problem: system, start, cost, horizon, `X`, `U`, `Xf` | every planning script; 11 course notebooks | `PlanningProblem(sys, x0=, cost=, horizon=, X=, U=, Xf=)`; `x0` a point, a `Gaussian` or a `Uniform`; `horizon` a number or `inf`; `Xf` a `SingletonSet` or a `BallSet` |
| Failure and discount | the DP notebooks (`penalize_failure=True`, `failure_cost=200`), drone `horizon=inf` | a failure charge on a run that leaves the sets; an infinite horizon |
| Disturbances | `cartpole_lqg` | `disturbances={"d": WhiteNoise, "n": WhiteNoise}` |
| `replace` | `pendulum_compare_planner` (`horizon=None`, `x0=Uniform`) | a derived problem |
| One judge | `pendulum_compare_planner`, `cartpole_lqr`, `pendulum_value_iteration_vs_lqr(_vs_rl)`, `cartpole_lqg`, `drone_*` | `problem.evaluate(controller, dt=, n_trials=, key=, backend=, episode_length=)`; `problem.compare(**entries, n_trials=, dt=, episode_length=, key=, backend=)`; `print(comparison)`, `comparison[name]`, the four comparison plots |
| The compiled score `J(p)` | `pendulum_pid_autotuning` | `J = problem.compile(pid % DT @ plant, substeps=1)`; `J.params`, `J.evaluate(p)`, `J.trajectory(p)`, `jax.grad(J)(p)`, `J.program(wrt, params=p)`, `program.unpack(z)`, `J.loop` |
| Trajectory optimization | `cartpole_swingup_trajopt`, `pendulum_compare_planner`, `racecar_dynamic_mpc`, `cartpole_lqr`, `racecar_toward_mpc` | `TrajectoryOptimizationPlanner(problem, n_steps=, transcription="direct_collocation", backend="jax"\|"numpy", method="slsqp"\|"ipopt", options={"maxiter", "ftol"})`, `solve(verbose=)`, `solution.trajectory`, `planner.plot_trajectory()`, `planner.animate()` |
| The planner in an MPC | `racecar_dynamic_mpc`, `racecar_toward_mpc` | the MPC block solves the planner again each tick from the measured state, warm-started |
| The optimizer | `pendulum_pid_autotuning` | `Optimizer(program, method="auto").solve()`, `best.z` |
| Planner views | DP notebooks, `pendulum_value_iteration` | `planner.controller`, `planner.cost_to_go(x)`, `planner.plot_control_law(trajectory=)`, `planner.plot_trajectory()` (the base class) |
| `ipopt` | `cartpole_lqr` (when `cyipopt` is installed; not here) | a second NLP solver behind the same `method=` |

### 1.2 Soft (tutorials; reported, not designed in)

`single_shooting` with `method="adam"`, `n_iterations=` (a fixed-count solve that traces under
`grad`, the differentiable MPC of `advanced/05` and `core/08`); the planner's compiled face
written by hand (`core/08`); `live_plot=True` (the showcase); `program_evaluator` and its
`grad_J`, `jac_h`, `constraint_violations` (`core/07`); `Optimizer` methods `"gd"`, `"l-bfgs"`,
`"adam"` by name and `as_step_system()` (`core/07`); `criterion`, `X0`, `cost_bound`,
`failure_cost_at`, `goal_point`, `horizon_kind`, `drawn_paths`, `realize`, `sample_params`,
`nominal`, `discount_factor` and the native `StepPlanningProblem` (`core/05`);
`Evaluation.cvar`, `Comparison.difference` (`core/06`); `PlanningSolution.params`, `.family`
(`core/08`); `distributions=` (laws over parameters, `core/05`, `core/06`).
`multiple_shooting`: no script, no tutorial.

### 1.3 What the direction asks (PLAN.md §1)

- **The fair comparison ranks first** (ROADMAP §5): one problem, every planner, one judge.
  The judge, `evaluate`/`compare`, is the area's centre, not a convenience.
- **The spine:** a `System` rolled out to a `Trajectory`, scored by a cost, lowered to a
  `MathematicalProgram`, solved by the `Optimizer`. Trajectory optimization and controller tuning
  are two lowerings to the same program.
- **Planned, do not design out:** identification (C4) as "the program export with a data cost"
  (`J.program` with another cost); iLQR from parts (after v1.0); native solvers beyond the proof
  of concept (the fixed-count solve that traces); the stochastic problem and MPPI's stochastic
  branch (laws on the problem); `LQGPlanner`.
- **GRO860** lists trajectory optimization with collocation and shooting as a topic row
  (ROADMAP §4.1); the course notebooks use collocation only. GMC714 lists
  `TrajectoryOptimizationPlanner` on a pendulum and a cart-pole.
- **Workbench** writes `transcription="direct_collocation"` 15 times, `method="slsqp"` 11,
  `method="ipopt"` 3, `method="gd"` 1, `backend="jax"` 14.

## 2. The mathematics the area owes

**The problem** (the optimal-control textbook's, Bertsekas, Kirk):

    min  J = ∫_{t0}^{t0+T} e^{−ρ(t−t0)} g(x, u, t) dt + e^{−ρT} h(x(t0+T))
    s.t. ẋ = f(x, u, t; p),  x(t) ∈ X,  u(t) ∈ U,  x(t0) = x0 ~ law,  x(t0+T) ∈ Xf

stochastic by its parts: a law where a number goes (the start, a parameter), a noise block on a
port.

**The judge** (Monte Carlo): for draws ω_i of the laws, close the loop, run it on a grid
t_k = t0 + k Δt, k = 0…N, and score each run

    J_i = Σ_{k<N} e^{−ρ(t_k−t0)} g(x_k, u_k, t_k) Δt + e^{−ρT} h(x_N)      (the rectangle rule of a held input)
    J_i ← J_i + c_fail · 1[run left X or U, or missed Xf, or is not finite]   (when a failure cost is set)

then report the mean, the spread and the worst over i.

**Trajectory optimization, direct collocation** (Kelly 2017, §3, the trapezoidal method):
the decision vector holds the knots, z = (x_0 … x_N, u_0 … u_N), h_k = T / N, and

    min  Σ_{k<N} (h/2) (w_k g_k + w_{k+1} g_{k+1}) + e^{−ρT} h(x_N),     w_k = e^{−ρ(t_k−t0)}
    s.t. x_{k+1} − x_k − (h/2)(f_k + f_{k+1}) = 0        (the defects)
         x_0 = x0,   x_N ∈ Xf,   x_k ∈ X,   u_k ∈ U

The control between knots is linear, so the plan's open-loop replay is a source with a linear
hold: the controller the planner hands out is the input the collocation assumed.

**Single shooting** (soft): z = (u_0 … u_{N−1}), x_k by the integrator, the same quadrature;
`Xf` and `X` become residual and margin rows of the rolled-out states. No defect rows, so a
first-order method with a box projection solves it, in a fixed count that traces.

**The program** (Nocedal & Wright's notation with the library's letters):

    min_z J(z; p)   s.t.  h(z; p) = 0,  g(z; p) ≥ 0,  lower ≤ z ≤ upper

## 3. The design: public calls

### 3.1 `PlanningProblem`, a record with a few verbs

```python
problem = PlanningProblem(
    sys, *, x0=None, cost=None, horizon=None, X=None, U=None, Xf=None, t0=0.0,
    discount_rate=0.0, failure_cost=None, disturbances=None, distributions=None,
)
problem.replace(**changes)          # a derived problem
problem.nominal()                   # every law at its mean
problem.sample_x0(key, n=None)      # draws of the start
problem.params                      # the numbers by role: "x0", "t0", "plant", "cost", the sets'
problem.discretize(dt, solver="rk4")  # the step view the tick-by-tick planners read
```

- `x0` is a point or a `Distribution`; `problem.x0` reads the point (the law's mean). The start
  constraint is the support of the law; no separate `X0`.
- `horizon` `None` or `inf` is the infinite horizon; no `horizon_kind()` (one comparison,
  `math.isinf`, at the two call sites that need it).
- **`failure_cost=None | float` replaces the pair `penalize_failure` + `failure_cost`.** A number
  turns the charge on; `None` is off. "The cost bound as the failure cost" stays a one-line call
  a planner makes (`failure_cost=problem.cost_bound()`), not a hidden default. This is a public
  change (the DP notebooks pass both today), so it is the maintainer's.
- No `criterion=`: the judge reports the mean, the spread, the worst and a CVaR side by side;
  the objective a program minimizes is the mean. A risk-averse tuning program is
  `Optimizer(J.program(...))` on another reduction, the day a script asks for it.
- `disturbances=` are noise blocks on the plant's ports, `distributions=` laws in the parameter
  tree's shape. The second has no hard user; it stays because the stochastic problem is the
  v0.3 core's identity and costs about ten lines (the draw of a tree of laws).

### 3.2 The one judge

```python
evaluation = problem.evaluate(controller, dt=None, *, n_trials=None, key=0,
                              solver="rk4", backend="auto", episode_length=None,
                              trajectories=False)
comparison = problem.compare(dt=None, *, n_trials=None, key=0, ..., **entries)
J = problem.compile(controller, dt=None, *, solver="rk4", substeps=1, backend="auto",
                    episode_length=None)
J(p); J.params; J.evaluate(p); J.trajectory(p); J.realize(key, n_trials); J.loop
program = J.program(wrt, bounds=None, *, params=None)   # program.unpack(z) -> p
```

- `controller` is a block (`@` closes it), a source (`>>` drives the plant), a
  `PlanningSolution` (its controller and its own `dt`), or a loop already built with a `plant`.
- `compile` is the research face of the same judge: one closed loop compiled once, its score a
  pure function of one parameter tree, so `jax.grad(J)` and `J.program` reach any number in the
  loop. `evaluate` is `compile(...).evaluate(J.realize(key, n_trials))`, nothing more.
- `Evaluation` is a frozen record, one row per run: `raw_cost`, `J`, `feasibility_margin`,
  `failed`, `reachability_margin`, `reached`, `x0`, `trajectories`; statistics as properties:
  `n_trials`, `objective` (the mean), `mean`, `std`, `worst`, `cvar(alpha)`, `success_rate`.
- `Comparison` is a frozen record of solutions and evaluations by name: `print`, `[name]`, and
  the four views (nominal and simulated trajectories, control laws, cost-to-go fields), which
  draw through the graphics area.

### 3.3 `PlanningSolution` and the planner base

```python
PlanningSolution(problem, controller, trajectory=None, cost_to_go=None, record=None, dt=None)
solution.success; solution.open_loop
solution.plot_trajectory(); solution.animate(); solution.plot_control_law(); solution.plot_cost_to_go()

class Planner:            # problem, last_solution; solve() is the planner's one verb
    controller; cost_to_go(x, t=None); plot_trajectory(); animate(); plot_control_law(); plot_cost_to_go()
```

The base holds the problem and the last solution (RULES 2.4) and delegates its views to it;
nothing else. No parameter tree on the base, no `dt` property of its own (the solution carries
the step its score integrates on), no `family` string (the record's class names the family).

### 3.4 Trajectory optimization

```python
planner = TrajectoryOptimizationPlanner(
    problem, *, n_steps, transcription="direct_collocation", method="slsqp",
    backend="numpy", options=None, n_iterations=None, **method_numbers,
)
solution = planner.solve(*, params=None, z0=None, verbose=False)
```

- **One class, two transcriptions** (hard cut: one). A transcription is three functions of
  `(z, p)`, written once on `xp`: `unpack(z) -> (X, U)`, the objective, the constraint rows.
  Direct collocation is the course's and the research scripts'; single shooting is the
  textbook's contrast and the one a fixed-count first-order solve can run (no defect rows), which
  is what the differentiable MPC of the tutorials leans on. Multiple shooting has no user.
- **The pure face is the planner's own methods**, not a second compiled object:

  ```python
  z0 = planner.initial(p)                 # the default guess at p
  z, status = planner.solve_z(p, z0)      # pure: a solve as a function of (p, z0)
  u = planner.command(z, t)               # the plan's input at t (linear between knots)
  z_next = planner.shift(z, t)            # the plan rebased to start at t, tail held
  solution = planner.solution(z, p, status)  # the host-side PlanningSolution of z
  ```

  `solve()` is `solution(*solve_z(p, initial(p)))`. A planner may keep its last solution for
  its views (RULES 2.4) and still offer pure methods: they read only their arguments and the
  planner's frozen structure. The MPC block calls these five; MPPI offers the same five.
- The plan's parameter tree `p` is the problem's: `"x0"`, `"t0"`, `"plant"`, `"cost"`, the sets'.
  An MPC binds `"x0"` (and any leaf, `"cost.x_bar"`) to a port.
- Options, and why: `n_steps` (the grid; no default, the reader chooses it); `transcription`;
  `method`, `options`, `n_iterations`, `**method_numbers` passed to the `Optimizer` unchanged;
  `backend` (`"numpy"`: the program's derivatives by SciPy's finite differences; `"jax"`: by
  autodiff, compiled once). Not kept: `use_hessian` (no user, SLSQP takes no Hessian),
  `feasibility_tol` (a module constant), `guess=` (the face's `z0`), `live_plot`,
  `record_history`, `callback` (soft; `live_plot` is the showcase's, middle point).
- The solution: the controller is `TrajectorySource(t, U, hold="linear")`, the trajectory the
  knots, the record `TrajectoryOptimizationRecord(J, success, n_iterations, solve_time_s,
  max_equality_violation, min_inequality_margin, z)`.

### 3.5 The program and the optimizer

```python
program = MathematicalProgram(n_z, J, h=None, g=None, lower=None, upper=None,
                              params=None, backend="numpy", z0=None)
result = Optimizer(program, z0=None, *, method="auto", options=None, n_iterations=None,
                   **method_numbers).solve(*, params=None, z0=None, verbose=False)
result.z; result.J; result.success; result.n_iterations; result.solve_time_s
```

- The program is a frozen record of pure functions. Its derivatives are made in one place, when
  the optimizer binds it: `jax.grad`/`jax.jacfwd` on a JAX program, SciPy's finite differences
  (no Jacobian passed) on a NumPy one. No evaluator class: the optimizer's few lines that wrap
  `J`, `h`, `g` into the solver's callables are the evaluator.
- `method`: `"slsqp"` (SciPy; constrained), `"l-bfgs"` (SciPy; unconstrained or box),
  `"ipopt"` (optional `cyipopt`; constrained, large), `"adam"` and `"gd"` (native, a fixed
  count `n_iterations` as one `lax.scan` on JAX, projected on the box; the RL update and the
  differentiable solve), `"auto"` (`l-bfgs` without constraint rows, else `slsqp`).
  `"trust-constr"`: no user (light trim only).
- `options` is the external solver's dict; the native methods' numbers are keywords.

## 4. Internal pieces

| File | Holds | Estimate |
| --- | --- | ---: |
| `problem.py` | `PlanningProblem`, its tree, the draws of its laws, `discretize` (the step view: `transition`, `terminal`, `rollout`) | 220 |
| `judge.py` | `compile` (the loop, its run grid, the score of one tree), `Evaluation`, `evaluate`, `compare`, `Comparison` (numbers and `print`; the plots call the graphics) | 330 |
| `solution.py` | `PlanningSolution`, `Planner` base | 110 |
| `trajopt.py` | the two transcriptions, the planner and its face, its record | 300 |
| `program.py` | `MathematicalProgram`, `Optimizer`, `OptimizationResult`, the SciPy, Ipopt and native methods | 260 |
| **total** | | **~1 220** |

The judge closes and compiles the loop through the core (`controller @ plant`, `loop.compile`,
the evaluator's `rollout`), and the trajectory optimization calls the plant's compiled `f`: the
area owns no integrator and no compiler.

## 5. Choices made, with the reason

1. **One judge, two faces.** `evaluate` for the student, `compile` for the gradient and the
   program; the same score, so a tuned number and a reported number never disagree.
2. **The planner is its own pure face.** A second object (`compile()` → a compiled planner)
   exists to freeze structure and offer pure methods; the planner already freezes its structure
   at construction, so the methods can live on it. One class fewer, one verb fewer.
3. **Collocation is trapezoidal with a linear control**, the textbook's first method, and the
   open-loop controller replays the same linear input. Hermite–Simpson is more accurate per knot;
   it is a later choice if a script needs it.
4. **The rectangle rule in the judge**, the quadrature of a held input: the score of a sampled
   controller is exactly its stage costs, the quantity a step problem and value iteration sum.
5. **No evaluator layer between the program and the solver.** The program's functions and their
   derivatives are the evaluator.
6. **The failure charge is one number**, `failure_cost`, and the criterion a statistic of the
   evaluation, not a problem option.
7. **The step view is a method**, `problem.discretize(dt)`, not a second problem class with its
   own constructor: every step problem a requirement builds is a continuous problem on a clock.

## 6. What the prototype proves (PLAN.md §3, step 3)

Four scripts, the most demanding of the area, run through the prototype and through today's
minilink, seeded, numbers side by side (`run_requirements.py`):

1. `examples/cartpole_swingup_trajopt.py`: direct collocation on JAX with SLSQP, a singleton
   `Xf`, state and input boxes; then today's `lqr_trajectory` on the prototype's plan.
2. `examples/pendulum_pid_autotuning.py`: `problem.compile` of a sampled loop, `J(p)`, its
   gradient, `J.program`, `Optimizer(method="auto")`, the tuned score.
3. `examples/pendulum_compare_planner.py`: the judge on five entries from three areas (today's
   LQR, value iteration, RRT and `lqr_trajectory`, the prototype's trajectory optimization on
   NumPy), nominal and over 100 draws of a uniform start.
4. `examples/racecar_dynamic_mpc.py`'s planner in a receding horizon: the face's five methods
   driving the MPC loop on the dynamic racecar (the MPC block is outside the area; the prototype
   is checked by a hand-written receding loop on the same plant and by today's MPC block driving
   the prototype's face where the block's calls allow it).
