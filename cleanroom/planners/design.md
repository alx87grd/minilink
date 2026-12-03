# The other planners, designed from scratch

**What it is:** the clean-room design of value iteration, LQR as a planner, RRT, MPPI, the
MPC block and reinforcement learning, written from the requirements (the scripts, the course
notebooks, the textbook) before the current code of the area was opened.
**Inputs read:** cleanroom/PLAN.md, the two inventories and context.md, the requirement scripts
and notebooks of the area, CONSTITUTION, RULES, and DESIGN §6 for the contracts of the
neighbours this area plugs into (the problem, the solution, the planner base, the compiled
face of trajectory optimization). Not read: `minilink/planning/{dynamic_programming,search}`,
`path_integral.py`, `trajectory_optimization/mpc/`, `minilink/learning/`.

## 1. What the requirements ask of the area

The hard set (the 14 scripts and the 20 course notebooks) touches the area in five places.

| Method | Hard callers | What they call |
| --- | --- | --- |
| Value iteration | `examples/pendulum_value_iteration.py`, `examples/pendulum_compare_planner.py`; GRO860: `pendulum_value_iteration`, `grid_world_dynamic_programming`, `pendulum_value_iteration_vs_lqr`, `double_integrator_minimum_time`, `double_integrator_policy_evaluation`, `pendulum_cost_to_go_approximation`, `pendulum_value_iteration_vs_lqr_vs_rl` | `DynamicProgrammingPlanner(problem, x_grid=, u_grid=, dt=, tol=, max_iterations=, out_of_bound_cost=, gamma=, grid=)`; `solve(verbose=, record_history=)`; `solve_steps(n)`; `evaluate_policy(controller)`; `clean_infeasible_set()`; `plot_cost_to_go(jmax=, is_3d=, title=, field=)`; `plot_control_law(trajectory=)`; `animate_cost_to_go()`, `animate_control_law()`; `cost_to_go(x)`, `controller`, `grid`, `last_solution.record.{J, n_iterations}`. `StateSpaceGrid(problem, x_grid=, u_grid=, dt=, precompute=)` and its `states`, `x_levels`, `n`, `n_nodes`, `n_actions`, `dt`, `x_next`, `x_next_ok`, `interpolate(values, queries)`, `plot_cost_to_go(values, ...)`, `grid_from_array`, `slice_2d`. Only the NumPy table engine runs; `backend="jax"` and `backend="loop"` sit commented in two notebooks. Every problem is infinite-horizon. |
| LQR as a planner | `pendulum_compare_planner.py`; GRO860: `pendulum_value_iteration_vs_lqr`, `cartpole_lqr` (infinite and finite horizon), `pendulum_cost_to_go_approximation`, `pendulum_value_iteration_vs_lqr_vs_rl` | `LQRPlanner(problem).solve()`, `record.P`, `print(record)`, `controller`, `cost_to_go` in `problem.compare`. |
| RRT | `pendulum_compare_planner.py` | `RRTPlanner(problem, extender=KinodynamicExtender(controls=, horizon=, n_steps=), seed=, max_iterations=).solve()`. Tutorials add the default extender, `plot_tree`, `animate_search`. |
| MPC and MPPI | `racecar_dynamic_mpc.py`, `racecar_kinematic_mppi.py`; GRO501: `racecar_toward_mpc` | `ModelPredictiveController(planner, delay=, warm_start=)`, `(mpc % dt) @ plant`; `MPPIPlanner(problem, dt=, n_rollouts=, temperature=, noise=, control_cost=)`; `mpc_animation_overlays(traj, mpc, loop=, scene=, track=, samples=, trail=)`; `plant_run(traj, loop)`. Tutorials add `inputs={"x0": "y", "cost.x_bar": "r"}`, `problem.compile(mpc % dt)` traced, `plot_sampled_futures`. |
| Reinforcement learning | `drone_learns_to_fly.py`; GRO860: `drone_ppo`, `pendulum_value_iteration_vs_lqr_vs_rl`, `gymnasium_interface` (its native cells) | `ReinforcementLearningPlanner(problem, dt=, normalize=, n_rollouts=, n_steps_per_update=, gamma=, hidden=, method="ppo", episode_length=, batch_size=, learning_rate=)`; `solve(n_timesteps=)` continuing the training; `planner.actor` (the same block, trained in place, read before training), `controller`, `plot_learning_curve()`, `print(record)`. Only PPO runs. Tutorials add `features=`, `log_std_init=`, `seed=`. |

Not used by the hard set: a finite-horizon or receding value iteration beyond `solve_steps`;
value iteration on a step problem; tabular learning; REINFORCE, actor-critic and SAC; RRT*,
steering extenders, Dubins, the live search plot, the k-d tree nearest search;
`PlanFollower`; the function-approximation module (the approximation notebook writes its own
classes). Teaching scripts outside the course lists use RRT*, the steering extenders, the live
plot and `PlanFollower`; workbench uses MPPI, the MPC and its overlays.

## 2. The shape: one planner per textbook method, one controller block out

Every planner in the area is the same three lines a student reads in the notes:

```python
planner = <Method>Planner(problem, <structure and numbers>)
solution = planner.solve(<workflow>)
closed_loop = solution.controller @ plant      # or controller >> plant for a plan
```

The planner base, `PlanningSolution`, `problem.evaluate` and `problem.compare` are the
neighbours' (the trajopt area); this area adds one file per method, each written in the
three beats of RULES 5.3 with the method's loop in the body, and one small block per kind of
law handed out. Nothing in the area owns a registry, a backend switch or a shared engine.

### 2.1 Value iteration (`planning/dynamic_programming/`)

The textbook object is the discretized problem, then the Bellman backup on it.

- **`StateSpaceGrid(problem, x_grid, u_grid, dt, precompute=True)`**: the Markov decision
  problem built from the continuous one. Levels per axis on the boxes of `problem.X` and
  `problem.U` (`bounding_box()`), the nodes `states` (S, n), the actions (A, m), and when
  `precompute` the successor table `x_next = x + f(x, u) dt` (S, A, n) with its validity mask
  `x_next_ok` (inside the box and in `X`) and the stage cost table `G = g(x, u) dt` (S, A).
  Its one numerical service is `interpolate(values, queries)`, multilinear on the levels.
  Display helpers stay on it because the notebooks call them (`plot_cost_to_go(values)`,
  `grid_from_array`, `slice_2d`). It is public because two course notebooks build one and read
  its tables by hand (the Bellman residual, the complexity count): the discretization is a
  lesson, not plumbing.
- **`DynamicProgrammingPlanner(problem, x_grid=, u_grid=, dt=, grid=None, gamma=None,
  tol=, max_iterations=, out_of_bound_cost=None)`**: `solve()` is the backup loop in its body:

  ```python
  # Bellman backup: Q(x, u) = g dt + γ J(x + f dt), J = min_u Q, π = argmin_u Q
  J_next = grid.interpolate(J, x_next)                      # (S, A)
  J_next = np.where(x_next_ok, J_next, out_of_bound_cost)
  Q = G + gamma * J_next
  J_new = Q.min(axis=1)
  pi = Q.argmin(axis=1)
  ```

  until `max |J_new − J| < tol`. `gamma` defaults to the problem's `e^{−ρ dt}`;
  `out_of_bound_cost` to the problem's failure cost. `solve_steps(n)` runs `n` sweeps (the
  receding law). `evaluate_policy(controller)` runs the same backup with the law's own input at
  each node in place of the min (policy evaluation), and returns a `GridField`.
  `clean_infeasible_set()` caps the table at the failure cost, the one line
  `J = min(J, out_of_bound_cost)` (on by default in `solve`).
  `solve(record_history=True)` keeps `(J, π)` per sweep in the record for the two sweep
  animations.
- **What the solution holds:** `controller` a `LookupPolicy` (a static `System`, `u = π(x)`,
  the greedy input read on the grid, linear between nodes); `cost_to_go` a `GridField` (`J`
  read by `interpolate`, the failure cost off the grid); `record` with `J`, `pi`,
  `n_iterations`, `converged`, `history`.
- **Engines:** one, the vectorized table (NumPy). The double loop over nodes and actions is
  what `grid_world_dynamic_programming` writes by hand before calling the planner, so the
  library's copy of it teaches nothing the notebook does not; the JAX engine serves grids of
  four dimensions and more, which no requirement solves (the 4-D cart-pole script outside the
  course lists is its only caller). Both are kept out of the hard cut and priced in the
  spectrum: the maintainer has ruled the three-engine ladder deliberate, so this is his call.
- **Not built:** the finite horizon with its stage schedule, value iteration on a step
  problem, a time-varying grid (`precompute=False` is kept only as "build no tables", which is
  all the approximation notebook asks).

### 2.2 LQR as a planner (`planning/dynamic_programming/lqr.py`)

LQR is dynamic programming solved in closed form when `J` is quadratic, which is why it sits
beside value iteration and why the courses compare the two on one problem. The planner is an
adapter of about 60 lines over the control area's design functions: linearize the problem's
plant at the cost's `(x_bar, u_bar)`, read `(Q, R, S)` from its `QuadraticCost`, call `lqr`
(infinite horizon) or `lqr_finite_horizon` (finite), and hand out the controller block those
functions return, its `cost_to_go` the `QuadraticField` `(x − x̄)ᵀ P (x − x̄)` and a record
with `K`, `P`, the poles. No Riccati algebra lives here: it is the control area's.

### 2.3 RRT (`planning/search/`)

LaValle's loop, written in the body of `solve`:

```python
for i in range(max_iterations):
    # Sample: the goal with probability goal_bias, else a free state of X
    # Nearest: the tree node closest to the sample
    # Extend: the extender's edges from that node toward the sample; keep the closest valid one
    # Add: the edge's end as a new node, its parent the nearest
    # Goal: stop when the new node lies in Xf
```

- The tree is three parallel lists (states, parents, edges); an edge is a short
  `Trajectory` `(t, x, u)`. No node or tree class beyond what the plot reads.
- **`KinodynamicExtender(controls, horizon, n_steps)`**: forward-integrates each motion
  primitive from the node and returns the edges; the planner keeps the one ending closest to
  the sample. It is the only extender the hard set uses, and the textbook's kinodynamic RRT.
  The default extender (bang-bang on the input box) is that class built from `problem.U`.
- The plan is the concatenated edges, handed out as a held `TrajectorySource`; the record has
  `reached_goal`, `n_nodes`, `path_cost`.
- `plot_tree` draws the tree's edges and the path; `animate_search` replays the node order.
- **Not built:** RRT*, exact steering (straight line, Dubins), the live-plot callback, the
  k-d tree. They are the geometric-RRT chapter, priced in the spectrum.

### 2.4 MPPI (`planning/trajectory_optimization/path_integral.py`)

Williams et al.'s path-integral update, in the body of the solve:

```python
# V^k = U + ε^k,  ε^k ~ N(0, Σ)
# S^k = Σ_t c(x_t, v_t) + h(x_N) + γ Σ_t uᵀ Σ⁻¹ ε   (control_cost γ)
# w^k = exp(−(S^k − S_min) / λ) / Σ_j exp(−(S^j − S_min) / λ)
# U ← U + Σ_k w^k ε^k
```

The rollouts are one `vmap` over the `K` sequences of a `lax.scan` of the step
`x ← x + f(x, u) dt` (RK4 by `solver=`), with the problem's stage cost and the failure cost on
leaving `X`. JAX only: MPPI is a research-lane sampler, and a NumPy version would roll
`K × N` Python calls per tick. Its interface to the MPC is the same compiled face as
trajectory optimization's (`compile()` → `initial`, `solve(params, z0) → (z, status)`,
`shift`, `command`, `n_z`, `params`), so the MPC block never knows which planner it closes.
`z` is the held input sequence `U` with `t0` appended. For the sample fans of the animation,
the face also exposes `samples(params, z0, n)`, the same draw as the solve's.

### 2.5 The MPC block (`planning/trajectory_optimization/mpc/`)

A receding-horizon controller is, in the step algebra, three blocks: a static **solve**
`(y, z_prev) → z* = pv.solve(P(y), pv.shift(z_prev))`, a **memory** (`UnitDelay`, the last
plan, for the warm start), and a static **command** `(z, y) → u = pv.command(z, x, t)`.
Wired as one step diagram it solves once per tick (a single step block with the plan as its
state would solve in both its output and its update). `delay=True` puts a second `UnitDelay`
between solve and command (the plan of the previous tick applied, a real computer's delay).
`inputs` maps a port to a leaf of the planner's tree (`{"x0": "y"}` by default). So
`ModelPredictiveController(planner, *, inputs=None, delay=False, warm_start=True)` is a
`SampledDiagramSystem` holding those blocks, built in its `__init__`. The animation overlays
read the run's recorded plans `z` back through the face (`pv.prediction` or the held inputs
rolled out); `plant_run(traj, loop)` is `traj.of("plant")` and is kept only because a course
notebook calls it.

### 2.6 Reinforcement learning (`learning/reinforcement_learning/`)

One planner, `ReinforcementLearningPlanner(problem, dt=, hidden=, features=, normalize=,
n_rollouts=, n_steps_per_update=, gamma=, episode_length=, method="ppo", seed=,
log_std_init=, **method_numbers)`, and one algorithm, PPO (Schulman et al. 2017), in pure
JAX:

- **The actor** is a `NeuralPolicy` block (`u = u_mid + u_half tanh(MLP(z(x)))`), the object a
  student closes with `@`. The planner builds it once and updates its weights in place, so
  `planner.actor` read before training is the law that trains; `solve` hands out a copy.
- **Collection:** `n_rollouts` episodes stepped together by `vmap`, each step the problem's
  discretized transition `x ← x + f dt` at `dt`, reward `r = −g dt`, an episode ending on
  leaving `X` (charged the failure cost) or at `episode_length`; a start drawn from the
  problem's `x0` law.
- **Update:** generalized advantage estimation, then `n_epochs` passes of minibatch Adam on
  the clipped surrogate `L = −E[min(ρ A, clip(ρ, 1 ± ε) A)]` plus the value loss, each
  equation a named line in the update's body.
- `solve(n_timesteps=)` continues the training and returns the solution (the law, its record
  with the learning curve and `mean_episode_cost`, the critic as `cost_to_go` when the
  discounts agree).
- **Not built:** REINFORCE, actor-critic, SAC, tabular learning. The `method=` keyword stays
  (one value) so the plan for SAC (ROADMAP §5.5, C5) adds a file and a key, not a new verb.

## 3. Which options exist, and why

| Option | Kept | Why |
| --- | --- | --- |
| `x_grid`, `u_grid`, `dt`, `tol`, `max_iterations`, `out_of_bound_cost`, `gamma` | yes | the numbers of the method, all passed by the course |
| `grid=` | yes | two notebooks build the grid first |
| `method=`/`backend=` on value iteration | no (one engine) | see 2.1; the maintainer's ruled ladder is a spectrum point |
| `interpolation=` | no (linear) | no caller passes another |
| `solver=` on value iteration | no (Euler) | the textbook backup and every caller use Euler |
| `clean_infeasible=` | no (always) | no caller turns it off; `clean_infeasible_set()` stays as the notebook's verb |
| `record_history` | yes | the two ruled animations |
| RRT `extender=`, `seed=`, `max_iterations=`, `goal_bias=` | yes | the example passes the first three |
| RRT `nearest_method=`, `return_best_effort=` | no | defaults only; best effort is always returned with `reached_goal` saying which |
| MPPI `dt`, `n_rollouts`, `temperature`, `noise`, `control_cost`, `n_iterations`, `seed`, `solver` | yes | the method's numbers |
| MPC `delay`, `warm_start`, `inputs` | yes | the course and tutorial pass all three |
| MPC `verbose`, `backend` | `verbose` yes | one line per tick is the teaching view |
| RL `hidden`, `features`, `normalize`, `n_rollouts`, `n_steps_per_update`, `gamma`, `episode_length`, `seed`, `log_std_init`, `**method_numbers` | yes | all passed by the hard set or the tutorials |
| RL `activation=`, `reward=`, `solver=`, `actor=`, `training_zone=` | no | defaults only |

## 4. What this design asks of the neighbours

- `Planner` base and `PlanningSolution` as they are (the mirror verbs, `last_solution`).
- The problem's `discount_rate`, failure cost, `X`, `U`, `x0` law, `sample_x0`; its stage
  cost `g` and terminal cost `h`.
- The control area's `lqr`, `lqr_finite_horizon` and their blocks.
- The compiled face contract of trajectory optimization, which MPPI implements and the MPC
  reads.
- The graphics area's overlays for the MPC animation.

## 5. Questions this design leaves for the comparison

1. Does the current DP code need its three engines, its finite horizon and its step-problem
   path, or are they layers a requirement never reaches?
2. Is the MPC's architecture already the three-block diagram, or something heavier?
3. How much of RRT's file count (tree, edge, metric, steering, Dubins, plotting, live plot)
   is the geometric-RRT chapter, and how much is structure for its own sake?
4. How much of the RL package (four algorithms, the exploration-policy layer, the critics, the
   tabular learners, the collectors) does PPO need?
5. Is `RolloutEnvironment` (a neighbour's file that both MPPI and RL step through) one owner
   of an episode's meaning, or an adapter a direct rollout would make unnecessary?
