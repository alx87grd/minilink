# Minilink Technical Design

What no single file of the code can show: the boundaries between packages, the conventions
several files share, and the limits with their reasons. How an object works is its docstring.
The law above this document is [CONSTITUTION.md](CONSTITUTION.md).

## 1. NumPy and JAX

- NumPy, SciPy and Matplotlib are enough to simulate, plot, linearize, design an LQR and run
  value iteration. JAX is optional and imported only when a tool asks for it; there is no global
  mode and no second package, only a `backend=` argument.
- **Precision policy.** A JAX evaluator turns 64-bit floats on when it is built;
  `MINILINK_JAX_X64=0` keeps 32 bits. No tool asks its caller to configure JAX first.

## 2. Imports and lanes

### Public imports

Three layers; use the shortest one that stays clear.

| Layer | Example | Holds |
| --- | --- | --- |
| Root | `from minilink import Pendulum, lqr` | every name a student meets |
| Band | `from minilink.control import Impedance` | the same names by role, and the types only a script needs |
| Module | `from minilink.dynamics.catalog.pendulum.pendulum import Pendulum` | the implementation, always valid |

`minilink.catalog` is an alias of `dynamics/catalog/`: no plant lives there. A module never takes
the name of a function it defines (`control/design.py` holds `lqr`), so its band can export the
function. A name reaches the root when a lesson uses it.

### Two lanes

- **Teaching surface:** the root and the bands. A name enters with a demo or a notebook, a
  docstring, and a test on both backends when it defines dynamics; it changes only with a
  CHANGELOG entry. Student code imports through it alone.
- **Research lane:** everything else, with no promise of stability. The MPC, the hybrid and the
  realtime tools and the spatial names of `minilink.planning` ship in the wheel as provisional.
  `minilink/experimental/` stays out of the wheel, the docs site and the courses, and nothing
  imports it.

## 3. Packages

A **library** holds `System` blocks: `blocks`, `dynamics`, `control`, `estimation`. A **tool** holds
verbs that return data, plots or a designed block: `simulation`, `analysis`, `planning`, `learning`,
`system_identification`, `optimization`, `graphical`, `interfaces`. Both stand on `core`.

### Placement algorithm

1. A new `System` goes by its role in a diagram, never by its technology: wiring in `blocks/`, a
   plant in `dynamics/catalog/`, a law in `control/`, an estimator in `estimation/`.
2. A new verb goes by what it does: integrate time (`simulation`), characterize (`analysis`), find
   inputs or policies (`planning`), learn them (`learning`), fit a model (`system_identification`),
   solve a program (`optimization`), draw (`graphical`), talk to another ecosystem (`interfaces`).
3. Neither, and unproven: `experimental/`.

### Dependency law

A library imports `core` and the model classes of `dynamics/abstraction`, never the catalog. A tool
imports `core` and those same classes. `graphical` is imported lazily, except its plain-data
modules (figure descriptions, primitives, labels, styles), which load no drawing library. Every
other import between packages is in this table; a new one is added here with its reason.

| Importer | Imports | Because |
| --- | --- | --- |
| `core/facades` | `analysis`, `simulation`, lazily | the shortcuts on a `System` call the tools |
| `core/closed_loop.py` | `blocks.routing`, lazily | `@` and `feedback` build `Error`, `Sum`, `Gain` and `Demux` blocks |
| `control`, `estimation` | `analysis` | a design on a plant is a design on its linearization; the Riccati equations are shared |
| `estimation.design` | `control.design` | the observer gains are the dual designs |
| `control.design.lqg` | `estimation.design`, lazily | an LQR gain on a Kalman estimate |
| `control.neural` | `blocks.neural` | the policy's network is a block |
| the `control` facade | the MPC of `planning` | the MPC is a control block that wraps a planner |
| `analysis` | `blocks.TransferFunction`, `simulation`, lazily | the transfer tools return a block; the Lyapunov sampler simulates |
| `planning` | `optimization`, `simulation`, `analysis` | a planner solves programs, simulates its answer and linearizes |
| `planning` | `blocks`, `control.design`, `control.state` | an open-loop plan is a source, the MPC's memory a unit delay, the LQR planner returns the law |
| `learning` | `planning`, `optimization`, `control.neural`, `blocks.neural` | it learns on a `PlanningProblem` and returns a control law |
| `learning.imitation` | `simulation` | an expert is recorded, live or not |
| `system_identification` | `optimization` | a fit is a least-squares program |
| `graphical` | `blocks.routing.Sum`, `planning.spatial.Scene`, lazily | to draw a summing junction and a scene |
| `interfaces` | `planning.problems` | the Gymnasium bridge wraps a problem |

## 4. Conventions the objects share

### Native-array equation rule

The equation methods are those of CONSTITUTION §2 ('One signature'), the port functions, the
transcriptions, and `J`, `h`, `g` of a `MathematicalProgram`. Arrays go in and come out in the
library they arrived in: no `np.asarray` and no `float()` inside. Conversion happens at the
boundaries: evaluators, solvers, plots, files.

### Parameters

1. **Every object has `params`**, one dict of its numbers, `{}` when it has none
   (`MathematicalProgram.params` alone may be `None`). `params=None` reads it.
2. **A composite holds its parts' own dicts** at the parts' keys: `loop.params["plant"] is
   plant.params`. A number has one home, and a part shared by two holders is one dict at every
   path.
3. **Structure is the constructor's:** sizes, counts, methods, switches, a clock's period, names.
   Values are written by item, `plant.params["m"] = 2.0`; a named attribute is a view.
4. **A `params` argument is `None` or the whole tree.** Nothing merges. A one-off tree is a copy
   of the tool's own, edited: `p = sim.params; p["m"] = 2.0; sim.solve(params=p)`. A leaf with one
   more leading dimension is one value per trial.
5. **A tree that crosses a boundary is checked:** a missing key, an unknown one or a wrong shape
   raises. Writing one item on a block, `plant.params["mass"] = 2.0`, is a plain dict write and is
   not checked.
6. **A tool copies the numbers when it is built** and never looks at the objects again. A
   convenience call builds each time, so it sees every edit. There is no cache.
7. **Uncertain numbers are distributions** in `problem.distributions`, never in `params`;
   `realize(key)` turns them into numbers.

A number stays out of `params` only when it is structure, or the sign of a summing junction, the
action box of a neural policy, the drawn geometry of a skin, or an `LTISystem`'s operating point.
A model-based law keeps its own copy of the plant's numbers under `params["model"]`, so a model
mismatch is one edit of it, and an edit of the plant does not move the law.

### Control laws: the port names are the declaration

A controller is any `System`. The names of its ports, read by `core/roles.py`, decide how it is
wired and drawn; there is no controller base class.

| Port | Meaning |
| --- | --- |
| `u` | the command; a plant's command input |
| `y`, `x` | the measurement; the state, or an observer's estimate of it |
| `r`, `e` | the reference; the error, which makes `@` insert the subtraction |
| `d`, `n` | a disturbance and a measurement noise, never chosen as a command |

`plant`, `controller` and `observer` are reserved block names, one of each per level of a diagram.
Other names simulate and wire by hand. PID gains are capitals (`Kp`, `Ki`, `Kd`); the other shaping
constants keep their textbook letter. The impedance laws regulate by default (`r = q_d`), and the
model-based laws track (`r = [q_d; dq_d]`, `tracking_ref=True`).

### `DiagramSystem`

`+`, `>>`, `@`, `%` and `feedback` return a new diagram and share the operands' blocks, never copies.
`connect`, `autowire` and `expose` change the diagram they are called on. Paths are written
`"block:port"` for a signal and `"outer/inner"` for a nested block.

### Signs

A nonnegative value is feasible or free: `Set.margin ≥ 0` inside, `Shape.sdf ≥ 0` outside a solid,
`g ≥ 0` in a program. These stay signed physical quantities, never a score between 0 and 1, which
has no gradient far from an obstacle; `as_cost(shaping=...)` derives the score.

### One word per idea

| Word | Means | Not to be confused with |
| --- | --- | --- |
| `dt` | the step of a computation | `sample_period`, the clock a block holds |
| `n_steps` | intervals: `N` steps, `N + 1` samples | `n_samples`, points on `[t0, tf]`, ends included |
| trajectory | a history in time, `x(t)` | a rollout, a history in steps, `x_0 … x_N` |
| `x0` | the start of a simulation | `state.nominal_value`, the operating point x̄ |
| `backend=` | NumPy or JAX | `solver=` time integration, `method=` the algorithm, `renderer=` the drawing library |
| `compute_…` | a method of a system that integrates | a tool's verb, `solve` |

A planner takes its structure and its numbers in the constructor, an outside solver's own settings
in `options=`, and what only changes the display (`verbose`, `callback`, `live_plot`) in `solve`.

### Notation collisions

The textbook's own overloads, a closed list: `h` (output map; terminal cost), `g` (running cost;
gravity `g(q)`; a program's inequality), `B` (actuator map; input matrix), `C` (Coriolis; output
matrix), and `c`, `p` in a serial arm (centers of mass and positions; the velocity term and the
bias force of its recursion).

### The car ladder

Each rung appends its states and never reorders those below it: `x, y, psi`, then `vx, vy, r`, then
`w_rear, delta, P`, then the body's `z, phi, theta, vz, p, q`, the wheel angles last. A law written
for one rung reads the first states of every rung above. A tire maps slip to force and is given its
load; load transfer never enters the planar equations.

## 5. Simulation: limits and reasons

- **Speed is in batches.** One compiled call of `f` costs about the same as NumPy's; a thousand
  simulations in one call is where JAX pays. Quote batches, never a ratio per call.
- **Two compiled forms.** With `params=None` the numbers are constants of the compiled program; with
  a tree they are arguments, and new values never recompile. The first form stays because the
  second is slower: 13 % on a PID loop, 42 % on the racecar, for a 1000-step rollout.
- **A discontinuous law uses Euler.** RK4 evaluates the feedback four times a step, and `sign(s)` can
  flip and nearly cancel; an adaptive solver can stall at the surface. A sliding mode on a clock,
  `(law % dt) @ plant`, holds its command between ticks.
- **The automatic step follows the block's stated time constant**, a number written when the block is
  built. An edit of `params` does not move it: give `dt=` when the physics changes a lot.
- **An unconnected input reads its nominal value**, silently.
- **The port bounds are information.** No backend clips a law to them: saturate with a block.
- **`f` is always a rate.** A discrete system is another type, on its own compile path, and meets a
  continuous plant only through a clock, `%`. A loop has one continuous plant.

## 6. Planning: limits and reasons

- **One judge.** `problem.evaluate` scores every answer on the problem as stated. A tool may plan on
  a modified copy, and its record says so. Its formula has one home, `evaluation_row`.
- **A failure always costs something.** Leaving `X` for free would reward escaping the running cost.
- **The gradient through a simulation is a tuning tool.** Over a long horizon on an unstable plant
  it explodes or vanishes: collocation is the way to plan there. Policy gradients suit long
  horizons, saturations and stiff models; differentiating the dynamics suits short, smooth ones.
- **Stability margins and poles are poor objectives.** A crossover appears, vanishes or switches
  during a descent, and a repeated pole has no derivative.
- **Trajectory optimization and RRT hold the sets exactly**; value iteration and the learners charge
  their violation.

## 7. Figures

A `plot_*` builds a description and draws it; matplotlib is the reference, and Plotly draws the same
description as closely as it can. A renderer's own finish is the caller's, on `result.figure`. A
diagram's animation draws every block that has a drawing; a sampled loop draws its plant alone,
because drawing its controller would mean solving it again.
