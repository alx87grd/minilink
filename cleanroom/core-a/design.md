# Core modelling and compile, from scratch (reviewer A)

**What it is:** the design of `minilink/core/`, `minilink/blocks/` and
`minilink/dynamics/abstraction/` as they would be written today to serve the requirements, written
before the current code of the area was opened (PLAN.md §3, step 2).  
**Inputs:** PLAN.md; `cleanroom/requirements/` (both inventories and context.md); the ten
flagship examples and the four games; the GRO501 and GRO860 notebooks (their code cells read
in full for the four GRO501 notebooks and the core cells of the GRO860 ones); the core
tutorials (`tutorials/core/01`–`06`); CONSTITUTION; RULES. One consumer file outside the area
was read for its use of the area's API (the `Pendulum` page: which hooks a mechanical plant
writes) and one grep of `minilink/control/` for the port names the control laws declare.

## 1. What the requirements ask of the area

The hard set (14 scripts and 20 course notebooks) touches the core in six ways. Each line
names the script that makes it hard; "(t)" marks a need only the tutorials have.

**Author a model.**
- A memoryless law as a `System` subclass: `add_input_port(id, dim, nominal_value)`,
  `add_output_port(id, dim, function, dependencies="all" | ("y",) | ())`, its function
  `(x, u, t, params)` with `u` the block's inputs stacked in port order, `self.ports(u, "y")`
  to read one, a scalar `float` return accepted (`ode_simulation`,
  `cartpole_static_controller`, `double_integrator_policy_evaluation`).
- A continuous model as a `DynamicSystem(state_dim, input_dim, output_dim)` subclass with
  `f` and `h`, or with `state_dim` alone and its own ports (`ode_simulation`,
  `cartpole_dynamic_controller`'s observer law with outputs `u`, `z` and
  `dependencies=()`).
- A catalog plant on the mechanical page: `H, C, g, B, d, generalized_force` hooks, `q2x`;
  a manipulator's `inverse_kinematics` (`robot_arm_impedance`, `game_ur5_setpoint`);
  overriding `f` in a subclass (`drone_ppo`).
- The model's descriptive attributes: `params` (a dict, edited in place), `x0`, `n, m, p`,
  `state.lower/upper/labels/units/box`, `inputs["u"].lower/upper/nominal_value/units`,
  `input_box`, `u_nominal` (t), `name`, `id`, `outputs["y"].dependencies`, the pose map
  `tf` and the drawing hooks (`get_kinematic_geometry`, `get_dynamic_geometry`, `skin`,
  `camera_*`), monkey-patched on a class in `ode_simulation`; `solver_info` hints.

**Compose.**
- `controller @ plant` for every family of law: state feedback (input `x`), output
  feedback (`y`), the classical compensator (one input `e`: `PID @ H`), the controller
  form (`r`, `y`), task impedance on a manipulator; `source >> system`; `C >> H` as the loop
  gain; `ref >> ctl @ plant` (the precedence of `@` over `>>`).
- `closed_loop(gain, plant, observer=, disturbance=, noise=)` (`cartpole_lqg`).
- A diagram wired by hand: `DiagramSystem()`, `add_subsystem(sys, id)`,
  `connect(src, port, dst, port)` with slices `u[0]`, `y[0:3]`, a diagram's own input
  (`add_input_port`, source `"input"`), `connect_new_output_port` (`racecar_kinematic_mppi`,
  `racecar_toward_mpc`, `pendulum_classical_control`, `cartpole_dynamic_controller`).
- `+`, `autowire`, `expose`, `rename_ports`, `feedback(G)`, `of`, `subsystem_id` (t).
- The parameter tree of a diagram, live: `loop.params["plant"] is plant.params` (t);
  `J.params["controller"]["Kp"]` on a compiled loop (`pendulum_pid_autotuning`).

**Put a law on a clock.** `pid % DT @ plant`, `(mpc % 0.1) @ car`, `(mpc % 0.1) @ inner_loop`
where the plant side is itself a hand-wired diagram; `spring.discretize(0.05)`, a
`StepSystem` subclass with `step`, `compute_rollout` (t).

**Compile.** One pure function of `(x, u, t, params)` for any diagram, on NumPy and under
JAX (`jax.grad` of a closed-loop cost in the gains, `pendulum_pid_autotuning`;
`problem.evaluate(backend="jax", n_trials=200)`, `cartpole_lqg`); `compile()`,
`evaluator.f/outputs/step/rollout/rollout_batch/jacobian/params` (t).

**Verbs on a System (facades).** `compute_trajectory`, `linearize`, `jacobian(of, wrt=x|u|d|params)`,
`find_equilibrium`, `transfer_function`, `discretize`, `compute_cost`, the `plot_*` family,
`animate`, `animate_modal`, `game`, and `sys.traj`, the last run, read by plot and animate.
The tools behind them belong to other areas; the area owns the facades and what the tools
need from a system.

**The run and the textbook objects.** `Trajectory` (`t, x, u, y`, `of(path)`, `signal`, `at`,
`resample`, `with_cost`); the sets (`BoxSet`, `BallSet`, `SingletonSet`, `BoxInputSet`, `&`),
the laws (`Gaussian`, `Uniform`, `Particles`), the costs (`QuadraticCost.from_system`, `+`,
`TimeCost`, a user `CostFunction`, `SampledCost`), the fields (`Field.as_cost(weight, shaping)`,
`QuadraticField`, `GridField`), `quadratic_hinge`, `quadratic_excess`, the planar paths
(`circuit_waypoints`, `from_waypoints`) and shapes (`Sphere`); the blocks (`Saturation`,
`TransferFunction`, `Gain`, `Demux`, `Error`, `TrajectorySource`, `WhiteNoise`, `MLP`;
(t) `Step`, `Sum`, `Mux`, `Integrator`, `LowPassFilter`, `UnitDelay`, `Source`).

**The direction it must not design out** (ROADMAP §5.5–5.7, TODO §4): the realtime runner on
the pure blocks; compiled faces of the planners (a policy as a pure function); the general
serial chain (C6); identification (gradients in `params`); Diffrax as an optional solve; more
blocks (`Ramp`, `Chirp`, `Delay`, `Switch`); a plant owning its noise ports. Workbench reaches
deep into today's internals (`core.assembly`, `core.params.held_params`,
`closed_loop.on_the_loop_clock`): those are evidence of what research composes, not names to
keep.

## 2. The shape in one paragraph

A `System` is a description: ports, a state, a `params` dict and its equations. Three kinds of
leaf by the equation they write: a static law (`System`, no state), a continuous model
(`DynamicSystem`, `f`), a step model (`StepSystem`, `step`). A `DiagramSystem` is subsystems
and connections, nothing else; its `params` is the dict of its subsystems' own dicts. One
compiler flattens any diagram to its leaves, orders the output functions by their declared
dependencies, and returns one `Compiled` object whose `f` (or `step`) is a pure function of
`(x, u, t, params)` on NumPy or JAX. The operators `>>`, `@`, `+`, `%` and the builders
`feedback`, `closed_loop` are short functions that call `connect`. The verbs on a system are
one line each to their tool. There are no mixins, no parameter-tree classes, no roles
registry, no assembly layer and no second wiring path.

## 3. Public calls

```python
# Leaves
class System:                                   # y = h(u, t; p), static
    def __init__(self): ...
    def add_input_port(self, id, dim=1, nominal_value=None, lower=None, upper=None,
                       labels=None, units=None) -> Port
    def add_output_port(self, id, dim=1, function=None, dependencies="all",
                        labels=None, units=None) -> Port
    def ports(self, u, *ids)                    # the named slices of the stacked inputs
    def rename_ports(self, **names) -> System   # (t)
    n, m, p, x0, params, name, id, state, inputs, outputs, input_box, u_nominal, traj
    def tf(self, x, u, t=0.0, params=None) -> dict          # poses, default {}
    def compile(self, backend="numpy") -> Compiled

class DynamicSystem(System):                    # ẋ = f(x, u, t; p), y = h(x, u, t; p)
    def __init__(self, state_dim, input_dim=0, output_dim=None)
    def f(self, x, u, t=0.0, params=None)
    def h(self, x, u, t=0.0, params=None)       # default: y = x

class StepSystem(System):                       # x⁺ = step(x, u, k; p), y = h(x, u, k; p)
    def __init__(self, state_dim, input_dim=0, output_dim=None)
    def step(self, x, u, k=0, params=None)

# Composition
class DiagramSystem(System):
    def add_subsystem(self, sys, id) -> System
    def connect(self, source_id, source_port, target_id, target_port)   # "y[0:3]", "u[1]"
    def add_input_port(...)                     # its own input, wired from source "input"
    def connect_new_output_port(self, source_id, source_port, id)
    def expose(self, *names)                    # (t)
    def autowire(self, strict=False)            # (t)
    def of(self, path) -> System                # "plant", "plant/car"
    def subsystem_id(self, sys) -> str
    subsystems, connections, params             # params: {id: subsystem.params}, live

a >> b            # series: a's output into b's free input
c @ p             # feedback: p.u ← c.u, c.{y, x, e} ← p
a + b             # side by side
s % dt            # on a clock: SampledSystem
feedback(g)       # unity negative feedback of g
closed_loop(controller, plant, observer=None, disturbance=None, noise=None, reference=True)

# Compiled form (the one machine every tool runs)
class Compiled:
    kind                                        # "continuous" | "step" | "sampled"
    n, m, x0, params                            # params: a fresh copy of the snapshot
    def f(self, x, u, t=0.0, params=None)       # continuous
    def step(self, x, u, k=0, params=None)      # step and sampled
    def h(self, x, u, t=0.0, params=None)       # the system's outputs, stacked
    def signals(self, x, u, t=0.0, params=None) # every port of every leaf, by "path:port"
    def rollout(self, x0, us, t0, dt, solver="rk4", params=None)
    def rollout_batch(self, x0s, dt, n_steps, params=None)

# Verbs (each one line to its tool module, outside the area)
sys.compute_trajectory(tf=, dt=, n_samples=, u=, solver=, record=) -> Trajectory
sys.linearize(x_bar, u_bar) -> LinearSystem
sys.jacobian(of="f", wrt="x", x_bar=, u_bar=) ; sys.find_equilibrium(x_guess=)
sys.transfer_function(x_bar=, u_bar=) ; sys.discretize(dt, solver="euler")
sys.compute_cost(cost, traj=) ; sys.plot_trajectory(...) ; sys.animate(...) ; ...

# Abstractions of dynamics
class MechanicalSystem(DynamicSystem):          # H(q) q̈ + C(q, q̇) q̇ + g(q) + d = B(q) u
    def __init__(self, dof, actuators)
    H, C, g, B, d, generalized_force, q2x, x2q
class Manipulator(MechanicalSystem):            # p = fk(q), J(q), inverse_kinematics
class LinearSystem(DynamicSystem):              # ẋ = A x + B u, y = C x + D u; A(), B(), C(), D()

# Run record
class Trajectory:                               # frozen: t, x, u, y, signals
    of(path), signal(name), signal_names, at(t, name="x"), resample(n_samples),
    with_cost(cost), t0, tf, n_samples
```

## 4. The pieces, one by one

### 4.1 Leaves and ports (`core/system.py`, about 250 lines)

- **One `Port` class** for inputs, outputs and the state description: `id, dim, labels,
  units, lower, upper, nominal_value`, the property `box` (a `BoxSet`), and on an output its
  `function` and `dependencies`. The state is a `Port` named `x` (`sys.state`), so
  `state.box` and `inputs["u"].box` are the same code. Why not three classes: they differ
  by two fields.
- **The three leaf classes** differ only in their constructor's default ports and the one
  equation each writes. `DynamicSystem(state_dim, input_dim=0, output_dim=None)` adds the
  input `u` when `input_dim > 0` and the output `y` (function `h`, `dependencies=()`, dim
  `output_dim` or `state_dim`) unless `output_dim == 0`. A `System` adds nothing; the
  author adds the ports.
- **The state is always readable as `x`.** A connection from `plant:x` reads the leaf's
  state; no `expose_state` switch and no extra declared port. This is what makes
  `controller @ plant` honest for a state-feedback law (`u = −K x` reads the state, not a
  measurement that happens to equal it).
- **Dependencies are declared, then checked once.** `add_output_port(dependencies="all")`
  by default (the safe reading for a memoryless law); a dynamic system's `y` defaults to
  `()`. At compile, one probe per output with no declared dependency on some input moves
  that input by one unit at `(x0, u_nominal)`; an output that moves is refused with the
  port's name. Wrong numbers from an undeclared feedthrough are the failure this guards.
- **A port function's return is coerced once**, at the output (`xp.reshape(y, (dim,))`), so
  a student's `return force` (a Python float) works.
- **`params` is a plain dict** on every object, `{}` when it has none. Overrides follow the
  rule: `None` reads `self.params`, any dict replaces it whole.
- **Display attributes are plain attributes** with defaults on `System`: `name` (the class
  name), `tf` returning `{}`, `get_kinematic_geometry` returning `{}`,
  `get_dynamic_geometry` returning `{}`, `skin = None`, the `camera_*` hints,
  `solver_info = {}`. A graphics tool reads them; the system draws nothing.
- **`sys.traj`**, the last trajectory `compute_trajectory` returned (RULES 2.4).

### 4.2 Verbs on a system (`core/verbs.py`, about 120 lines)

Each verb is a method on `System`, one statement that imports its tool lazily and calls it
with `self` first: `compute_trajectory → simulation.simulate`, `linearize →
analysis.linearize`, `plot_trajectory → graphical.plot_trajectory`. They are written in one
module as a single base class `Verbs` that `System` inherits, so `system.py` keeps its first
screen for the model (RULES 5.9). Not twelve mixins: a verb that does not apply to a kind
(a phase plane on a static law) is refused by its tool, which knows why, not hidden by a
class split. `compute_rollout` and `discretize` are the step and sampled verbs.

### 4.3 Diagrams (`core/diagram.py`, about 220 lines)

- **State:** `subsystems: dict[str, System]`, `connections: dict[(target_id, target_port),
  (source_id, source_port, slice)]`, its own input ports (source `"input"`) and output
  ports (`connect_new_output_port`, each an alias of a subsystem's port, slice allowed).
- **`connect`** parses the slice once (`"u[0]"`, `"y[0:3]"`), checks that the two ports
  exist and that the dimensions agree, and refuses a second connection to a target
  (RULES 4.10). One function; every operator and builder calls it.
- **`params`** is a property, `{id: sub.params for id, sub in subsystems.items()}`: the
  inner dicts are the subsystems' own, so `loop.params["plant"] is plant.params` holds
  with no tree class. A nested diagram nests.
- **`n`** is the sum of its subsystems' `n`, **`m`** its own inputs, **`x0`** the stack of
  the subsystems' `x0`, read live.
- **The kind** is read from the leaves at compile: all continuous or static → continuous;
  all step or static → step; sampled leaves beside continuous ones → sampled. Mixing a bare
  step leaf with a continuous one is refused (a clock is applied from outside, `%`).
- **`StepDiagramSystem`, `SampledDiagramSystem`** are the same class under the name of its
  kind: a two-line subclass each, kept for the vocabulary CONSTITUTION speaks, not for code.

### 4.4 The operators and builders (`core/operators.py`, about 130 lines)

The wiring rules, by port name (RULES 4.9), each a few lines over `connect`:

- **`a >> b`:** a new diagram with `a` and `b`; `a`'s first output into `b`'s first free
  input (`u` if `b` has one); `a`'s free inputs and `b`'s outputs become the diagram's.
  When `b` is a diagram, its free inputs are its own input ports.
- **`c @ p`:** ids `controller` and `plant`. `p.u ← c.u`; `c.y ← p.y`; `c.x ← p:x` (the
  state); when `c` has an error input `e`, an `Error` block (`e = r − y`) is inserted and its
  `r` becomes the loop's input `r`. Every other free input (`r`, `d`, `n`, …) becomes a
  diagram input of the same name; the diagram's output is the plant's `y`. When `c` is a
  `SampledSystem`, the result is a sampled diagram.
- **`a + b`:** side by side, no connection; `autowire` connects free inputs to the one
  output of the same name (t).
- **`feedback(g)`:** `g`'s output back into its input through `Error`, with `r` free.
- **`closed_loop(controller, plant, observer, disturbance, noise, reference)`:** the
  standard loop by hand: the observer reads `plant.y` and `plant.u`, the controller reads
  the observer's `x`; a disturbance source into `plant.d`, a noise source into `plant.n`.
- **`s % dt`** returns `SampledSystem(s, dt)`.

Names: a composite is named by the expression (`PID @ Pendulum`).

### 4.5 The compiler (`core/compile.py`, about 300 lines)

One function, `compile(sys, backend)`, three beats:

1. **Flatten.** Walk the diagram; each leaf gets a path (`plant`, `plant/car`); each leaf
   input resolves through nested diagram inputs and outputs to one source: a leaf output
   `(path, port, slice)`, a leaf state `(path, "x")`, the top diagram's input, or the
   port's nominal value. The state is the stack of the leaves' states, in path order.
2. **Order.** A node per leaf output; an edge from each source output it reads through its
   declared dependencies. A topological sort; a cycle is an algebraic loop, refused with
   the ports on the cycle.
3. **Close.** Two pure functions over the plan, written once:
   `signals(X, U, t, P)` evaluates the outputs in order and returns every port by name;
   `f(X, U, t, P)` stacks each continuous leaf's `f` at its inputs (for a step diagram
   `step`, likewise). `P` is the nested params tree; a leaf reads its own dict by path.

`Compiled` holds the plan, a snapshot of the params (a deep copy at compile, RULES "build vs
run"), `x0`, and the methods of §3. `backend="jax"` converts the snapshot and `x0` to JAX
arrays and wraps `f`, `step`, `h`, `signals` in `jax.jit`; the same closures run on NumPy
otherwise. `rollout` is a fixed-step RK4 (or Euler) loop, a `lax.scan` under JAX;
`rollout_batch` is `vmap` of it, over initial states and, where a parameter leaf carries a
leading batch axis, over parameters. A leaf's `f` is called as `leaf.f(x, u, t, params)`;
nothing else of the leaf is touched at run time, so the purity of the compiled function is
the purity of the leaves'.

The compiled object is also what `DiagramSystem.f` and `.h` call, so a diagram used as a
leaf by a tool that only knows `f` behaves like one (compositional closure, invariant 3).

### 4.6 The clock (`core/sampled.py`, about 120 lines)

- **`SampledSystem(sys, sample_period)`** is a `StepSystem`. Around a continuous `sys` its
  step is `x⁺ = x + Δ f(x, u, kΔ)` (Euler, the `%` contract) and its output is `sys.h`;
  around a step `sys` it is that step with its period attached. `discretize(dt, solver)`
  returns the same class with `solver="rk4"` available. Its `params` is the wrapped
  system's dict, so `J.params["controller"]["Kp"]` reaches the PID's gain.
- **The sampled loop** (`sampled @ continuous`, or a diagram holding both kinds) compiles
  to a step map over one period `Δ`: at the tick, the sampled leaves' outputs are evaluated
  on the plant's outputs and held, their states stepped; the continuous leaves integrate
  over `[t_k, t_k + Δ]` with `n_sub = Δ / dt` RK4 steps under the held inputs. The fine
  samples inside a period are what `compute_trajectory(dt=)` records.

### 4.7 Linear systems and the mechanical page (`dynamics/abstraction/`, about 260 lines)

- **`LinearSystem(A, B, C, D, x_bar=None, u_bar=None)`**, a `DynamicSystem` with `params =
  {"A", "B", "C", "D"}`, `f = A x + B u`, `h = C x + D u` in deviation variables about
  `(x̄, ū)`; `A()`, `B()`, `C()`, `D()` return the matrices (the course notebook calls
  `ss.A()`). `linearize` returns it. A discrete twin is the same class wrapped by `%`.
- **`MechanicalSystem(dof, actuators)`**, `x = [q; q̇]`: the plant writes `H(q)`,
  `C(q, q̇)`, `g(q)`, and optionally `B(q)` (default identity on the first `actuators`
  joints), `d(q, q̇)` (default zero), `generalized_force` (default `B u`); the page
  writes `f` once: `H q̈ = generalized_force − C q̇ − g − d`, `q̈ = H⁻¹(…)` by
  `xp.linalg.solve`. `q2x`, `x2q` are the two splits. A plant with generalized velocities
  `q̇ = N(q) v` is the same class with an `N` hook defaulting to the identity: one page, not two.
- **`Manipulator(MechanicalSystem)`** adds the task map: `forward_kinematics(q)`, `J(q)`,
  and `inverse_kinematics(p_d, q_guess)` (Gauss–Newton on `‖fk(q) − p_d‖²`), the frames for
  `tf`.

### 4.8 Blocks (`blocks/`, about 330 lines)

Each block is a leaf with its equation in its own body: `Gain` (`y = K u`), `Sum`
(`y = Σ sᵢ uᵢ`), `Error` (`e = r − y`), `Mux`, `Demux`, `Saturation`
(`y = clip(u, lower, upper)`), `Integrator`, `LowPassFilter`, `TransferFunction` (a
`LinearSystem` in controllable canonical form from `numerator`, `denominator`, keeping both
in `params` for the printout), `UnitDelay` (a `StepSystem`), `Step`, `Source`,
`TrajectorySource` (`hold="linear" | "zoh"`), `WhiteNoise`, `MLP`.

**Noise is a pure function of the seed and the tick.** `WhiteNoise(dim, psd, sample_period,
seed)` draws `w_k ~ N(0, psd / Δ)` held over `[kΔ, (k+1)Δ)`; the draw for tick `k` is a
function of `(seed, k)`, so the block has no memory and any horizon works. `realize(key)`
returns its params with a new seed; `is_random = True` is how a problem finds its draws.

### 4.9 The run record (`core/trajectory.py`, about 140 lines)

A frozen dataclass: `t` (N,), `x` (n, N), `u` (m, N), `y` (p, N), `signals`
(`"path:port" → (dim, N)`). `of("plant")` rebuilds the trajectory of one subsystem from its
recorded `x`, `u`, `y`; `at(t, name)` interpolates; `resample(n_samples)`; `with_cost(cost)`
returns a copy with the signals `dJ` and `J`. A trajectory carries no system.

### 4.10 The textbook objects (`core/`, about 900 lines)

The one signature of CONSTITUTION §2, a `params` dict each, a two- or three-method surface:

- **Sets** (`sets.py`, about 180): `Set.margin(z, t, params)` with `contains`, `as_cost`,
  `&`; `BoxSet`, `BallSet`, `SingletonSet` (`residual`), `IntersectionSet`; `InputSet` with
  `margin(u, x, t)` and `BoxInputSet`. `bounding_box()` on each; `sample(key, n)` on a box.
- **Distributions** (`distributions.py`, about 110): `sample(key, n)`, `mean`, `cov`,
  `support`; `Gaussian`, `Uniform`, `Particles`.
- **Costs** (`costs.py`, about 220): `CostFunction.g(x, u, t)`, `.h(x, t)`, `integrate(traj)`;
  `QuadraticCost` with `from_system`; `SumCost` (`+`, named terms) and a scaled cost
  (`w * cost`); `TimeCost`; `SampledCost`, the cost of a period on a clock;
  `g_max`, `h_max` over boxes.
- **Fields** (`fields.py`, about 220): `Field.value(x, u, t)`, `__call__`, `gradient`,
  `as_cost(weight, shaping)`, `as_terminal_cost`, `as_set(lower, upper)`; `QuadraticField`,
  `GridField` (multilinear table), `MarginField`.
- **Shaping** (`shaping.py`, about 40): `quadratic_hinge(threshold)`,
  `quadratic_excess(threshold)`, a callable with its threshold in `params`.
- **Planar geometry and poses** (`geometry.py`, `kinematics.py`, about 180): `SE2`, `SE3`
  4×4 poses; a polyline path (`project`, `tangent`, `distance`), `from_waypoints`,
  `circuit_waypoints`; `Sphere` and a union with `sdf`.

### 4.11 Backends (`core/backends.py`, about 40 lines)

`array_module(*arrays)` (JAX when any argument is a JAX array or tracer, else NumPy),
`require_jax()`, `require_jax_numpy()`, `configure_jax()` (float64 once, on first import of
JAX by a tool). No backend state beyond JAX's own flag.

## 5. Which options exist, and why

| Option | Values | Why it exists |
| --- | --- | --- |
| `compile(backend=)` | `"numpy"`, `"jax"` | The Basic tier runs on NumPy (CONSTITUTION invariant 5); JAX brings `jit`, `grad`, `vmap`. |
| `add_output_port(dependencies=)` | `"all"`, a tuple of ids, `()` | The order of output evaluation and the algebraic-loop check need it; a probe checks it. |
| `discretize(solver=)` | `"euler"`, `"rk4"` | `%` is Euler by contract; RK4 for a plant model on a grid. |
| `rollout(solver=)` | `"rk4"`, `"euler"` | The planners' step models use both. |
| `TrajectorySource(hold=)` | `"linear"`, `"zoh"` | A plan replayed between knots (linear) or as held commands (zoh). |
| `closed_loop(observer=, disturbance=, noise=, reference=)` | systems or `None` | The standard loop's four optional parts, each a textbook box. |

Options left out, each with its reason:

- **`expose_state`:** the state is always readable as `x` (§4.1).
- **A `flatten=` or `verbose=` on `compile`:** the compiler always flattens; it has nothing
  to print.
- **`strict=` on `autowire`:** kept only if the tutorial keeps `autowire` (t).
- **A `method=` on `jacobian` beyond `"auto"`:** finite differences on NumPy, `jacfwd` under
  JAX; `eps=` for the step. Two paths, picked by the backend of the arrays.

## 6. What is deliberately not in the area

- **No parameter-tree classes** (`ParamTree`, `ParamBranch`, delegated views): a dict of the
  subsystems' dicts is the tree, and `copy.deepcopy` is the snapshot.
- **No roles registry:** a diagram's subsystems are found by id (`of("plant")`); the operators
  name what they build `controller` and `plant`, and the plotting tools read those ids.
- **No assembly layer** between the operators and `connect`.
- **No separate step-diagram or sampled-diagram wiring:** one diagram class, one flattener,
  one ordering; the kind decides only the closing beat.
- **No mixins for facades**, no exports module, no options module, no reporting module: the
  verbs are one base class, printing is each object's `__str__`.

## 7. Risks I can see before the prototype

- **The order of output evaluation in a sampled loop** (does the controller's output at tick
  `k` read the plant before or after the plant's update) sets every number of the MPC demos;
  the prototype has to reproduce today's choice or say it differs.
- **The noise draws:** a counter-based draw per tick cannot reproduce another generator's
  numbers; the comparison will either call the same generator or compare statistics.
- **Precedence of `@` over `>>`** in `ref >> ctl @ plant` is Python's; the diagram that
  `>>` receives on its right must expose `r` as its free input.
- **The facades' signatures:** a one-line verb with `**options` hides the tool's keywords
  from `help()`; writing the main keywords out costs lines. The prototype writes the
  keywords the requirements pass.
