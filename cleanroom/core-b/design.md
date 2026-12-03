# Core modelling and compile, designed from scratch (reviewer B)

Written before opening `minilink/core/`, `minilink/blocks/` or `minilink/dynamics/abstraction/`.
Inputs: PLAN.md, the two requirement inventories and `context.md`, the fourteen example scripts,
the GRO501 notebooks that write their own systems (`ode_simulation`,
`cartpole_static_controller`, `cartpole_dynamic_controller`, `racecar_toward_mpc`), the tutorial
`core/01_systems` call table, CONSTITUTION and RULES. Outside my area I read only the
simulator's boundary (`minilink/simulation/simulator.py`, the solver backends' calls), to learn
what a simulation asks of a compiled system.

## 0. What the area is for, in the maintainer's picture

The core is the first of the constitution's three foundations: the continuous model
`dx/dt = f(x, u, t; p)`, `y = h(x, u, t; p)`, and the algebra that closes it under series,
side by side and feedback. Every tool in both courses starts from it: GRO501 writes plants and
laws as `System`/`DynamicSystem` subclasses with ports and wires them with `@`, `>>` and
`DiagramSystem.connect` (its notebooks put this next to a hand-written `solve_ivp`); GRO860 hands
one plant to every planner and closes each planner's controller with `@`; the research lane
(workbench, the MPC demos, `pendulum_pid_autotuning`) needs the same diagram compiled once into
a pure, JAX-traceable function of `(x, u, t, params)` so that `jit`, `grad` and `vmap` reach
the parameters. The sibling step algebra (`%`, the sampled loop) carries the digital
implementation of GRO501 (APP2 difference equations) and every MPC on a clock.

So the area has four jobs, and a fresh design gives each one home:

1. **The model page** a student reads and writes: a system, its ports, its parameters, its
   state, `f`, `h`. (`system.py`)
2. **The wiring**: a diagram of subsystems, `connect`, and the three operators plus `%`.
   (`diagram.py`)
3. **The compile**: any system, leaf or diagram of any depth, to one flat pure function on
   NumPy or JAX, and the one discretization every fixed-step tool shares. (`compile.py`)
4. **The sibling step algebra**: a block on a clock, and a clocked block closed on a
   continuous plant. (`step.py`)

Around them, the records and textbook objects the tools pass along: the `Trajectory`, the
linear state-space system, the standard blocks, the mechanical base classes, and the
mathematical objects of CONSTITUTION §2 that live under `core/` (sets, distributions, costs,
fields). The last group is consumed mostly by the planning areas; this design states their
shape only, and the report judges them after reading.

## 1. The requirements of the area (from the inventories and the scripts)

Hard (the 14 examples and the 20 course notebooks), by what they write:

| Requirement | Where |
| --- | --- |
| A static law as a `System` subclass: `add_input_port(id, dim, nominal_value)`, `add_output_port(id, dim, function, dependencies)` with `dependencies` a tuple, `()` or `"all"`; the function `(x, u, t, params)` reads `self.ports(u, "y")` or unpacks `u` in port order; returns a scalar or an array; `self.name`, `self.id` set by hand | `cartpole_static_controller`, `ode_simulation` |
| A dynamic law or plant as a `DynamicSystem(state_dim, input_dim, output_dim)` subclass with `f`, `h`, extra output ports, `self.ports(u, "y")` | `cartpole_dynamic_controller`, `ode_simulation`, `drone_learns_to_fly` (subclass of a catalog plant, `super().f(...)` with transformed `u`) |
| Graphics hooks patched on a class (`tf`, `get_kinematic_geometry`, `get_dynamic_geometry`), `skin`, `camera_scale`, `camera_follow_frame` as plain attributes | `ode_simulation`, racecar demos |
| Live, mutable signal descriptions: `plant.x0 = …` after a loop is built, `plant.inputs["u"].lower[0] = -10`, `plant.state.upper = …`, `inputs["u"].nominal_value = …`, `diagram.inputs["r"].nominal_value = …` | every example |
| `sys.n`, `sys.m`, `sys.params[...]` (nested: `params["terrain"]["friction"]`), `sys.input_box`, `sys.state.box` | every example |
| `controller @ plant` (state feedback reading `x`; output feedback reading `y`; PID with `r`, `y`; `TaskImpedance`), `source >> plant`, `source >> controller @ plant` (precedence: `@` first), `C >> H` and `C @ H` on transfer functions | `pendulum_classical_control`, `robot_arm_impedance`, `cartpole_swingup_trajopt`, `ode_simulation`, `siso_transfer_function_analysis` |
| `DiagramSystem()`, `add_subsystem(sys, id)`, `connect(src, port, dst, port)` with a slice on the source (`"u[0]"`, `"y[0:3]"`), `add_input_port` on a diagram (source id `"input"`), `connect_new_output_port(src, port, out)`, `.name` set | `pendulum_classical_control`, `racecar_kinematic_mppi`, `racecar_toward_mpc`, `cartpole_dynamic_controller` |
| `closed_loop(controller, plant, observer=, disturbance=, noise=)` | `cartpole_lqg` |
| `block % dt` for a continuous law (PID) and for the MPC block; `(sampled) @ continuous_plant` and `@ continuous_diagram`; `compute_trajectory(tf, dt)` on the sampled loop | `pendulum_pid_autotuning`, both racecar demos, `racecar_toward_mpc` |
| `compute_trajectory(tf, dt, n_samples, x0, u, solver)` on leaves and diagrams, `traj.of("plant")`, `traj.of("plant/car")`, `plot_trajectory(signals=((target, "y"), (arm, "p")))`, `signals={"plant:u"}`, `("speed", "grip")` | most examples, `racecar_toward_mpc` |
| `jacobian(of="f", wrt="x" | "u" | "d" | "params", x_bar, u_bar)`, `linearize(x_bar)` with `.A() .B() .C() .D()`, `transfer_function(x_bar)`, `find_equilibrium(x_guess)` | `cartpole_lqg`, `pendulum_classical_control`, `pendulum_pid_autotuning`, `cartpole_dynamic_controller` |
| A diagram compiled to one JAX function of the parameter tree and differentiated (`jax.grad` through a sampled PID loop on a pendulum) | `pendulum_pid_autotuning` (via `problem.compile`) |
| Batched JAX rollouts of a diagram with noise sources (Monte Carlo of an LQG loop), of a planning model (MPPI), and of a plant inside trajectory optimization | `cartpole_lqg`, MPPI and MPC demos (through the planning areas) |
| Blocks: `WhiteNoise(dim, psd, seed, sample_period)`, `TrajectorySource(t, values)`, `Saturation(lower, upper)`, `TransferFunction(num, den)`, `Demux(dims, port)`, `Gain(K)`, `MLP` (built by the RL planner), `Error` (built by the library) | examples and courses |
| `Manipulator.inverse_kinematics(p, q_guess)`, `q2x(q, v)`, `MechanicalSystem.f` under JAX tracing with a `params` tree | `robot_arm_impedance`, `game_ur5_setpoint`, `drone_ppo` |
| A system's `print` (`print(lin)`, `print(H)`, `print(L)`) | `pendulum_classical_control` |

Soft (tutorials, and the course neighbours): `+` and `autowire`, `expose`, `rename_ports`,
`feedback(G)`, `of(block)`/`subsystem_id`, `compute_trajectory(record=("plant:u",
"plant:energy"))`, `traj.at`, `traj.resample`, `traj.signal`, `sys.discretize(dt)`,
`SampledSystem.step/update`, `StepSystem` subclasses with `compute_rollout(n_steps, u)` and
`plot_rollout`, `sys.compile(backend="jax")` called by hand (`f`, `step`, `rollout`,
`rollout_batch`), `jacobian(wrt="params")`, `LowPassFilter`, `Integrator`, `Mux`, `Sum`,
`Source`, `Step`, `UnitDelay`. Teaching scripts outside the courses add multi-rate sampled
diagrams (`hybrid_systems/hybrid_multi_rate.py`, `mpc/mpc_dual_rate.py`) and custom step
plants (`discrete_time/`).

The direction adds constraints that the design must not close off (ROADMAP §5, TODO §4): the
realtime runner on the pure blocks; identification (C4), which needs `∂f/∂p` through any
diagram; MPPI's stochastic branch, which needs noise blocks that are pure functions of a key;
Diffrax as an optional solve, which needs `f` as a pure function of `(x, u, t, params)`; the
general serial chain (C6), which extends the manipulator base; the one posed-geometry hook
(S44).

## 2. The public calls

```python
# The model page
class System:                                   # y = h(u, t; p): a static block, n = 0
    name: str; id: str | None
    params: dict                                # numbers only; nested dicts allowed
    inputs: dict[str, Port]; outputs: dict[str, Port]; state: Port; x0: array
    n, m, p                                     # state, stacked-input, stacked-output dims
    u_nominal, input_box                        # stacked nominal input; the input box (a BoxSet)
    def add_input_port(id, dim=1, nominal_value=0.0, lower=-inf, upper=inf, labels=None, units=None)
    def add_output_port(id, dim=1, function=None, dependencies="all", labels=None, units=None)
    def rename_ports(names: dict)               # soft
    def ports(u, *names)                        # the named inputs' values out of stacked u
    def f(x, u, t=0.0, params=None)             # dx/dt; a static system has none
    def h(x, u, t=0.0, params=None)             # the "y" port's function
    def tf(x, u, t=0.0, params=None)            # body poses (graphics hook, default unplaced)
    # operators: a >> b, a @ b, a + b, a % dt
    # facades (one delegation each): compute_trajectory, linearize, transfer_function,
    # jacobian, find_equilibrium, discretize, compile, plot_*, animate, game, ...

class DynamicSystem(System):                    # dx/dt = f(x, u, t; p), y = h(x, u, t; p)
    def __init__(state_dim, input_dim=0, output_dim=0)   # makes "u" and "y" when > 0

class DiagramSystem(System):
    subsystems: dict[str, System]; connections: list
    def add_subsystem(sys, id)
    def connect(src_id, src_port, dst_id, dst_port)     # src_port may slice: "y[0:3]", "u[1]"
    def add_input_port(...)                              # inherited; its source id is "input"
    def connect_new_output_port(src_id, src_port, out_id)

def closed_loop(controller, plant, observer=None, disturbance=None, noise=None, reference=None)
def feedback(G)                                 # soft: unity negative feedback

# The compile
compiled = sys.compile(backend="numpy" | "jax")
compiled.f(x, u, t, params)  compiled.h(x, u, t, params)  compiled.signals(x, u, t, params)
compiled.params  compiled.u_nominal  compiled.n  compiled.m  compiled.p

# The sibling step algebra
class StepSystem(System):                       # x[k+1] = f(x[k], u[k], k; p)
def discretize(sys, dt, solver="euler" | "rk4", substeps=1) -> SampledSystem
sys % dt                                        # discretize(sys, dt, solver="euler")
sampled @ plant                                 # SampledDiagramSystem: the computer closed on a plant
step_a >> step_b, step_a @ step_b, step_a + step_b    # StepDiagramSystem

# The records and linear objects
Trajectory(t, x, u, signals, index)            # .of(path) .at(t) .resample(n) .signal(name)
StateSpace(A, B, C, D, x_bar=0, u_bar=0)       # what linearize returns; .A() .B() .C() .D()
```

The verbs (`compute_trajectory`, `linearize`, …) stay methods on a `System` (CONSTITUTION §4.3)
and each is a two-line delegation to its tool module. They are not designed here: their tools
belong to the simulation, analysis and graphics areas.

## 3. The internal pieces, and why each exists

### 3.1 `Port`: one class for a named vector

A port and the state are the same thing to a student: a vector with a dimension, labels, units,
a nominal value and bounds. One class, `Port(dim, labels, units, nominal_value, lower, upper)`,
with `box` (a `BoxSet` from the bounds) as a derived property (RULES 5.6). An output port adds
`function` and `dependencies`; that is two optional fields on the same class, not a subclass.
The arrays are plain NumPy arrays held by the port, so `plant.inputs["u"].lower[0] = -10`
mutates in place and every later tool sees it (the scripts do this after building loops).

### 3.2 `System`: the page

- `params` is a plain `dict` of numbers (nested dicts allowed: `params["terrain"]["friction"]`).
  No wrapper class: the dual-parameter pattern (RULES 2.3) needs nothing beyond
  `params = self.params if params is None else params`.
- `inputs` and `outputs` are ordered `dict`s; their order is the stacked order of `u` and `y`.
  `ports(u, *names)` slices the stacked `u` (one value for one name, a tuple for several).
- `state` is a `Port` of dimension `n`; `x0` is its nominal value (a property onto
  `state.nominal_value`, so `x0 = …` and `x0[0:3] = …` both work).
- Static versus dynamic is `n == 0`; a `DynamicSystem` is the same class with constructor sugar
  (`state_dim`, `input_dim`, `output_dim` make the state, a `"u"` input and a `"y"` output bound
  to `h`). Two names because a student learns two forms (CONSTITUTION §2: dynamics, then
  memoryless components), not two machineries.
- **Feedthrough** is declared, never guessed: a static block's output defaults to
  `dependencies="all"`; a dynamic system's `"y"` defaults to `()` (strictly proper, the
  textbook plant). A block whose `h` reads `u` declares it. The compile refuses an algebraic
  loop by naming its ports. A probe that checks the declaration numerically at compile (perturb
  each undeclared input once, refuse if the output moves) is cheap and catches a student's
  mistake; it is an option of the middle point, not of the hard cut.
- `id` is an optional attribute: the subsystem id an operator uses when the system has no role
  (`ode_simulation` sets `self.id = "source"`).

### 3.3 `DiagramSystem`: subsystems and connections, nothing else

A diagram holds `subsystems: {id: System}` and `connections: {(dst_id, dst_port): (src_id,
src_port, slice)}`. Its own `inputs` are the ports added with `add_input_port` (source id
`"input"`); its own `outputs` are those added with `connect_new_output_port`. Everything else is
derived and live (RULES 5.6): `state` stacks the subsystems' states in subsystem order, `x0` is
read from the subsystems each time (the classical example sets `plant.x0` after building the
loop), `params` is `{id: sub.params}` holding the subsystems' own dicts (one home per number).

`connect` validates at wiring time (RULES 4.10): the ids and ports exist, the dimensions match
after the slice, the input is not already connected. An unconnected input reads its nominal
value, silently (RULES 4.5).

Diagrams nest: a diagram is a `System`, so it can be a subsystem. The compile flattens; the
wiring never does, except as stated for the operators below.

### 3.4 The operators: three textbook connections and a clock

The names drive the wiring (RULES 4.9): `u`, `r`, `d`, `n` in; `y` (and the state `x`) out.

- `K @ P`, feedback: `K.u → P.u`; `P.y → K.y` when `K` has a `y` input; `P`'s state `→ K.x`
  when `K` has an `x` input (a state feedback reads the state, whatever `P.y` is). Ids are the
  roles: `"controller"`, `"plant"`. The free inputs of both (`r`, `d`, `n`, a second plant
  input) become the diagram's inputs under their own names; the diagram's output `y` is `P.y`.
- `A >> B`, series: `A`'s first output feeds `B`'s first free input. Ids are each operand's
  `id`, else its role in a loop it came from, else the snake-cased class name, deduplicated.
- `A + B`, side by side: both in one diagram, no wire; inputs and outputs stacked under their
  names (soft: only the tutorial and its `autowire` use it).
- `sys % dt`: `discretize(sys, dt, solver="euler")` (CONSTITUTION §6).

An operand that an operator built is merged rather than nested (`source >> (K @ P)` holds three
subsystems `source`, `controller`, `plant`), so `traj.of("plant")` names the plant whatever the
expression; a diagram the user wired with `connect` stays one subsystem (`(mpc % dt) @ inner`
holds `controller` and `plant`, and the car is `"plant/car"`). The rule is visible in the
diagram's printout and in `plot_diagram`.

`closed_loop(controller, plant, observer, disturbance, noise, reference)` is the textbook loop
with its optional parts, written with `connect`: the observer reads `plant.y` and `controller.u`,
the controller reads the observer's estimate on its `x` input, the disturbance feeds `plant.d`,
the noise `plant.n`. It is a function, not a class.

### 3.5 The compile: one flat pure function, one class

`compile(sys, backend)` walks the diagram once and returns a `Compiled` record of closures:

1. **Flatten**: the leaves with their paths (`"plant/car"`), their state slices in the stacked
   `x`, their input slices in a flat signal vector, their parameter paths in the tree.
2. **Resolve** every leaf input to the output (or diagram input, or state read) that feeds it,
   through nested diagrams, applying slices.
3. **Order** the output evaluations by the declared feedthrough (a topological sort); refuse a
   cycle naming its ports.
4. **Build** `signals(x, u, t, params)`: for each output in order, gather its leaf's stacked
   input (from already computed signals, the diagram input `u`, or nominal values), call the
   port function with the leaf's own `params` sub-tree, reshape to `(dim,)`. Then
   `f(x, u, t, params)` concatenates each dynamic leaf's `f` on its gathered input;
   `h` reads the diagram's outputs from the signals.

The result holds `f`, `h`, `signals`, `params` (a snapshot copy of the tree, the numbers the
run uses unless one is passed), `u_nominal`, `n`, `m`, `p`, `backend`, the layout (for
recording and `traj.of`), and the sample periods it found (for the simulator's solver choice).
Under JAX the three functions are `jax.jit`ted once; the Python loops over leaves unroll at
trace time, so the traced graph is the textbook sum of the leaves' equations.

There is one evaluator class for a leaf, a diagram, a step system and a sampled loop alike:
a leaf is a diagram of one. Jacobians are one function beside it, `jacobian(compiled, of, wrt,
x̄, ū, t)`: `jax.jacfwd` on JAX, central differences on NumPy (`method="auto"` picks the first
available), with `wrt` one of `"x"`, `"u"`, a port name (its slice of `u`), or `"params"` (a
tree of the same shape).

**The one discretization.** `step(f, dt, solver)` is the textbook one-step map: Euler
`x + dt f(x, u, t)` and the classical RK4. It is the only integration scheme the core owns,
because the step algebra needs it (`%`, `discretize`, the sampled loop); the fixed-step
simulator and the rollouts use the same function, and the adaptive solvers stay in the
simulation area. `rollout(compiled, x0, u_seq, t0, dt, n_steps, params)` scans `step`
(`lax.scan` on JAX, a loop on NumPy) and is the one rollout behind `compute_rollout`,
`rollout_batch` (its `vmap`) and the fixed-step simulator.

### 3.6 The step algebra and the sampled loop

- `StepSystem(System)`: the same page, read as `x[k+1] = f(x[k], u[k], k; p)`,
  `y[k] = h(x[k], u[k], k; p)`. It is a subclass, so ports, params and wiring are shared;
  tools for continuous systems refuse it by type at their boundary (one `isinstance`).
- `discretize(sys, dt, solver, substeps)` returns a `SampledSystem(StepSystem)` that holds the
  continuous system and steps it with §3.5's map; it keeps `sample_period = dt`, and its time is
  `t = k dt`. A static law on a clock is the same object with an empty state.
- A diagram whose subsystems are all step systems is a `StepDiagramSystem`; it compiles with
  the same compile, its `f` being the next-state map.
- `sampled @ plant` with `plant` continuous is a `SampledDiagramSystem`, the one place the two
  worlds meet. Its state is `[x_plant, x_controller, u_held]`. Its run over `[0, tf]` with plant
  step `dt` is a step diagram on the controller's period `T`: at `t_k = k T` the controller
  reads the plant's output and steps, its output is held, and the plant is integrated over
  `T` by `N = T / dt` substeps of §3.5's map. Recording the substeps gives the fine trajectory.
  This is one nested loop (a `scan` of `scan`s on JAX), so `jax.grad` reaches the controller's
  gains through it (`pendulum_pid_autotuning`). Several clocks (a multi-rate diagram) are the
  middle point: each block's period a multiple of the loop's base tick, a block firing on its
  own ticks.

### 3.7 Signals that depend on time only: sources and noise

A source is a static system whose output is a function of `t` alone: `Step`, `Source`,
`TrajectorySource` (a table, held or interpolated). Sampled white noise is the same: its value
on `[k T, (k+1) T)` is `√(psd / T) w_k`, `w_k ~ N(0, I)` drawn from `(seed, k)`. A pure function
of `t` and its `seed` parameter, it needs no state, it traces under JAX
(`jax.random.fold_in(key, k)`), and a Monte Carlo is a `vmap` over seeds. Its `sample_period` is
what the compile reports to the simulator so the step divides it.

### 3.8 The trajectory

A frozen dataclass: `t (N,)`, `x (n, N)`, `u (m, N)`, `signals {name: (dim, N)}`, and the
layout `index {path: (state slice, input signal name)}` copied from the compiled system, so
`traj.of("plant/car")` returns the car's `Trajectory` without a reference to the system.
`at(t)` interpolates, `resample(n)` resamples, `signal(name)` reads one. The simulator builds
it; the plots read it.

### 3.9 Linear objects and the mechanical bases

- `StateSpace(A, B, C, D, x_bar, u_bar)`: a `DynamicSystem` with constant matrices, acting on
  deviations from the operating point it carries; `.A()` … `.D()` return them. `linearize`
  returns one; `TransferFunction(num, den)` is a `StateSpace` in controllable canonical form
  that keeps its polynomials for printing and analysis. One linear class, not two.
- `MechanicalSystem(DynamicSystem)`: the textbook form `H(q) v̇ + C(q, v) v + g(q) + d(q, v) =
  B(q) u` with `x = [q; v]`; a plant writes `H`, `C`, `g`, `B`, `d` and inherits `f`,
  `q2x`, `x2q`. `Manipulator(MechanicalSystem)` adds `forward_kinematics(q)`, `J(q)` and
  `inverse_kinematics(p, q_guess)`. These pages carry the catalog's mechanics; nothing above
  them is needed by the requirements.

### 3.10 The standard blocks

One file each by role, each block a short page: sources (`Step`, `Source`, `TrajectorySource`,
`WhiteNoise`), routing (`Gain`, `Sum`, `Error`, `Mux`, `Demux`), nonlinear (`Saturation`),
linear (`Integrator`, `LowPassFilter`, `TransferFunction`), step (`UnitDelay`), neural (`MLP`).

### 3.11 The mathematical objects that live under `core/`

Shapes only (their tools are other areas'): `Set` with `margin(z, …)` and `bounding_box()`
(`BoxSet`, `BallSet`, `SingletonSet`, an intersection; an `InputSet` for `U(x)`);
`Distribution` with `sample(key, n)` and `mean` (`Gaussian`, `Uniform`, `Particles`);
`CostFunction` with `g(x, u, t)` and `h(x, t)` (`QuadraticCost.from_system`, `TimeCost`, a sum);
`Field` with `value(x, …)`, `gradient`, `as_cost(weight, shaping)` (`QuadraticField`,
`GridField`, a set's margin). Each holds a `params` dict and takes `params=None` on its
equations, as a system does.

## 4. Options that exist, and why

| Option | Values | Why it exists |
| --- | --- | --- |
| `compile(backend=)` | `"numpy"`, `"jax"` | the two-audience guarantee: NumPy for the Basic tier, JAX for gradients and batches |
| `discretize(solver=)` | `"euler"`, `"rk4"` | `%` is Euler by the constitution; RK4 for a plant inside a step model |
| `discretize(substeps=)` | int | a plant integrated finer than the clock it is sampled on |
| `jacobian(method=)` | `"auto"`, `"jax"`, `"finite_difference"` | autodiff when JAX is there, the Basic tier otherwise |
| `add_output_port(dependencies=)` | names, `()`, `"all"` | the feedthrough the compile orders by |
| `TrajectorySource(hold=)`, `WhiteNoise(hold=)` | `"zoh"`, `"linear"` | a table read as a staircase or a ramp |

Not options, on purpose: no `flatten=` on compile (it always flattens); no `verbose=` on
compile; no backend state; no registry of evaluator kinds; no `expose_state=` flag (a
controller reads the plant's state through the `x` source every dynamic system offers).

## 5. What this design leaves out, and what that costs

- `autowire`, `expose`, `of(block)`, `subsystem_id`, `+` beyond stacking: tutorial
  conveniences; `connect` and the operators cover every hard script.
- A numeric feedthrough probe (middle point).
- Multi-rate sampled diagrams (middle point: two teaching scripts outside the courses).
- A separate evaluator per system kind; a separate `LinearizedSystem` beside the state-space
  class; a separate "generalized mechanical" base unless a catalog plant needs it.

## 6. How the prototype proves it

`prototype/` implements §3.1–3.8 (the page, the diagram, the operators and `closed_loop`, the
compile on NumPy and JAX, the jacobian, the step map, the sampled loop, the sources and noise
blocks the scripts use, the trajectory), and hosts today's catalog plants and control laws as
leaves through their equations (they are outside the area). `run_requirements.py` runs, through
the prototype and through today's minilink, seeded:

1. `pendulum_classical_control`: the connect-wired saturated LQR loop, `C >> H`, `C @ H`,
   `controller @ plant`: trajectories and the closed loop's linearization.
2. `cartpole_lqg`: `closed_loop` with an observer and two white-noise sources: the run, and
   `jacobian(wrt="d")`.
3. `pendulum_pid_autotuning`: `pid % dt @ plant` compiled on JAX, the cost and its gradient in
   the gains.
4. `racecar_kinematic_mppi` / `racecar_toward_mpc`: the inner speed loop (input port, slices,
   `connect_new_output_port`) under a sampled controller on its clock.

The GRO501 notebooks' custom `System` and `DynamicSystem` subclasses (`ode_simulation`,
`cartpole_dynamic_controller`) run unchanged against the prototype's classes as a fifth check.

## 7. Corrections found while prototyping (before reading the current code)

- A step system's next-state map is `step(x, u, k)`, not `f`: invariant 4 keeps `f` a rate.
- An error-driven law (`PID` with its one input `e`) on a plant whose `y` has more channels than
  `e` needs a rule: the comparison reads the first channels of `y`. The prototype slices; it is
  a convention the operator imposes, and it belongs in the report as a decision.
- Slicing in `connect` (`"y[0:3]"`) was never exercised: the scripts' `"u[0]"` and `"y[0:3]"`
  are the literal names of `Demux`'s output ports. One of the two (the block or the slice) is
  surplus.
- The operator-built diagram ids take the class name (`PID`, `TransferFunction`), which is what
  `plot_diagram` shows; the snake-cased name the design proposed adds nothing.
