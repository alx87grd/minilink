# Core modelling and compile: the clean-room report (reviewer B)

**What it is:** reviewer B's answer, for the core of the library (`minilink/core/`,
`minilink/blocks/`, `minilink/dynamics/abstraction/`), to the question of the overnight run:
how would this area be built from scratch to do what the examples and the two course lists do,
does a prototype prove it, and what does today's code have beyond it.  
**Inputs, in order:** [PLAN.md](https://github.com/alx87grd/minilink/blob/claude/cleanroom-run/cleanroom/PLAN.md), the requirement inventories and `context.md`, the
scripts, CONSTITUTION and RULES; then the design ([design.md](https://github.com/alx87grd/minilink/blob/claude/cleanroom-run/cleanroom/core-b/design.md), pushed before the
current code was opened); then the prototype ([prototype/minicore](https://github.com/alx87grd/minilink/blob/claude/cleanroom-run/cleanroom/core-b/prototype/minicore)) and its
comparison ([run_requirements.py](https://github.com/alx87grd/minilink/blob/claude/cleanroom-run/cleanroom/core-b/run_requirements.py), output in
[run_requirements.out](https://github.com/alx87grd/minilink/blob/claude/cleanroom-run/cleanroom/core-b/run_requirements.out)); only then today's code.  
**Not read:** the other core reviewer's folder, the earlier reviews, `consolidation.md`.

## 1. In plain words

- **The core's spine can be about a fifth of its size and do every hard requirement.** Today's
  modelling, wiring, compile, step algebra, facades and trajectory are 7 736 code lines (code
  lines: no blank line, no comment-only line, no docstring; [count_lines.py](https://github.com/alx87grd/minilink/blob/claude/cleanroom-run/cleanroom/core-b/count_lines.py)).
  The prototype of the same spine is 838 code lines and runs the five most demanding requirement
  scripts of the area with every number equal to today's (21 checks, 18 of them bit for bit, the
  other three within 4·10⁻¹⁴). A complete hard cut, with the verbs, recording, graphics hooks and
  blocks the other hard scripts need, is estimated at about 1 400 code lines for the spine.
- **Most of the difference is layering, not features.** The compile goes through three layers
  (a plan of operation objects, nine evaluator classes, a decorator that jits methods) where one
  closure-builder does the job; a diagram is evaluated two ways (a compiled plan and an
  interpreted reference); the facades are eight mixin classes on every dynamic system; the
  parameter tree has its own dict subclass and four kinds of property descriptor; the roles of
  a loop are inferred into objects that the operators then branch on; the linear systems are a
  lattice of five classes and two mixins.
- **What the fresh design keeps from today, piece by piece:** the port model (a named vector with
  bounds; an output with its function and declared feedthrough), `params` on every equation,
  the operators and their port-name rules, the continuous plant integrated by RK4 substeps
  inside a sampled loop, the noise block as a pure function of time and seed, the mechanical
  base class (`H v̇ = B u − C v − g − d`). Where the fresh design lands on today's answer the
  report says so; that is most of the surface a student sees.
- **The decisions for the maintainer** (section 7), in order: one compiled evaluator for every
  kind of system; the sampled loop integrating its plant directly; the parameter tree as plain
  dicts; the interpreted reference path; the linear lattice to one class; the facades to one
  section of delegations; the operators' merge rule; the options of `closed_loop` and
  `feedback`; `Demux` or slicing; the mathematical objects' second names.

## 2. What the prototype proves

The prototype replaces the area on each script's path: the page (`System`, `DynamicSystem`,
`StepSystem`, `Port`), the diagram and its operators and `closed_loop`, the compile (NumPy and
JAX, one class), the jacobian, the one-step map, the sampled loop, the blocks the scripts build
(`WhiteNoise`, `Saturation`, `Gain`, `Demux`, `Error`), the trajectory and the linearization.
Today's catalog plants and control laws are leaves of its diagrams through their own equations
(`Hosted`: their ports, `f`, `params`, `x0`); they are outside the area. Two things inside the
area were not rebuilt: the mechanical base the hosted plants inherit (the fresh design is the
same class, §5.G), and the MPC block's own step diagram, stepped through today's compile
(`HostedClock`; the MPC is the planning area's).

Each check runs today's `Simulator` (or tool) first, reads the solver and the time grid it
chose, then runs the prototype on the same. Seeded: the scripts' noise seeds, MPPI's own seed.

| Script | What runs through the prototype | Checks | Largest difference |
| --- | --- | --- | --- |
| `examples/pendulum_classical_control.py` | `linearize`; `C >> H` and `C @ H` on a PID and a transfer function (the `Error` block inserted); `controller @ plant`; the `connect`-wired saturated loop, its run and its linearization | 8 | 0 (bit for bit) |
| `examples/cartpole_lqg.py` | `jacobian(wrt="d")`, `jacobian(wrt="x")`; `closed_loop` with an observer and two white-noise sources (RK4, 2 401 samples) | 3 | 3.4·10⁻¹⁴ on the states |
| `examples/pendulum_pid_autotuning.py` | `jacobian(wrt="params")`; `pid % dt @ plant` rolled out on JAX with the running cost integrated beside the plant; `J`, `jax.grad(J)` in the gains, `J` at other gains | 4 | 2.2·10⁻¹⁶ on the gradient |
| `examples/racecar_kinematic_mppi.py` (and the inner loop of `racecar_toward_mpc`) | the inner speed loop (`add_input_port` on a diagram, `Demux`, `Gain`, `connect_new_output_port`, named car ports) under `(mpc % 0.1) @ inner`, 8 s, dense at 0.01 s; `traj.of("plant")`, `traj.of("plant/car")`; the inner loop alone | 4 | 0 (bit for bit) |
| `ode_simulation`, `cartpole_static_controller` (GRO501) | the students' own `System` and `DynamicSystem` subclasses, unchanged, on the prototype's classes: `ref >> ctl @ plant`, `CustomController @ CartPole` | 2 | 2.0·10⁻¹⁴ |

Tolerances: 0 or 10⁻¹² where the same scheme runs; 10⁻¹⁰ on states and costs where a step
sequence accumulates; 10⁻⁹ on linear-algebra results. The non-zero differences are RK4 stages
summed in another order.

**Time** (one run each, wall clock, a 4-core cloud machine shared with one other agent): the
racecar loop 8.3 s today, 15.2 s on the prototype, which records every signal of the plant at
every dense sample in a Python loop where today records inside its compiled run; the LQG loop
1.4 s today, 1.8 s on the prototype (signals recorded after the run). The prototype was not
tuned; a hard cut records from the run's own pass, as today does.

## 3. The proposed shape

Four modules for the spine, each a textbook page or a short piece of machinery:

| Module | Holds | Prototype code lines |
| --- | --- | ---: |
| `system.py` | `Port`; `System` (ports, `params`, state, `f`, `h`, `tf`, the operators, one section of verb delegations); `DynamicSystem`, `StepSystem` | 159 |
| `diagram.py` | `DiagramSystem` (`add_subsystem`, `connect`, `add_input_port`, `connect_new_output_port`); the operators `>>`, `@`, `+` as three functions; `closed_loop`; `Error` | 211 |
| `compile.py` | `compile(sys, backend)`: one `Compiled` class (`f`, `h`, `output`, `signals`, `params`, layout) for a leaf or a diagram of any depth; `jacobian` (JAX forward mode, else central differences) | 284 |
| `step.py` | `step_map` (Euler, RK4), `discretize` / `%`, `SampledSystem` (a view), `SampledDiagramSystem` (computer @ plant), `sampled_rollout` (one function for NumPy loops and JAX `scan`) | 127 |
| `trajectory.py`, `linear.py` | the frozen `Trajectory` with `of(path)`; `StateSpace` | 57 |

How it reads, the compile's whole evaluation (`compile.py`):

```python
values = {}
for path, port in self.order:                      # topological, by declared feedthrough
    leaf = by_path[path]
    u_leaf = gather(leaf, values, x, u, xp, only=dependencies_of(leaf["sys"], port))
    y = leaf["sys"].outputs[port].function(x[leaf["x"]], u_leaf, t, at(params, path))
    values[(path, port)] = xp.reshape(xp.asarray(y, dtype=float), (out.dim,))
# dx: each dynamic leaf's f on its gathered input, concatenated
```

and the sampled loop (`step.py`): at each tick the controller reads the plant's output and
steps, its command is held, the plant takes `N` steps of the one-step map; NumPy runs the loop
in Python, JAX runs the same `tick` under `lax.scan`, so `jax.grad` of the PID check goes
through it unchanged.

**Scores** (against today; + better, 0 same, − worse):

| | Simplicity | Readability | Modularity | Verb interface |
| --- | --- | --- | --- | --- |
| Proposed spine | + one class per idea; one evaluation path | + the compile reads as block-diagram algebra; the sampled loop as the sampled-data equations | + the core no longer carries the planning area's running cost or parameter families; − the planning areas build their rollouts on `step_map`, a scan and `vmap` | 0 every verb on a `System` kept; the compiled object's methods fall from about 45 to 8 |

## 4. What today has that the prototype does not

Code lines on today's files; "who needs it" from the inventories and a code search of the
requirement scripts, the tutorials, the rest of the teaching repository and workbench
(`prototypes/`, `log/2026/`). "Hard" means a hard requirement uses it.

### 4.1 The compile (today 2 438 code lines; prototype 284)

| Today | Lines | What it is | Who needs it |
| --- | ---: | --- | --- |
| `compile/plan.py`: `ExecutionPlan`, `StepExecutionPlan`, `SampledExecutionPlan`, five operation dataclasses | 401 | the frozen plan an evaluator runs | a layer: the prototype resolves the same sources into closures |
| `evaluators/`: `Evaluator`, `ContinuousEvaluator`, `StaticEvaluator`, `DynamicEvaluator`, `DiagramEvaluator`, `DiscreteEvaluator`, `StepEvaluator`, `StepDiagramEvaluator`, `SampledDiagramEvaluator` | 1 343 | one class per system kind and time base | one class serves every kind (the prototype covers leaf and diagram; step diagrams estimated +40) |
| `evaluators/compiled.py`: `@compiled`, `CompiledMethod`, `CompiledCall` | 81 | jit a method once per evaluator, with the params index | `jax.jit` on three closures |
| `evaluators/jacobian.py`: `JacobianMixin`, forward mode, finite differences, probes | 245 | `∂(f, h)/∂(x, u, port, params)` | hard (`cartpole_lqg`, `pid_autotuning`); the prototype's is 40 lines |
| `evaluators/stepping.py`: `rk4`, `euler`, `step_body`, `step_with_cost`, `stage_cost`, `iterate`, `iterate_dense`, held inputs | 156 | the step model and its rollouts | `step_map` and `sampled_rollout`; the cost-integrating variants are the planning area's |
| The rollout family: `rollout`, `rollout_dense`, `rollout_batch`, `batched_rollout`, `looped_rollout`, `rollout_with_cost`, `rhs_with_cost`, `family_inputs_of`, member and batch axes | ≈ 350 inside the evaluators | runs over many parameter members and inputs | hard through planning (`evaluate`, MPPI, trajectory optimization): in a fresh design one `rollout` and its `vmap`; parameter families are the planning area's |
| Compile-time probes: `validate_equation_shapes`, `require_declared_inputs` (the feedthrough probe), `check_*_traces` / `require_jax_traceable`, `warn_shared_seeds` | ≈ 200 | student and author mistakes caught at compile | nothing hard; the middle point keeps the shape check and the feedthrough probe (≈ 40) |
| `flatten=` with `assembly.flatten_diagram`, `replace_nested_subsystem`, `remap_params_nested_to_flat` | ≈ 200 (in assembly) | nested diagrams flattened before compiling | nothing: the prototype compiles nested diagrams by path |
| Large-leaf freezing (`frozen_large`, `frozen_on_device`, `has_large_leaf`), `canonical_scalar`, `tree_digest` | ≈ 80 | performance: big parameter leaves as constants; caching | not measured here (§8) |
| What other areas read on an evaluator | — | 25 distinct methods, among them `plan`, `port_signals`, `next_from_signals`, `block_input`, `record_at`, `first_stage`, `compiled_forms`, `call_tree` | the planning evaluator and the scipy solver reach into internals: the sign of a missing small surface |

### 4.2 The wiring (today 1 843; prototype 211)

| Today | Lines | What it is | Who needs it |
| --- | ---: | --- | --- |
| `wiring.WiredDiagramMixin`: `add_subsystem`, `connect`, `connect_new_output_port`, validation | ≈ 250 | the diagram's API | hard; the prototype's is ≈ 70 |
| `expose`, `autowire`, `disconnect`, `of(block)`, `subsystem_id`, `subsystem_signal` | ≈ 150 | name-based wiring and lookup | tutorials (`core/01_systems`), workbench (`autowire`, 3 files); `disconnect` nothing |
| The interpreted reference: `DiagramSystem.f`, `WiredDiagramMixin.h`, `get_local_input`, `compute_subsystem_output_port`, `get_subsystem_input_port` | ≈ 120 | the diagram walked through its wiring at every call, beside the compile | tests (`test_flatten_diagram`, parity tests); RULES 1.5 asks for compile-versus-reference parity; no script |
| `bubble_solver_info`, `solver_info` | ≈ 55 | the hints the simulator picks its solver and step from | hard, indirectly (every automatic run); the prototype reports sample periods only (est. +30) |
| A diagram's geometry: `tf`, `get_kinematic_geometry`, `get_dynamic_geometry`, camera hints (`assembly.propagate_animation_camera` and three helpers) | ≈ 110 | a diagram animates its subsystems | hard (every loop's `animate()`); not prototyped, est. +60 |
| `assembly.py` (operators' layout, ids, defaults, copies) | 368 | operands inlined, ids, default ports | the prototype's `place`, `wire`, `expose` (≈ 60) |
| `roles.py`: `SubsystemRoles`, `Roles`, `command_port`, `plot_space_of`, the `ErrorDriven` mixin | 136 | who is plant and measurement, read from port names into objects | the operators' rules; the prototype reads the names where it wires |
| `topology.py` | 64 | evaluation order, algebraic loops | the prototype's `evaluation_order` (25) |
| `operators.py`: `+`, `>>`, `autowire` | 161 | | hard (`>>`), tutorials (`+`, `autowire`) |
| `closed_loop.py`: `closed_loop` with `reference=True/False/System`, `disturbance` and `noise` as port switches, `Sum` insertion for plants without `d`/`n`, `filter=`; `feedback(sys, filter, of, sign)`; `on_the_loop_clock` | 403 | the textbook loop and its variants | hard: `closed_loop(observer=, disturbance=, noise=)` on a plant with `d` and `n` ports (`cartpole_lqg`); tutorials and two teaching scripts use `reference=`, `filter=`, `feedback`; the prototype's is 30 lines |

### 4.3 The step algebra (today 716; prototype 127)

| Today | Lines | What it is | Who needs it |
| --- | ---: | --- | --- |
| `SampledSystem` with `kind` (`"law"`, `"model"`, `"plant"`), `solver="exact"` (matrix exponential), two faces (seconds and ticks), `update_with_cost`, `with_steps`; `NativeSampledSystem` | 325 | one class in three roles | hard: `%` on a law; `"plant"` exists so a loop can wrap its plant as a step block; `"exact"` is used by no script, tutorial, teaching file or workbench entry |
| `SampledDiagramSystem`: the multi-rate base clock (gcd of the periods on a nanosecond grid), hold slots as states, inlined sampled boxes, `diagram_on_clock`, `plant_run_of`, `with_plant_steps` | 288 | the general multi-rate computer | hard: one clock on a plant; multi-rate: teaching `hybrid_multi_rate.py`, `mpc_dual_rate.py` |
| `StepDiagramSystem`, `StepSystem` | 103 | the pure tick algebra | tutorials, teaching `discrete_time/` (four scripts); the MPC block is itself a step diagram (hard, through planning) |
| The host clock runner (`solver="scipy"` on a sampled loop, simulation area) | — | a cross-check | nothing |

### 4.4 The page, the facades, the trajectory (today 2 739; prototype 216 and stand-ins)

| Today | Lines | What it is | Who needs it |
| --- | ---: | --- | --- |
| `params.py`: `ParamTree` (a dict subclass registered as a pytree), `own_params`, `held_params`, `param_view`, `delegated_params`, `OwnParams`; path helpers (`lookup`, `with_leaf`, `set_leaf`, `checked`, `require_complete`, `canonical_tree`, `tree_digest`, `write_in_place`, `merged_once`, …) | 510 | identity-keeping parameter assignment, path edits, checks | hard: `params[...]` reads and edits (a plain dict suffices); the path helpers by planning (`J.program(["controller.Kp"])`) and workbench (3 files); the descriptors exist so that a diagram holding a subsystem's dict sees a reassigned one |
| `signals.py`: `VectorSignal`, `InputPort`, `OutputPort`, dimension inference from metadata | 180 | the port model | hard; the prototype's `Port` is one class of 40 lines |
| `system.py` beyond the prototype: `solver_info`, camera attributes, `realize`, label helpers, a `__getattr__` guard for a subclass that forgot `super().__init__` | ≈ 170 | hints, graphics, UX | camera and skin: hard (attributes); the guard: student UX (middle) |
| `facades/` as eight mixins (`SystemSimulation`, `DynamicSimulation`, `StepSimulation`, `SystemAnalysis`, `LinearAnalysis`, `DynamicAnalysis`, `StepAnalysis`, the plotting and animation pairs) | 1 082 | every verb on a system | hard (the verbs); their bodies carry recording policy (`recorded_names`, `plant_op_of`, `stepped_view`, `scored_trajectory`, `batch_time_grid`) that belongs to the tools |
| `inspect.py`, `reporting.py`, `exports.py`, `options.py` | 249 | printouts, LaTeX, export table, option checks | `print(sys)` is hard (est. 30 lines in a hard cut); LaTeX reprs, tutorials |
| `trajectory.py`: `SampledSignals` base, `with_cost`, `save`/`load`, `resample`, `at`, roles as JSON, pytree registration | 239 | the run record | hard: `t, x, u`, `of`, `signals`; courses: `with_cost` (1 notebook); tutorials and workbench: `resample`, `at`, `save` |

### 4.5 Linear systems and the mechanical bases (today 720)

| Today | Lines | Who needs it |
| --- | ---: | --- |
| `StateSpaceSystem` (matrices as methods of `t`, `params`), `ConstantMatrices`, `OperatingPoint`, `LTISystem`, `LinearizedSystem`, `DiscreteLTISystem`, `LinearizedStepSystem` | 361 | hard: `linearize` returns one, `.A() … .D()` (`cartpole_lqg`, `cartpole_dynamic_controller`); `TransferFunction` and `SingleMass` subclass them; the step pair serves `discretize` and step-system linearization (tutorials) |
| `MechanicalSystem` | 100 | hard: every pendulum, cart-pole, drone, UR5 |
| `Manipulator` (`forward_kinematics`, `J`, `inverse_kinematics`) | 144 | hard: `robot_arm_impedance`, `game_ur5_setpoint` |
| `GeneralizedMechanicalSystem` (`q̇ = N(q) v`) | 115 | `Boat2D`, `Plane3D` in the catalog; no script, tutorial, teaching file or workbench entry |

### 4.6 Blocks (today 625) and the mathematical objects (today 2 138)

Blocks the hard set builds: `WhiteNoise`, `TrajectorySource`, `Saturation`, `Demux`, `Gain`,
`TransferFunction`, `MLP` (by the RL planner), `Error` (by the operators). Tutorials add
`Integrator`, `LowPassFilter`, `Mux`, `Sum`, `Source`, `Step`; teaching scripts `UnitDelay`,
`NoiseSource`. Each is a short page already; their layering is small (`ErrorDriven` on
`TransferFunction`; `Demux` naming its ports as slices).

The mathematical objects under `core/` (sets 364, costs 458, fields 585, distributions 245,
shaping 67, geometry 307, kinematics 112) were not prototyped: their tools are the planning
areas'. Read after the design, they are close to the shape the design states (§3.11), with four
layers worth naming: a field is exported through four adapter classes (`FieldSet`,
`FieldInputSet`, `FieldCost`, `FieldTerminalCost`); every shaping is a class and a factory
function (`quadratic_hinge()` returns `QuadraticHinge`); the intersection is written twice
(`IntersectionSet`, `IntersectionInputSet`); a second cost hierarchy serves the step model
(`StepCost`, `SampledCost`, 179 lines, one tutorial). The counter-based normal (`threefry_2x32`,
`standard_normal`) is what makes NumPy and JAX noise identical; the prototype reused it.

## 5. The spectrum, module by module

Code lines. **M** measured on the prototype; **E** estimated by feature. "Breaks" lists the
files that stop working at that point (the library's own tests aside).

### 5.A The page: `System`, ports, params, printing (today 1 418)

| Point | Lines | What is lost | Breaks | Simplicity / readability / modularity / verbs |
| --- | ---: | --- | --- | --- |
| Hard cut | ≈ 260 (159 M; printing, hints, camera, guard E) | `ParamTree` and the descriptors (a diagram reads `{id: sub.params}` live instead); dimension inference from labels; LaTeX reprs | workbench `prototypes/dynamic_supervisor` (`held_params`, `member_keys`, `with_leaf`: 2 files) | + / + / + / 0 |
| Middle | ≈ 380 E | the descriptors; the path helpers kept (`lookup`, `with_leaf`, `checked`) for planning and workbench; the `super().__init__` guard kept | none known | + / + / + / 0 |
| Light trim | ≈ 1 000 E | nothing: `ParamTree` kept, the descriptors merged into one, `exports`/`options` folded | none | 0 / + / 0 / 0 |

In the maintainer's picture the page is the first thing a GRO501 student reads after
`solve_ivp` (`ode_simulation` puts them side by side); every line of machinery on it is read by
the student who opens `System`.

### 5.B The wiring (today 1 843)

| Point | Lines | What is lost | Breaks | Scores |
| --- | ---: | --- | --- | --- |
| Hard cut | ≈ 330 (211 M; diagram geometry and camera 60 E, solver hints 30 E, checks 30 E) | `autowire`, `expose`, `disconnect`, `of(block)`, `subsystem_id`; `closed_loop`'s `reference=`, `filter=`, port switches, `Sum` insertion; `feedback()`; the interpreted reference | `tutorials/core/01_systems`, `tutorials/basics/02_analyze_and_control` (`feedback`, `filter=`), two teaching `control/` scripts (`closed_loop(reference=...)`), workbench (`autowire`, 3 files) | + / + / + / − (`feedback` is a textbook verb, `T = L/(1+L)`) |
| Middle | ≈ 520 E | the reference interpreter; `disconnect`; the flatten machinery | none known (the parity tests need another oracle: hand-written `f`s) | + / + / + / 0 |
| Light trim | ≈ 1 200 E | `roles.py` folded into the operators; `assembly`'s flattening deleted (the compile walks paths) | none | 0 / + / + / 0 |

`>>`, `@` and `connect` carry both courses (GRO501 writes its loops by hand with `connect`;
both courses close planners' controllers with `@`). `feedback(L)` is how the classical part of
GRO501 writes `T = L / (1 + L)` (the tutorial and the teaching frequency-response files); it is
cheap (≈ 40 lines on the operators) and belongs in the middle point. `autowire` is a
convenience the fresh design does not need.

### 5.C The compile (today 2 438)

| Point | Lines | What is lost | Breaks | Scores |
| --- | ---: | --- | --- | --- |
| Hard cut | ≈ 420 (284 M; step diagrams 40 E, `rollout` and its `vmap` 60 E, recording from the run's pass 40 E) | the plan objects, eight of the nine evaluator classes, `@compiled`, the compile probes, `flatten=`, large-leaf freezing, the rollout families and the running cost (to planning) | the planning evaluator, MPPI, trajectory optimization and the scipy solver as written today (they call about 25 evaluator methods); each is rewritten on `f`, `h`, `signals`, `step_map`, `rollout` | + / + / + / + (a compiled system with 8 methods) |
| Middle | ≈ 520 E | as above, the shape check and the feedthrough probe kept | same | + / + / + / + |
| Light trim | ≈ 1 500 E | the three layers merged into evaluator and plan; the reference's parity tests on a test-only path | none | 0 / 0 / + / 0 |

The compile is the "one differentiable path from the model and its parameters to the cost" of
CONSTITUTION §1.1, and the Basic tier's NumPy run alike. What it must offer is small: a pure
`f`, `h` and signal pass on either backend, the one-step map, a scan, and their `vmap`. The
rest of today's surface exists because each consumer reached in for what it needed (the
planning evaluator's running cost lives in core's evaluators; the scipy solver reads
`compiled_forms` and `call_tree`). Diffrax as an optional solve (v0.9) needs exactly the pure
`f`.

### 5.D The step algebra (today 716)

| Point | Lines | What is lost | Breaks | Scores |
| --- | ---: | --- | --- | --- |
| Hard cut | ≈ 170 (127 M; `StepDiagramSystem` 40 E) | multi-rate diagrams, `kind=`, `solver="exact"`, the two faces, the host clock runner | teaching `hybrid_systems/hybrid_multi_rate.py`, `mpc/mpc_dual_rate.py`; `tutorials/advanced/01_discrete_and_hybrid` (a filter at its own rate) | + / + / + / 0 |
| Middle | ≈ 260 E | `kind=` and `"exact"`; multi-rate kept as "each block fires on its own multiple of the base tick" | none known | + / + / + / 0 |
| Light trim | ≈ 550 E | the plant no longer wrapped as a `SampledSystem` of kind `"plant"`; `NativeSampledSystem` merged | none | 0 / + / 0 / 0 |

The sampled loop carries GRO501's digital implementation (APP2) and every MPC on a clock; it is
also where the PID autotuning example takes its gradient. Multi-rate is a real topic of the
teaching repository's `hybrid_systems/` and `mpc/` folders, not of the course lists: the middle
point.

### 5.E The facades (today 1 082)

| Point | Lines | What is lost | Breaks | Scores |
| --- | ---: | --- | --- | --- |
| Hard cut | ≈ 150 E (25 verbs as two-line delegations with their keywords) | the recording and grid policy now inside the facades moves to the simulation tool; `render`, `get_diagram`, `plot_input_output_map` | `tutorials/basics/02` (`plot_input_output_map`) | + / + / + / 0 |
| Middle | ≈ 220 E | the hard cut plus `compute_rollout`, `plot_rollout`, `rollout_batch`, `discretize`, `compute_cost` | none known | + / + / + / 0 |
| Light trim | ≈ 600 E | the eight mixins as one section of methods on `System` | none | + / 0 / 0 / 0 |

CONSTITUTION §4.3 asks facades to delegate directly. Eight mixin classes on every dynamic
system, split by kind, are a layout the facades' growth produced; one section of delegations
keeps every verb.

### 5.F The trajectory (today 239)

| Point | Lines | What is lost | Breaks |
| --- | ---: | --- | --- |
| Hard cut | ≈ 60 (27 M; `with_cost` 15 E, `signal` and checks 15 E) | `save`/`load`, `resample`, `at`, pytree registration | tutorials (`core/01`, `09`), workbench (`at`: 5 files, `resample`: 3) |
| Middle | ≈ 120 E | `save`/`load` | one tutorial, one workbench entry |
| Light trim | ≈ 200 E | `SampledSignals` merged | none |

### 5.G Linear systems and the mechanical bases (today 720)

| Point | Lines | What is lost | Breaks |
| --- | ---: | --- | --- |
| Hard cut | ≈ 330 E: `StateSpace` (constant matrices about an operating point, 60), `TransferFunction` on it, `MechanicalSystem` (100, as today), `Manipulator` (144, as today) | time-varying `A(t, p)`, the step pair, `GeneralizedMechanicalSystem` | catalog `SingleMass`/`TwoMass`/`ThreeMass` (rewritten on `StateSpace` with matrices from `params`), `Boat2D`, `Plane3D` |
| Middle | ≈ 450 E: one `StateSpaceSystem` whose `A() … D()` read `params` (constant, linearized and parametric in one class) and one discrete counterpart | the five-class lattice | none |
| Light trim | ≈ 600 E | the mixins folded | none |

The mechanical bases are where the fresh design and today agree line for line: the textbook
form `H(q) v̇ + C(q, v) v + g(q) + d = B(q) u`, `x = [q; v]`, `forward_dynamics`,
`inverse_dynamics`, `q2x`. The hosted pendulum, cart-pole, drone and racecar ran through it with
today's numbers. `GeneralizedMechanicalSystem` serves two catalog plants no requirement uses;
it goes with those plants' fate.

### 5.H Blocks (today 625)

| Point | Lines | What is lost | Breaks |
| --- | ---: | --- | --- |
| Hard cut | ≈ 300 E (the eight blocks the hard set builds) | `Integrator`, `LowPassFilter`, `Mux`, `Sum`, `Source`, `Step`, `UnitDelay`, `NoiseSource` | tutorials (`Step` 5, `LowPassFilter` 2), teaching (`Step` 11 files, `UnitDelay`, `NoiseSource`), workbench (`Integrator`, `Mux`) |
| Middle | ≈ 520 E | none of the standard blocks | none |
| Light trim | ≈ 580 E | `ErrorDriven` folded into the operators' rule | none |

`Step` is the first block of half the teaching files: the middle point is the honest floor for
blocks; a hard cut that drops `Step` breaks eleven teaching scripts to save 15 lines.

### 5.I–J The mathematical objects, geometry and kinematics (today 2 138, not prototyped)

| Point | Lines | What is lost | Breaks |
| --- | ---: | --- | --- |
| Hard cut | ≈ 1 100 E | `SampledCost`/`StepCost`, `CallableSet`, `OutputField`, `Particles`, `inverse_barrier`/`occupancy`, `g_max`/`h_max` (`EllipsoidSet` stays: `region_of_attraction` returns it) | tutorials `core/03`, `core/04`; workbench (`OutputField` 2 files, barrier shapings 10) |
| Middle | ≈ 1 500 E | the four field adapters as one; shaping as functions only; one intersection class | none known |
| Light trim | ≈ 1 800 E | the duplicated intersection, the class-plus-factory shaping | none |

These are CONSTITUTION §2's mathematical objects; their verdicts belong with the planning and
control reviewers, who own their tools. The core reviewer's reading: they are already near the
two-method surface the constitution asks for, and their layering is small beside the spine's.

### The area at each point

| Point | Spine (A–F) | Linear + mechanical (G) | Blocks (H) | Math objects (I–J) | Total | Today |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Hard cut | ≈ 1 390 | ≈ 330 | ≈ 300 | ≈ 1 100 | ≈ 3 100 | 11 219 |
| Middle | ≈ 2 020 | ≈ 450 | ≈ 520 | ≈ 1 500 | ≈ 4 500 | 11 219 |
| Light trim | ≈ 5 050 | ≈ 600 | ≈ 580 | ≈ 1 800 | ≈ 8 000 | 11 219 |

All estimated except the prototype's 838 spine lines, which sit inside the hard cut's 1 390.
In physical lines (what `wc -l` shows) today's area is 20 524.

## 6. What exists because of the order it was built in

Each is a piece no requirement needs and a fresh design would not grow; the simpler shape is in
the prototype.

1. **Three layers to evaluate a diagram.** A plan of operation dataclasses, then an evaluator
   class per system kind and time base (nine), then a decorator that jits each method with a
   recorded parameter index. One `Compiled` class holding three closures does the same for a
   leaf, a diagram, a step diagram and a sampled loop (`compile.py`, 284 lines; the sampled
   loop in `step.py`).
2. **Two evaluations of every diagram.** `DiagramSystem.f` walks the wiring at every call (the
   "interpreted reference"), beside the compiled plan. It exists to test the compile; a test can
   hold its own hand-written `f`.
3. **The plant wrapped as a step block.** So that the sampled loop is literally a step diagram,
   the continuous plant becomes a `SampledSystem` of `kind="plant"`, the class grows a
   three-valued `kind`, and the held outputs become states. Integrating the plant inside the
   loop's tick (the textbook sampled-data system) needs none of it, and `jax.grad` passes
   through it unchanged.
4. **Facades as mixins.** A `DynamicSystem` has eight facade mixins, whose bodies carry the
   simulator's recording policy. One section of delegations keeps every verb.
5. **A parameter tree with its own types.** `ParamTree`, `OwnParams` and four descriptor
   factories keep a dict's identity when a new one is assigned, because diagrams held on to
   their subsystems' dicts. A diagram that reads `{id: sub.params}` live has nothing to keep.
6. **Roles as objects.** `roles.py` reads port names into role objects, `ErrorDriven` is a
   mixin on `PID` and `TransferFunction`, and the operators branch on both. The prototype reads
   the names where it wires (`"e"` and no `"y"`: insert `Error`).
7. **Flattening twice.** The operators lay operands out flat (`assembly.inline_diagram`), and
   `compile(flatten=True)` flattens again with a parameter remap. The prototype's compile walks
   nested diagrams by path and never restructures.
8. **The running cost inside the core.** `rollout_with_cost`, `rhs_with_cost`,
   `step_with_cost`, `stage_cost`, `update_with_cost` put the planning problem's cost
   integration into the core's evaluators and the sampled system. The PID check integrates its
   cost beside the plant in ten lines on the caller's side.
9. **A linear lattice.** Five classes and two mixins for (time-varying, constant, linearized) ×
   (continuous, step). One class whose matrices read `params` covers the continuous three.
10. **Second names.** A shaping is a class and a function; an intersection is written twice; a
    field has four export adapters.

## 7. The decisions that are the maintainer's

One at a time, in the order they unlock the rest; each changes a public name or behaviour, or
the core's architecture (AGENTS.md: maintainer-owned).

### 7.1 One compiled evaluator for every kind of system

**Context:** the compile is the core's machinery; every tool runs on it. Today: nine evaluator
classes, three plan classes, `@compiled`. **Before and after:**

```python
ev = loop.compile(backend="jax")        # today: a SampledDiagramEvaluator, about 45 methods
xs = ev.rollout_dense(x0, u_seq, ev.call_params(), n_steps=N, t0=0.0)

compiled = loop.compile(backend="jax")  # proposed: one class: f, h, output, signals, params, layout
dense, held, last = sampled_rollout(loop, x_c0, x_p0, N, substeps, params, xp=jnp)
```

**Numbers:** 2 438 → about 420 code lines (284 measured), every check of §2 equal.
**Options:** (a) one class and a scan helper (hard cut); (b) keep the evaluator/plan split and
merge the nine classes into two (continuous, step), ≈ 1 500; (c) as today. **Cost of (a):** the
planning evaluator, MPPI, trajectory optimization and the scipy solver are rewritten on the small
surface (the other areas' reports size them). **Pick:** (a): it is the constitution's one
differentiable path, and the small surface is what makes the other areas simple.

### 7.2 The sampled loop integrates its plant directly

**Context:** `(ctl % Δ) @ plant`, GRO501's digital loop and every MPC on a clock. Today the plant
is wrapped as a `SampledSystem(kind="plant")` on a multi-rate base clock. **Options:** (a) one
clock, the plant integrated by `N` substeps inside each tick (measured: the racecar and PID
checks equal); (b) (a) plus several clocks, each block firing on its own multiple of a base
tick (the teaching repository's two multi-rate scripts); (c) today. **Pick:** (b): it keeps
multi-rate while dropping `kind=`, `"exact"` and the plant wrapper.

### 7.3 The parameter tree as plain dicts

**Context:** `sys.params` on every block, and the tree a tool takes. **Before and after:**
`params` an `OwnParams` property returning a `ParamTree` → a plain attribute holding a `dict`, a
diagram's `params` a property `{id: sub.params}`. **What a user sees:** nothing in the
requirement scripts (they read and edit entries); workbench's prototype imports `held_params`,
`member_keys`, `with_leaf`. **Options:** (a) plain dicts, the path helpers moved to planning;
(b) plain dicts, the path helpers kept in core; (c) today. **Pick:** (b).

### 7.4 The interpreted reference path of a diagram

**Context:** RULES 1.5 asks to guard compile-versus-reference parity; the reference is the
diagram walked at every call. **Options:** (a) drop it, the parity tests compare the compile
with hand-written `f`s of known diagrams; (b) keep it, test-only, out of `DiagramSystem`.
**Pick:** (b) while RULES 1.5 reads as it does; (a) if the rule is reworded. A RULES question as
much as a code one.

### 7.5 The linear systems as one class

**Context:** `linearize` returns a system with `.A() … .D()`; `TransferFunction` and the
mass-spring-damper plants subclass the linear classes. **Options:** (a) `StateSpace` (constant
matrices about an operating point) and a discrete counterpart; (b) one `StateSpaceSystem` whose
matrices read `params` (constant, linearized and parametric in one) and its discrete
counterpart; (c) today's five classes. **Pick:** (b): one class a GRO501 student meets as
`ẋ = A x + B u`, however it was made. The public names `LTISystem` and `LinearizedSystem` would
go (no course notebook imports them; `linearize` returns the object).

### 7.6 The facades as one section of delegations

**Context:** every verb on a system (CONSTITUTION §4.3). **Options:** (a) one section of
two-line delegations on `System` (a verb that does not apply to a kind refuses at its tool);
(b) the per-kind mixins kept, thinned. **Pick:** (a). No public name changes.

### 7.7 The operators' merge rule

**Context:** `traj.of("plant")` and `plot_diagram` show the ids an expression produced. Today
`>>` and `+` lay operator-built operands out flat while `@` nests a box under its role.
**Options:** (a) every operator merges what an operator built and nests what the user wired
(the prototype; `target >> ctl @ arm` and `(C >> G) @ P` both flat); (b) today's rule. **What
changes:** the ids inside `(C >> G) @ P`. **Pick:** (a): one rule; low stakes.

### 7.8 What `closed_loop`, `@` and `feedback` offer

**Context:** the hard set uses `closed_loop(controller, plant, observer=, disturbance=,
noise=)` with sources on the plant's `d` and `n`. Tutorials and two teaching scripts use
`reference=` and `filter=`; today also inserts `Sum` blocks for plants without `d`/`n` and has
`feedback(sys, filter, of, sign)`. **Options:** (a) sources on plant ports and a reference
source; (b) (a) plus `feedback(L)` (unity, negative) and `filter=`; (c) today. **Pick:** (b):
`feedback` is GRO501's `T = L/(1+L)`; the `Sum` insertion and the boolean port switches serve
one tutorial.

An implicit convention to rule on with it: an error-driven law on a plant whose `y` has more
channels than the law's error reads the first channels (today inserts a `Demux`; the prototype
slices). **Pick:** keep it and state it in `@`'s docstring; the alternative is to refuse and ask
for a port rename.

### 7.9 `Demux` or slicing in `connect`

**Context:** `connect("cmd", "u[1]", …)` and `connect_new_output_port("pose", "y[0:3]", "y")`
read `Demux`'s output ports, which are named like slices. **Options:** (a) `Demux` only (today:
a block the student sees on the diagram); (b) slicing in `connect`, `Demux` retired. **Pick:**
(a); the prototype's slice parser (15 lines) goes.

### 7.10 The mathematical objects' second names

The field adapters to one, shaping as functions, one intersection class, `SampledCost`'s fate:
passed to the planning reviewers, with the middle point's shape (§5.I–J) as this reviewer's
suggestion.

## 8. What this review could not verify

- **The other hard scripts** (nine examples, sixteen course notebooks) were not run through the
  prototype; that the hard cut serves them rests on the inventories' call tables and the
  features of §4, with estimated lines.
- **The MPC's own step diagram** ran through today's compile (`HostedClock`); the prototype's
  compile of step diagrams is estimated, not run.
- **Speed:** one run each, no repetition. The prototype is slower on the racecar loop (15.2 s
  against 8.3 s) for a known reason (recording outside the compiled run). The large-leaf
  freezing and the compile caches were not measured against a case that needs them.
- **The mathematical objects** were read, not prototyped.
- **Estimates** marked E are by feature, from today's sizes and the prototype's density; the
  hard-cut total could move by a few hundred lines either way.
- **Tests:** the library's tests were not read beyond locating the parity tests; how many test
  lines target the layers proposed for removal was not counted.

The prototype's equation lines (`step_map`, `Error`, `Saturation`, `Gain`, `WhiteNoise`) were
read beside `planning/dynamic_programming/dp.py`: bindings, parameters, the equation as a named
assignment with its comment where the code cannot write the textbook form, a name returned.
The machinery (`compile.py`, `diagram.py`) is infrastructure (CONSTITUTION §6) and was judged
on clarity, not on the three beats.
