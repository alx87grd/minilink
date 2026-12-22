# The Minilink Constitution

The supreme architectural compass of Minilink. When evaluating whether a feature belongs,
is well-architected, or is worth keeping, this document is the governing authority.

---

## 1. Vision & Identity: The Unified Systems Lab

1. **One toolbox, one model.** A student, engineer, or researcher never changes frameworks to
   move between continuous modeling, simulation, linear/frequency analysis, classical and
   modern control, trajectory optimization, and reinforcement learning. Minilink is the
   integrating systems backbone: one clean Python interface for modeling, simulation,
   control, optimization, and learning. The same `System` does all of those jobs —
   there is no separate simulation stack and learning stack. Three foundations hold the
   toolbox together — the continuous model (`System`), the task (`PlanningProblem` and
   `PlanningSolution`), and the solver boundary (`MathematicalProgram` and `Optimizer`) —
   connected by one differentiable path from the model and its parameters to the cost.
   Every approach that controls a vehicle or a robot is a tool on that path: classical
   and state-space control, nonlinear control, dynamic programming, trajectory
   optimization and MPC, reinforcement learning, system identification, and state
   estimation.
2. **Code that reads like a textbook.** Mathematical equations in the code mirror the textbook
   ($\dot{x} = A x + B u$, $dx = f(x, u, t)$). Verbs and nouns belong to the domain of
   mechanical and control engineering, not computer science abstractions.
3. **Simplicity is the ultimate sophistication.** Reading the source code is aimed to be
   like reading a textbook to learn. We work hard to keep core components as clean, beautiful,
   and simple as possible. Complexity belongs in orchestrators and backends, never in the
   core equations or the user's primary workflow.
4. **Product Boundaries (What Minilink is NOT):**
   - It is **not** a graphical block diagram editor or an implicit DAE engine (it is code-first, causal, and differentiable).
   - It is **not** a heavy multibody contact engine. Hard physics (contact, external
     multibody) is wrapped as optional leaves when needed; scale-out plants are not
     the product center.
   - It is **not** an optimization modeling language or solver framework (optimization is a verb that operates on Systems).
   - It is **not** a probability or set-algebra library. Sets and distributions are the few
     textbook objects the tools need — a box, a ball, a level set; a Gaussian, a uniform law,
     particles — each with a two-method surface, not a general library.

## 2. The Contract

### The Continuous Dynamical Core
At the center of Minilink is the continuous dynamic system. A model is defined by its dynamics:

    dx/dt = f(x, u, t; p)

Two companion functions provide observation and rendering geometries:

    y  = h(x, u, t; p)     outputs       (default: full state x)
    T  = tf(x, u, t; p)    body poses    (default: unplaced)

Poses ($T$) and visual shapes are declarative descriptions; dynamic systems contain no rendering engine or display loop.

Memoryless components (static gains, saturations, error sums) define static systems:

    y = h(u, t; p)

### The Mathematical Objects

Around the model, the tools speak the textbook's own nouns, and a tool that takes or returns
one of these quantities takes or returns the object, never its arrays:

- `Trajectory` — the sampled evolution `(t, x, u)` every simulation and plan returns.
- `Set` — an allowable region, `z ∈ Z(t)`, written as `margin(z, t) ≥ 0`: the state box, a
  goal ball, free space, a level set.
- `Distribution` — a probability law over a vector, `sample(key)` and `mean`. Sets are
  support, distributions are probability; never one for the other.
- `Field` — a scalar function on the model's `(x, u, t)`, the signature of `f` and `g`: a
  Lyapunov function `V(x)`, a cost-to-go `J(x, t)`, a Q-function `Q(x, u)`, a barrier `h(x)`,
  a clearance `d(x)`. Its sublevel and superlevel sets are `Set`s over `x`, or `InputSet`s
  over `u` at a given `x`; its shaping is a `CostFunction`.
- `CostFunction` — the running cost `g(x, u, t)` and the terminal cost `h(x, t)` of `J`.
- `PlanningProblem` — a system, its sets, a cost and a horizon, stochastic by its parts: a law
  where a number goes (the start, a parameter), and a disturbance a noise source block wired
  onto a port.
- `PlanningSolution` — what a planner returns: the controller, itself a `System` (the block a
  loop closes on, or the source of an open-loop plan), the plan it predicts, and the evidence
  for them (the method's cost-to-go as a `Field`, its record).
- `MathematicalProgram` — the one NLP shape every transcription lowers to; its parametric
  form, with the problem's parameters as an input, is the same shape.

**Lower late.** A tool carries these objects to the solver boundary and converts to arrays
there, once.

**One signature.** An object's mathematics is a method on the model's arguments
`(x, u, t; p)`, or the subset it reads; `t` is the time of the diagram the object sits in,
seconds under a clock and the count without one, and a tick law's `k` is its own count. The
methods: `f`, `h`, `tf` on a system; `g`, `h` on a cost;
`margin` on a set; `value` on a field; `sdf` on a shape; `sample(key)` on a distribution; and
a set's `margin` takes its member first, then the arguments it depends on (`X.margin(x, t)`,
`U.margin(u, x, t)`). It is stateless, takes and returns native arrays on NumPy or JAX through one equation path, and
traces under JAX in every argument, `params` included — so `jit`, `grad`, `vmap` and a
parameter family reach any object the way they reach `f`. An object that does not yet read
`params` is a gap to close, not a design.

### The Five Contract Invariants
1. **Everything that can be viewed as a system is a System.** Plants, controllers, observers,
   filters, neural policies, and flow diagrams share the identical object model;
   discrete-time systems (`StepSystem`, `StepDiagramSystem`) form a closed sibling algebra
   on an integer tick. A sampled loop, a computer closed on a plant (`SampledDiagramSystem`),
   is a step diagram of that sibling algebra: a clock is applied to a block from outside
   (`%`, `discretize`), never built into continuous dynamics `f`.
2. **Functional purity in equation paths.** Arrays in, arrays out. Equation paths — $f$, $h$,
   and the equation methods of sets, costs, fields, shapes and distributions (`margin`, `g`,
   `h`, `value`, `sdf`, `sample`) — have no internal mutable state, no cached side effects,
   and no memory between calls.
   Purity is what enables arbitrary nesting, solver stepping, vectorized batches, and autodiff.
3. **Compositional closure.** Wiring continuous Systems together via operators (`@`, `>>`, `+`)
   yields a continuous `System`. The set of continuous Systems is algebraically closed under
   series, side-by-side, and feedback connections: a flow diagram compiles down to an identical
   pure continuous dynamical system ($\dot{X} = F(X, U, t; P)$). Any property or tool valid
   for a leaf is valid for a composite flow diagram. Step and sampled composition (`%`, then
   `@`, `>>` and `+` between step systems; `sampled @ continuous` the one place the two worlds
   meet) is a sibling algebra; it sits beside this set, not inside it.
4. **The continuous contract is primary.** `f` is an instantaneous rate, not a next-step map.
   Discrete and hybrid loops are sibling utilities that sit beside this core, never compromising it.
5. **JAX is an accelerator, not a prerequisite.** Every catalog plant and teaching tool runs on
   pure NumPy, SciPy, and Matplotlib. JAX brings compilation, gradients, and batching without
   locking the user out of standard Python.

## 3. The Two-Audience Guarantee

Minilink bridges two distinct worlds with a single API. This guarantee is a hard constraint,
not a ranked tradeoff against purity:

- **The Teaching Surface:** Undergraduate students run simulations, Bode plots,
  and state feedback in a single line on a laptop with zero boilerplate, using only standard scientific Python.
- **The Research Surface:** Graduate students and researchers scale the exact
  same syntax into trajectory optimization, neural policies, and GPU-batched reinforcement learning, with full
  access to JAX transformations, automatic differentiation, and tunable solver backends.

The student syntax never breaks when graduating to advanced research.

## 4. Governing Principles

1. **One set of tools for every System.** Tools operate on the `System` abstraction. There is no
   tool for plants that cannot also inspect a closed loop or a subsystem.
2. **Tools are verbs on a System.** Simulators, optimizers, and analysis tools take a `System`
   (or a `PlanningProblem`) and return domain objects — trajectories, plans, certificates —
   or matrices and figures.
3. **Systems are descriptions; facades are shortcuts.** A `System` stores equations, ports,
   parameters, and nominal initial states. Facades (`compute_trajectory`, `linearize`) are
   convenient entry points that delegate directly to their standalone tool modules (`Simulator`, `analysis.linearize`).
4. **Explicit data flow.** No hidden registries, no invisible global switches, and no implicit backend state.
5. **Name by diagram role, not implementation technology.**
6. **Return a core object, else arrays.** Equation paths take and return arrays. A math or
   control tool takes and returns, in order of preference: a core object that already is the
   answer (a `System`, or one of the mathematical objects of §2); arrays, or a tuple of arrays
   named in its docstring; and only then a new object. A new core object or result type is the
   maintainer's decision, justified by what the caller could not rebuild from arrays, never by
   convenience. Do not introduce adapter layers or input/output classes that merely wrap `x`,
   `u`, `t`, or a result the caller already holds. Graphics, rendering backends and other
   machinery follow the infrastructure exemption (§6).
7. **The 80/20 rule: the most functionality for the least code.** Work hard on finding the
   simplest approach and architecture that delivers a feature. Judge a design by its ratio of
   functionality to complexity: lines of code, public names, options, classes. When 80% of a
   feature fits in 20% of the code, build that 80% and leave the rest until a real use asks
   for it. A prototype returns the textbook object it computes, not a framework built for its
   future. Simplicity serves readability, never the reverse: more lines are right when they
   make the code read like the textbook.

## 5. Conflict Precedence

When trade-offs or design tensions arise, higher-ranked principles strictly override lower ones:

1. **Equation-path purity** (No statefulness or memory in dynamics; functional purity is non-negotiable).
2. **Compositional closure** (The continuous set must close; a flow diagram behaves identically to a leaf).
3. **Continuous contract is primary** (Do not complicate `f`, `DiagramSystem`, flow `compile()`, or `Simulator` for discrete convenience).
4. **Domain readability** (Textbook mathematics over programmatic abstraction; arrays and core objects over DTO layers).
5. **Functionality per line** (The 80/20 rule: the simplest approach that delivers most of the feature; never at the expense of readability).
6. **Single-path implementation** (Code deduplication is desirable, but never at the expense of readability or purity).

## 6. Architectural Notes

- **Who writes $f$:** The abstraction level of authoring $f$ adapts to the physical scale (handwritten scalar
  equations, multi-link kinematics, or external engines). Once constructed, downstream tools cannot tell the difference.
- **Hard physics behind leaves:** Contact engines and external multibody sit behind optional
  leaves. Downstream tools still see a `System`.
- **Composition grammar is frozen early:** Series, side by side, and feedback (`>>`, `+`, `@`)
  are the composition language of the continuous algebra; `DiagramSystem.connect()` and
  `feedback()` are the explicit-wiring entry points for topologies the operators do not
  reach. The sibling step algebra adds exactly one operator, `%`. `sys % Δ` puts a block on
  the computer's clock: its numbers are `discretize(sys, Δ, solver="euler")`'s; its type says
  it is a law (`DigitalSystem`), not a model of physics (`DiscretizedSystem`). Its `>>`, `+`
  and `@` are the same grammar on step systems. Do not grow a second wiring dialect in either
  algebra.
- **Build vs run:** Wiring, structural switches (which terms or ports a block carries),
  validation, and `compile()` freeze structure and snapshot each block's default
  `params`. `params` holds numbers and numeric arrays only (never `bool` or `str` mode
  switches); runtime stepping and an explicit `params=...` override (the full nested
  tree, or `None` for the snapshot) vary parameter values without mutating structure
  or topology.
- **Backend-native math:** One equation path for NumPy and JAX. A backend-specific plant
  twin exists only when a single class would sacrifice textbook readability.
- **Backend honesty:** Minilink guarantees that its own wiring does not impede JAX tracing. If a user's
  equations use non-traceable Python libraries, standard NumPy tools continue to work seamlessly.
- **Infrastructure exemption:** Machine-facing infrastructure (rendering loops, compiler internals,
  I/O, test harnesses) is evaluated on robustness and maintainability, not on looking like textbook math.
- **One home per fact:** The constitution and the rules state principles in terms of kinds of
  objects (a system, a core object, a record, a set, a field). They name the `System` and the
  mathematical objects of §2, the foundations that hold; every other class and signature is
  named in the design document and the code only, so a rename never edits a principle.
