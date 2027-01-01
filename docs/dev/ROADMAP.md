# Minilink Roadmap

Where minilink is going and why. It holds the direction only: the open steps are the rows of
[TODO.md](../plans/TODO.md), the open design questions [QUESTIONS.md](QUESTIONS.md), the
boundaries and shared conventions [DESIGN.md](DESIGN.md), what changed for users
[CHANGELOG.md](../../CHANGELOG.md), and the history git. This document links to those homes
and never restates them: no step list, no status, no count. It plans library features only.
The course notes are a source: they show what minilink lacks and set its style, its math and
its notation. Course logistics (terms, cohorts, course lists, lab moves, pinned installs) live
in the teaching repository, never here. It changes when the
direction or a release's goal changes.

## 1. Direction

**The spine** (CONSTITUTION §1.1): a `System`, compiled, rolled out to a `Trajectory`, scored by a
cost, lowered to a `MathematicalProgram`, solved by the `Optimizer`. Three foundations hold it
(the model, the task, the solver boundary) and every approach that controls a vehicle or a robot
is a tool on it. New work reads the core; it does not change it.

**The contribution: the fair comparison across control approaches** (the maintainer,
2026-11-09). One `PlanningProblem` handed to every planner (dynamic programming, LQR, tree
search, trajectory optimization, MPC, reinforcement learning), each answer a `PlanningSolution`
scored by the one judge (`problem.evaluate`, `problem.compare`): the same model, cost, sets,
start law and disturbances for every approach. A comparison is fair when it also reports what
each approach was given and what it spent: the model access (equations, gradients, samples
only), the compute time, the samples or iterations, the numbers a user tuned. This ranks above
new planners. Where the idea is stated is an open question (QUESTIONS, "Where is the fair
comparison stated?").

**One maintainer.** The repository stays manageable by one person: every release carries
consolidation, its target is maintenance cost, never features, and the maintainer picks each
item (TODO §1 says how it is judged).

**The order is the commitment, not the calendar.** Releases carry no dates; a breaking name
lands in a release with its CHANGELOG entry.

## 2. The vision, by chapter

The toolbox chapters on the spine, each with what it holds and the features planned. A planned
feature carries no release: each lands when the maintainer picks it, and its step
is TODO's. *Now* is one phrase.

| Chapter | Now | Planned |
| --- | --- | --- |
| **Modelling and the catalog** | `System`, diagrams, the mechanical family, about fifty plants on both backends, the car ladder to the 3-D car | the catalog trimmed to the supported plants; a standard brake command on the dynamic cars, one brake torque per wheel beside the drive power and the steering angle; the classic first plants (DC motor, tank, ball and beam, quadrotor); one mechanism description (DH or URDF) feeding the dynamics, the kinematics and the drawing; external engines as leaves (MJX; jaxnet's model is one, outside) |
| **Simulation and the sampled loop** | the continuous simulator, the step model, the sampled loop with `%` | the realtime runner on the pure blocks: game mode and hardware in the loop; recorded human demonstrations (the behavior-cloning pipeline) |
| **Analysis and classical control** | linearize, Bode, root locus, margins, sensitivities, PID family, lead | traceable linear analysis (gradients of margins and poles in the parameters); Nichols, overlays |
| **State-space control and estimation** | LQR (infinite, finite, along a trajectory), placement, observers, Kalman, LQG by role | LQG as a planner; the EKF, the time-varying and discrete Kalman filters; the estimation problem; online parameter estimators (recursive least squares, gradient laws); H∞ synthesis |
| **Nonlinear and robot control** | computed torque, sliding mode, task and joint impedance, kinematic laws with a null space, path-tracking laws | the plan's acceleration fed forward (the textbook tracking law); the path-tracking laws closing on every car; adaptive control as a library law |
| **Dynamic programming** | value iteration on a grid (infinite, finite, receding), policy evaluation, the lookup controller | policy iteration; approximate dynamic programming; the terminal set honoured (reachable sets); stochastic and minimax problems on the grid, belief states |
| **Trajectory optimization and MPC** | collocation (trapezoidal, Hermite-Simpson) and shooting, long horizons and a free final time with Ipopt, the MPC on the planner's compiled face, MPPI | polynomial trajectory generation (min-snap, differential flatness); the friction-aware MPC; MPPI's stochastic branch; the compiled faces of LQR and value iteration; iLQR / DDP from parts; CEM; MPC theory in tools (terminal sets, recursive feasibility) |
| **Search and motion planning** | RRT, RRT*, Dubins steering, scenes and clearance fields | workspace geometry in the core (tracks, scenes, `mount`); tree search (A*, rollout, MCTS); the CBF safety filter |
| **Reinforcement learning and imitation** | PPO and SAC in JAX, the Gymnasium bridge | deep Q-learning; SAC's update order; automatic reward scaling; behavior cloning end to end, then diffusion policies; policies transferred across robots by dimensional analysis |
| **Identification and the differentiable path** | the path from parameters to cost, `jax.grad` through any loop, the program export; a system's parameters fitted to its recorded trajectories by least squares | the identification problem, its solution and their methods; fits on measured outputs and unknown starts; experiment design (excitation inputs) |
| **Optimization** | `MathematicalProgram`, SciPy and Ipopt (exact second derivatives, sparse programs), automatic scaling, the least-squares program, first-order methods, a native fixed-step solver | native solvers beyond the proof of concept: tolerances, implicit differentiation, Gauss–Newton, constraints; convergence as stability |
| **Graphics and the reference site** | one plotting contract (matplotlib, Plotly), animation (matplotlib, Plotly, Meshcat, pygame) | the docs site renders the tutorials, a plant gallery, a short concept guide |

## 3. Releases

| Release | Goal | Done when | Rows |
| --- | --- | --- | --- |
| **v0.1** | Simulation, linear control and dynamic programming end to end; `pip install minilink` | shipped, `0.1.1` | — |
| **v0.2** | Classical control: frequency analysis, PID, the sampled loop | shipped, `0.2.0` | — |
| **v0.3** | The complete core: one architecture from the plant to the evaluation and the optimizer, stochastic problems and the sampled loop | shipped, `0.3.0` | — |
| **v0.4.0** | **The new vocabulary**: one vocabulary and one shape per kind of object; breaking names since `0.3.0`, each in the CHANGELOG | shipped, `0.4.0` | — |
| **v0.5.0** | **The core on fewer pieces**: one compiled form per tool on NumPy and JAX, one rule for the automatic step, the features no kept example, tutorial or teaching notebook uses removed, each in the CHANGELOG | shipped, `0.5.0` | — |
| **v0.6** | **The finished features**: trajectories and serial arms, live sampled loops, imitation learning, system identification, scaled solves, and trajectory optimization on long horizons (exact second derivatives, sparsity, Hermite-Simpson, a free final time) | the maintainer's review, teaching checked on it, `0.6.0` tagged | TODO §1 |
| **After v0.6, before v0.7** | **The fair comparison** (§1): `problem.compare` also reports what each approach was given and what it spent, beside its cost | one table says how good each approach is and what it cost | TODO §4 |
| **v0.7** | **The simplified core**: the consolidation, measured in lines removed (TODO §1). Every name the kept examples, tutorials and teaching notebooks use keeps its name and behaviour; a name nothing kept uses may go, listed in the CHANGELOG | the maintainer's pass over the features, the core cut, the numbers re-pinned, `0.7.0` tagged | TODO §1, §2 |
| **After v0.7** | **Features on the core**, each reading the core and never changing it: the planned features of §2, in the order the maintainer picks, each in a minor release | — | TODO §4, §6 |
| **v0.9** | **Freeze candidate**: every question that could still break a public name decided; the trust contract (deprecation policy, pinned export list, CHANGELOG, pinned installs); the docs site renders the tutorials | the maintainer judges the API mature | TODO §5 |
| **v1.0** | **A stable API**: frozen under the deprecation policy, each tool checked against textbook worked examples, green on Windows, macOS and Linux | the maintainer judges it stable | TODO §5 |
| **1.x** | Additive features, from §2 | — | TODO §5, §6 |

## 4. Maturity

Readiness on an internal scale, for planning and review: 0 no code yet, 1 the code works, 2 the maintainer
checked it, 3 its architecture is approved, 4 its integration proposed, 5 its integration
approved, 6 its tests pass, 7 its names and details approved, 8 a demo released, 9 complete.
What each area does is in its docstrings; what is next is TODO's.

| Area | Lane | Level |
| --- | --- | --- |
| Core and diagrams | teaching | 7 |
| Simulation | teaching | 7 |
| Dynamics (abstractions and catalog) | teaching | 7 |
| Control | teaching | 6 |
| Analysis | teaching | 6 |
| Estimation | teaching | 6 |
| Planning: dynamic programming | teaching | 6 |
| Planning: reinforcement learning | teaching | 6 |
| Blocks | teaching | 5 |
| Planning: trajectory optimization | teaching | 5 |
| Optimization | teaching | 5 |
| Planning: search (RRT) | teaching | 5 |
| Planning: path integral (MPPI) | research | 5 |
| Graphics | teaching | 5 |
| Compile | teaching (frozen subset) | 4 |
| Planning: evaluation (the path to the cost) | provisional | 4 |
| Hybrid, step and MPC | research; MPC's teaching name | 4 |
| Geometry and spatial | provisional | 4 |
| Analysis: region of attraction | research | 4 |
| Interfaces (the Gymnasium bridge) | research | 4 |
| Realtime simulation | provisional | 2 |
| System identification | research | 2 |
| C export | research | 1 |
| External multibody leaf (MJX) | research | 0 |

## 5. Out of scope

By decision (CONSTITUTION §1.4): full Simulink parity (a GUI, DAEs, arbitrary multi-clock
scheduling, event-driven switching as a framework feature); a multibody or contact engine; a
batched RL physics engine.

In scope but subsidiary: the sampled loop (`StepSystem`, `SampledSystem`,
`SampledDiagramSystem`), so discrete control laws close the loop on
continuous plants; MPC is its exemplar in the tutorials (RULES 3.7).
