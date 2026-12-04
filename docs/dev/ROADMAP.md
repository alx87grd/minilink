# Minilink Roadmap

Where minilink is going and why. It holds the direction only: the open steps are the rows of
[TODO.md](../plans/TODO.md), the open design questions [QUESTIONS.md](QUESTIONS.md), the
contracts as they are [DESIGN.md](DESIGN.md), what changed for users
[CHANGELOG.md](../../CHANGELOG.md), and the history git. This document links to those homes
and never restates them: no step list, no status, no count. It changes when the direction or a
release's goal changes.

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
item ([consolidation.md](../plans/consolidation.md) §1 says how it is judged).

**The order is the commitment, not the calendar.** Releases carry no dates. Course material
runs on the latest tag; a change that would move a running course's numbers ships behind the
pinned release the course runs on. Two windows matter: between terms (late December to early
January) and between GRO860 cohorts.

## 2. The vision, by chapter

The toolbox chapters on the spine, each with what it holds, where it goes, and what drives it:
the courses (their notes are the textbook the code mirrors) and the maintainer's research.
*Now* is one phrase; the steps are TODO's.

| Chapter | Now | Next | Later | Driven by |
| --- | --- | --- | --- | --- |
| **Modelling and the catalog** | `System`, diagrams, the mechanical family, about fifty plants on both backends, the car ladder to the 3-D car | the catalog trimmed to the supported plants; the classic first plants (DC motor, tank, ball and beam, quadrotor); one mechanism description (DH or URDF) feeding the dynamics, the kinematics and the drawing | external engines as leaves (MJX; jaxnet's finite-element net is one, outside) | GMC714 (kinematics, dynamics, the notes' spatial-mechanics part); GRO501 (multi-physics); the off-road and drone research |
| **Simulation and the sampled loop** | the continuous simulator, the step model, the sampled loop with `%` | the realtime runner on the pure blocks: game mode and hardware in the loop | recorded human demonstrations (the behavior-cloning pipeline) | GRO501 (digital implementation); the racecar and the robots |
| **Analysis and classical control** | linearize, Bode, root locus, margins, sensitivities, PID family, lead | traceable linear analysis (gradients of margins and poles in the parameters) | Nichols, overlays | GRO501 |
| **State-space control and estimation** | LQR (infinite, finite, along a trajectory), placement, observers, Kalman, LQG by role | LQG as a planner; the EKF, the time-varying and discrete Kalman filters; the estimation problem | online parameter estimators (recursive least squares, gradient laws) | GRO501; GRO860's LQR and LQG chapters; friction estimation on the off-road car |
| **Nonlinear and robot control** | computed torque, sliding mode, task and joint impedance, kinematic laws with a null space, path-tracking laws | the plan's acceleration fed forward (the textbook tracking law); the path-tracking laws closing on every car | adaptive control as a library law | GMC714 (arm control I and II, vehicle control) |
| **Dynamic programming** | value iteration on a grid (infinite, finite, receding), policy evaluation, the lookup controller | policy iteration; approximate dynamic programming; the terminal set honoured (reachable sets) | stochastic and minimax problems on the grid, belief states | GRO860 (the notes' parts I to IV) |
| **Trajectory optimization and MPC** | collocation and shooting, the MPC on the planner's compiled face, MPPI | polynomial trajectory generation (min-snap, differential flatness); the friction-aware MPC; MPPI's stochastic branch; the compiled faces of LQR and value iteration | iLQR / DDP from parts; CEM; MPC theory in tools (terminal sets, recursive feasibility) | GRO860 (the notes' trajectory optimization and MPC chapters); GMC714 (vehicle planning); the off-road supervisor |
| **Search and motion planning** | RRT, RRT*, Dubins steering, scenes and clearance fields | workspace geometry in the core (tracks, scenes, `mount`) | tree search (A*, rollout, MCTS); the CBF safety filter | GMC714 (kinematic planning); GRO860's tree-search chapter |
| **Reinforcement learning and imitation** | tabular (Q-learning, SARSA, Monte Carlo), REINFORCE, actor-critic, PPO, SAC in JAX, the Gymnasium bridge | deep Q-learning; SAC's update order; automatic reward scaling | behavior cloning end to end, then diffusion policies; policies transferred across robots by dimensional analysis | GRO860 (parts V); the research on dimensionless policies and on the stability of diffusion policies |
| **Identification and the differentiable path** | the path from parameters to cost, `jax.grad` through any loop, the program export | identification as the program export's first data consumer; experiment design (excitation inputs) | — | GRO501 (models from logs); the off-road car's tires |
| **Optimization** | `MathematicalProgram`, SciPy and Ipopt, first-order methods, a native fixed-step solver | native solvers beyond the proof of concept: tolerances, implicit differentiation, least squares, constraints | convergence as stability | every planner above |
| **Graphics and the reference site** | one plotting contract (matplotlib, Plotly), animation (matplotlib, Plotly, Meshcat, pygame) | the docs site renders the tutorials, a plant gallery, a short concept guide | — | every course; a colleague adopting minilink |

Not planned, and noted so a later choice is deliberate: H∞ synthesis (a chapter of the GRO860
notes), adaptive laws beyond a course lab, multibody contact as the product center.

## 3. Releases

| Release | Goal | Done when | Rows |
| --- | --- | --- | --- |
| **v0.1** | GRO860 end to end, `pip install minilink` | shipped, `0.1.1` | — |
| **v0.2** | GRO501 end to end | shipped, `0.2.0` | — |
| **v0.3** | The complete core: one architecture from the plant to the evaluation and the optimizer, stochastic problems and the sampled loop | shipped, `0.3.0` | — |
| **v0.4** | **The clean surface**: one vocabulary and one shape per kind of object; the consolidation, measured in lines removed ([consolidation.md](../plans/consolidation.md) §1); the demos, tests and course material on the settled names. Breaking names land here, once, with every notebook in the same change | the maintainer's pass over the features, the core cut, the tests rebuilt, the numbers re-pinned, the teaching repository and jaxnet on the new names, `0.4.0` tagged | TODO §1, §2 |
| **v0.5** | **Features on the core**, each reading the core and never changing it: the library side of the pyro parity, identification, LQG as a planner, workspace geometry, the RL follow-ups, native solvers, the serial chain | each row landed or dropped | TODO §4 |
| **v0.9** | **Freeze candidate**: every question that could still break a public name decided; the trust contract (deprecation policy, pinned export list, CHANGELOG, pinned installs); the estimation hole closed; the docs site renders the tutorials | the maintainer judges the API mature | TODO §5 |
| **v1.0** | **A colleague can build a course on it and trust it for three years**: the API frozen under the deprecation policy, the standard syllabus checked against textbook worked examples, course-neutral labs, green on Windows, macOS and Linux, after two cohorts | as stated | TODO §5 |
| **1.x** | Additive features: iLQR from parts, the behavior-cloning pipeline | — | TODO §5 |

## 4. Courses served

A course is served when every topic its notes teach runs on the teaching surface, in Colab and
in the conda environment, with the notebooks in the teaching repository (one list per course in
its `courses/`).

| Course | Term | Notes | Runs on | Gate |
| --- | --- | --- | --- | --- |
| **GRO860**, optimal control and RL | fall | DP-Notes (`Notes_OptiRL.pdf`) | the teaching repository's `courses/gro860.md` | the course list runs top to bottom in Colab and conda (the teaching repository's CI); no name a course notebook imports changes during the term |
| **GRO501**, classical control (the UdeS-Racecar APP) | — | Notes-Commande; the student guide | `courses/gro501.md` | the guide's exercises agree with the hand calculation; the Basic tier only (NumPy, SciPy, Matplotlib), no JAX on its path |
| **GMC714**, robotics: modelling and control | winter | Notes-Robotique-UdeS | its labs, moving from pyro as the maintainer's teaching work ([pyro-port-remaining.md](../plans/pyro-port-remaining.md) §6) | every lab's numerical part is on the teaching surface, its names stable for the term |

Three gates hold for every course, each enforced by a test: student-facing code imports only
through the teaching surface (`test_teaching_imports.py`); the Basic tier runs simulation,
plots, linearization, LQR and value iteration without JAX; wrong-shape equations fail at
`compile()`.

## 5. Maturity

Readiness on an internal scale, for planning and review: 1 the code works, 2 the maintainer
checked it, 3 its architecture is approved, 4 its integration proposed, 5 its integration
approved, 6 its tests pass, 7 its names and details approved, 8 a demo released, 9 complete.
What each area does is DESIGN's; what is next is TODO's.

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
| Identification | planned | 1 |
| C export | research | 1 |
| External multibody leaf (MJX) | research | 0 |

## 6. Out of scope

By decision (CONSTITUTION §1.4): full Simulink parity (a GUI, DAEs, arbitrary multi-clock
scheduling, event-driven switching as a framework feature); a multibody or contact engine; a
batched RL physics engine.

In scope but subsidiary: the sampled loop (`StepSystem`, `SampledSystem`,
`SampledDiagramSystem` and the host clock runner), so discrete control laws close the loop on
continuous plants; MPC is its exemplar in the tutorials (RULES 3.7).
