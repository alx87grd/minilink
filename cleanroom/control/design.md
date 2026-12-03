# Control and analysis, designed from the requirements

**What it is:** the smallest control and analysis toolbox that serves the hard requirements
(the ten flagship examples, the four games, the 20 course notebooks), designed from those
scripts and the textbook before the current code of `minilink/control/` and
`minilink/analysis/` was opened.
**Read first:** the requirements below, then the shape (section 2), then the options kept and
dropped with their reasons (section 4).
**Written before:** any reading of `minilink/control/` or `minilink/analysis/`. Outside the area
the design reads only the classes it plugs into: `System` / `DynamicSystem` and their ports,
the `ErrorDriven` port layout (`core/roles.py`), `LinearizedSystem` and `LTISystem`
(`dynamics/abstraction/state_space.py`), `TransferFunction` (`blocks/`), `StateObserver`
(`estimation/`).

## 1. What the requirements ask of the area

Each row is a call a hard requirement makes (H: an example or a game; C: a course notebook;
T: a tutorial only, a soft requirement; N: a teaching notebook outside the course lists or a
workbench file, not a requirement). The options are those written at the call site; every
other option is left at its default in every requirement.

### 1.1 Linear analysis (the analysis package)

| Call | Written options | Who |
| --- | --- | --- |
| `sys.linearize(x_bar)`, `linearize(sys, x_bar, u_bar, eps=0.01)` → a linear model with `A()`, `B()`, `C()`, `D()`, printable | `x_bar`, `u_bar`, `eps` | H cartpole_lqg, pendulum_classical_control; C cartpole_lqr, cartpole_dynamic_controller; T many |
| `linearize(sampled_loop, x_bar)` → a step model in `z` | — | T advanced/01 |
| `sys.jacobian(of="f", wrt="x" \| "u" \| "d" \| "params", x_bar, u_bar)` | `of`, `wrt`, the point | H cartpole_lqg (`wrt="d"`, a named port), pendulum_pid_autotuning (`wrt="params"`) |
| `sys.find_equilibrium(x_guess)` | `x_guess` | H pendulum_classical_control |
| `controllability(sys, x_bar)`, `observability(sys, x_bar)` → `(matrix, rank)` | the point | H cartpole_lqg, pendulum_classical_control; C numpy_state_space |
| `transfer_function(sys)`, `sys.transfer_function(x_bar)` → a `TransferFunction` block, printable, `.numerator`, `.denominator` | the point | H pendulum_classical_control; C numpy_state_space |
| `pzmap(sys)` → `(zeros, poles, gain)`; `plot_pzmap(sys)`, `sys.plot_pzmap()` | — | C numpy_state_space, siso_transfer_function_analysis; H pendulum_classical_control |
| `sys.plot_bode(margins=False)` on a TF, a series chain `C >> H`, a loop `C @ H` | `margins` | H pendulum_classical_control; C siso_transfer_function_analysis |
| `sys.plot_root_locus(show=False)` → a figure whose axes are set by hand | `show` | H, C |
| `sys.plot_step_response()` | — | H, C |
| `margins(L)` → `(gm, pm, w_pc, w_gc)` | — | H pendulum_classical_control |
| `region_of_attraction(loop, x_bar)` → an `EllipsoidSet`; `plot_region_of_attraction(loop, region)` | — | H pendulum_classical_control |
| `sys.animate_modal(x_bar)` | — | H cartpole_lqg, pendulum_classical_control |
| `plot_bode(loop, of=("y", 0), wrt=("r", 0), method="jax")`, `plot_pzmap(step_model)`, `sampled.plot_bode(x_bar=…)` | channel, `method` | T advanced/01, advanced/05 |
| `plot_nyquist`, `bode`, `root_locus`, `step_response`, `step_info`, `frequency_response`, the sensitivity functions `S`, `T`, `PS`, `CS` | — | N frequency_response, sensitivity_functions; T basics/02 (`plot_nyquist`) |

### 1.2 Design (the control package)

| Call | Returns | Who |
| --- | --- | --- |
| `lqr(sys, Q, R, x_bar=)`, `lqr(lti, Q, R)` | a state-feedback block, `params["K"]` | H cartpole_lqg, pendulum_classical_control; C cartpole_lqr; T |
| `lqr_gain(A, B, Q, R)`, `place_gain(A, B, poles)` | the gain `K` (arrays) | C numpy_state_space |
| `place(sys, poles)` | a state-feedback block | C numpy_state_space |
| `lqr_finite_horizon(lti, Q, R, S_f, T)` | a time-varying feedback, `plot_gain_schedule()` | C cartpole_lqr |
| `lqr_trajectory(sys, traj, Q, R)` | a feedback along the plan, `plot_gain_schedule()` | H cartpole_swingup_trajopt, pendulum_compare_planner; C cartpole_lqr |
| `lqg(sys, Q, R, Q_n, R_n, x_bar=)` | the compensator box (observer and gain), scored by `problem.evaluate(…, backend="jax", n_trials=200)` | H cartpole_lqg |
| `kalman(sys, Q_n, R_n, x_bar=)`, `kalman_gain(A, C, Q_n, R_n)` | an observer block; the gain `L` | H cartpole_lqg; C numpy_state_space (estimation package, beside this area) |
| `lqr_gain_schedule` | imported, never called | C cartpole_lqr |
| `LQRPlanner` builds a constant and a time-varying state feedback | the planner's controller | C (four notebooks), H pendulum_compare_planner |

### 1.3 Control laws (blocks)

| Block | Written options | Who |
| --- | --- | --- |
| `PID(Kp, Ki, Kd, tau)` | `ports="reference"`, `u_min`, `u_max` | H pendulum_classical_control, pendulum_pid_autotuning (gains tuned through `jax.grad`); C siso_transfer_function_analysis, racecar_toward_mpc |
| `PI(Kp, Ki, ports="reference", u_min, u_max)` | the speed loop wired by hand | H racecar_kinematic_mppi |
| `P`, `PD`, `Impedance` | `ports="reference"`, `tau` | T only; N classical_family, workbench log |
| `StateFeedback(K, x_bar)` | built by `lqr`, `place`, `LQRPlanner`; once by hand | H, C (built); T advanced/04 (by hand) |
| time-varying and trajectory feedback | built by the LQR tools | H, C |
| `TaskImpedance(arm, gravity_comp, Kp, Kd, show_task_force, task_force_scale)` | the hand's spring and damper, its force drawn | H robot_arm_impedance, game_ur5_setpoint |
| `NeuralPolicy` | built by the RL planner as its actor | H drone_learns_to_fly; C drone_ppo and two more |
| `OutputReference(K, N)`, `Lead`, `luenberger` | — | N state_space_design, frequency_response |
| `JointImpedance`, `ComputedTorque`, `SlidingMode`, `TaskKinematic(Nullspace)`, `IntegralImpedance`, `PurePursuit`, `Stanley`, `LineOfSight`, `HeadingController` | — | N teaching scripts (robotic, non_linear, driving, auto_tuning); workbench's dynamic_supervisor prototype; GMC714 (ROADMAP §4.3, not a requirement of this run) |

What the syllabus reads into these calls (context.md §1): GRO501 teaches every step three
times, by hand with NumPy/SciPy, with python-control, then with minilink, so a minilink verb
must return the same numbers as the hand calculation and the same kinds of values (`pzmap`
→ `zeros, poles, gain` as `ss2zpk` does; `controllability` → the matrix and its rank). The
Basic tier (gate 2 of §4.2, gate 4 of §4.1) forbids JAX on the GRO501 path: every analysis and
design verb runs on NumPy/SciPy. GRO860 uses `linearize`, `lqr` and the LQR family as
planners beside value iteration and RL, so LQR has to give a block a loop closes on with `@`
and a law the planner face can score.

## 2. The shape

### 2.1 One idea carries the analysis package: every linear verb reads `(A, B, C, D)` and a point

Every linear tool needs the same thing first: the matrices of a linear model at an operating
point, and for the SISO tools one channel of it. So the package has one boundary function,

```python
lin = linearize(sys, x_bar=None, u_bar=None, *, t=0.0, params=None, method="auto", eps=1e-6)
```

returning the core's `LinearizedSystem` (a `System`, printable, with `A()…D()` and its point
`x_bar`, `u_bar`, `y_bar`). A model that already holds constant matrices (`LTISystem`,
`LinearizedSystem`, a `TransferFunction` block, a catalog plant written as `ẋ = A x + B u`) is
read as it is, never differentiated, so `SingleMass().A()` and the analysis of it agree to the
last digit, as the GRO501 notebook's side-by-side needs. A step or sampled system is
linearized in `z` (the core's `LinearizedStepSystem`), and every tool below reads its matrices
the same way, `s` or `z` deciding only the frequency variable and the stability boundary.

Every other analysis verb then has one signature:

```python
verb(sys, x_bar=None, u_bar=None, *, of=None, wrt=None, <the verb's own numbers>)
```

`x_bar` and `u_bar` default to the system's nominal state and input; `of` and `wrt` pick the
SISO channel (`("y", 0)`, `("r", 0)`, the first output and the first input by default). The
linearization's own knobs (`t`, `params`, `method`, `eps`) are **not** repeated on every verb:
a caller who needs them linearizes first and hands the linear model on
(`plot_bode(linearize(loop, method="jax"), of=…, wrt=…)`), the model being read as is. This
removes four keywords from each of about fifteen verbs and their `System` shortcuts, and it is
also the shape the planned traceable analysis (S73) wants: `params` enters at one place,
`linearize`, and the frequency math downstream is plain `xp` algebra on `A, B, C, D`.

### 2.2 The modules

```text
minilink/analysis/
    linearization.py   jacobian, linearize                     the boundary: (A, B, C, D) at a point
    equilibria.py      find_equilibrium                        f(x̄, ū) = 0 from a guess
    structural.py      controllability, observability           𝒞, 𝒪 and their ranks
    frequency.py       the SISO channel: pzmap, transfer_function, frequency_response, bode,
                       margins, root_locus, nyquist, step_response, step_info, and plot_* of each
    lyapunov.py        region_of_attraction, plot_region_of_attraction
    modal.py           modal_trajectory (a Trajectory; animate_modal is sys.animate of it)
    sensitivity.py     S, T, PS, CS of a plant and a controller (middle tier)
minilink/control/
    design.py          lqr_gain, place_gain, lqr, place, lqr_finite_horizon, lqr_trajectory, lqg
    linear.py          StateFeedback, TrajectoryFeedback (the time-varying law is its constant-path case)
    pid.py             P, PI, PD, PID on the ErrorDriven port layout
    robotic.py         TaskImpedance (and the GMC714 laws, middle and light tiers)
    neural.py          NeuralPolicy
```

Each file reads top to bottom as its chapter: the public verbs first, each in the beats of
RULES 5.3, the machinery (channel selection, default grids, figure assembly) below its banner.

### 2.3 The verbs and their mathematics

**`jacobian(sys, of="f", wrt="x", x_bar, u_bar, *, t, params, method, eps)`.** `of` is `"f"`,
`"h"` or an output port; `wrt` is `"x"`, `"u"`, an input port (the disturbance `"d"` of
`cartpole_lqg`) or `"params"` (a tree of arrays, one `∂f/∂p` per leaf). Two methods: central
differences `(f(z + ε eᵢ) − f(z − ε eᵢ)) / 2ε` (NumPy, every system), and `jax.jacfwd` (exact,
when JAX is installed and `f` traces). `method="auto"` takes JAX when it is installed and the
system traces, else differences; this is the core's one automatic rule, not a new switch.
`linearize` is four calls of it and the point: `A = ∂f/∂x`, `B = ∂f/∂u`, `C = ∂h/∂x`,
`D = ∂h/∂u`, `dx̄ = f(x̄, ū)`, `ȳ = h(x̄, ū)`.

**`find_equilibrium(sys, x_guess, u_bar)`** solves `f(x, ū) = 0` by `scipy.optimize.root`
from the guess; refuses when the residual stays above `tol`.

**`controllability(sys, x_bar, u_bar)`** returns `(𝒞, rank)` with `𝒞 = [B, AB, …, Aⁿ⁻¹B]`,
the rank counted on the SVD, `σᵢ > tol σ₁`; `observability` is its dual,
`𝒪 = [C; CA; …; CAⁿ⁻¹]`. Both take a system or a linear model (the GRO501 notebook passes
both).

**The SISO channel.** One machinery helper picks `(A, b, c, d)` for `of`, `wrt` from the
linear model. Everything below is a few lines on those four arrays:

- `pzmap` → `(zeros, poles, gain)`: `poles = eig(A)`; the zeros are the finite generalized
  eigenvalues of the Rosenbrock pencil `([[A, b], [c, d]], [[I, 0], [0, 0]])`; `gain` the
  first nonzero Markov parameter (`d`, else `c Aʳ⁻¹ b`), so `G(s) = gain ∏(s − zᵢ)/∏(s − pᵢ)`.
  The pairs a pole and a zero cancel (`|p − z| ≤ 10⁻⁶ max(1, |p|)`) are removed, so the map
  shows the transfer function, never a hidden mode twice (ROADMAP §4.2: cancellation by
  default). No `minimal=` keyword: no requirement turns it off.
- `transfer_function` → the core's `TransferFunction` block of `gain ∏(s − zᵢ)` over
  `∏(s − pᵢ)`: the same cancellation, the textbook `G(s) = c (sI − A)⁻¹ b + d` written as
  its zero-pole-gain form.
- `frequency_response(sys, w)` → `(w, G)`, `G(jω) = c (jωI − A)⁻¹ b + d` as one batched
  solve (in `z`: `z = e^{jωΔ}`); `bode` → `(w, |G| in dB, ∠G in degrees, unwrapped)`. The
  default grid spans two decades around the slowest and the fastest pole and zero.
- `margins(L)` → `(gm, pm, w_pc, w_gc)`, grid-free: the crossings `|L(jω)| = 1` and
  `∠L(jω) = −180°` are bracketed on a log grid and refined by `brentq`; `pm = 180° + ∠L(jω_gc)`
  and `gm = 1 / |L(jω_pc)|` (a ratio); `inf` and `nan` where a crossing does not exist.
- `root_locus(L, gains)` → `(gains, roots)`: the closed-loop poles of `u = −k y`, the
  eigenvalues of `A − k b (1 + k d)⁻¹ c`, one row per gain, each row ordered to continue the
  branches of the row before.
- `nyquist(L, w)` → `(w, L(jω))` on `ω ∈ (−∞, ∞)`; `plot_nyquist` draws it and `−1`.
- `step_response(sys, tf, n_samples)` → `(t, y)`, the exact response to a unit step on the
  input channel: `[x(t); 1] = exp([[A, b], [0, 0]] t) [0; 1]`, `y = c x + d`; in `z` the
  recursion `x_{k+1} = A x_k + b`. `step_info(t, y)` → a dict of the textbook numbers
  (steady state, overshoot %, rise time 10–90 %, settling time 2 %).
- `plot_bode`, `plot_pzmap`, `plot_root_locus`, `plot_step_response`, `plot_nyquist`: each
  computes with its verb and hands the arrays to the graphics layer, returning its figure
  (`PlotResult`, so `.axes` and `.show()` work, as the course notebook uses). `plot_bode`
  marks the margins when `margins=True`.

**`region_of_attraction(sys, x_bar, *, Q=None, n_samples=None)`** → the `EllipsoidSet`
`{(x − x̄)ᵀ P (x − x̄) ≤ c}`: `A` from `linearize`, `P` from the Lyapunov equation
`AᵀP + PA = −Q` (`Q = I` by default), `V̇(x) = 2 (x − x̄)ᵀ P f(x, ū)` evaluated on seeded
samples of the state box, and `c` the least `V` among the samples where `V̇ ≥ 0` (an estimate
from samples, not a proof, and said so in its docstring). `plot_region_of_attraction(sys,
region)` draws the ellipse over the phase portrait (graphics). One method only: the
simulation method of the same ellipse is no requirement's.

**`modal_trajectory(sys, x_bar, mode, amplitude, tf, n_samples)`** → a `Trajectory`
`x(t) = x̄ + a Re(vᵢ e^{λᵢ t})` from `eig(A)`; `animate_modal` is `sys.animate` of it. The
analysis returns a core object, the graphics animate it; no separate modal module of figures.

### 2.4 The design verbs (control/design.py)

A gain verb on arrays, and a block verb on a system that linearizes once and wraps the gain
in a block at the operating point. The two are the two things GRO501 teaches: the gain by
hand (`K` from the Riccati equation, the closed-loop poles `eig(A − BK)`), then the block a
loop closes on.

| Arrays | System | Mathematics |
| --- | --- | --- |
| `lqr_gain(A, B, Q, R)` → `K` | `lqr(sys, Q, R, x_bar, u_bar)` → `StateFeedback` | `AᵀP + PA − PBR⁻¹BᵀP + Q = 0`, `K = R⁻¹BᵀP` |
| `place_gain(A, B, poles)` → `K` | `place(sys, poles, x_bar, u_bar)` → `StateFeedback` | `eig(A − BK) = poles` (`scipy.signal.place_poles`) |
| — | `lqr_finite_horizon(sys, Q, R, S_f, horizon, n_samples)` → `TrajectoryFeedback` | `−Ṗ = AᵀP + PA − PBR⁻¹BᵀP + Q`, `P(T) = S_f`, `K(t) = R⁻¹BᵀP(t)` |
| — | `lqr_trajectory(sys, traj, Q, R, S_f)` → `TrajectoryFeedback` | the same equation on `A(t), B(t)` linearized along `(x_d(t), u_d(t))` |
| (`kalman_gain(A, C, Q_n, R_n)` → `L`, estimation) | `lqg(sys, Q, R, Q_n, R_n, x_bar, u_bar)` → a diagram | the observer `x̂̇ = A x̂ + B u + L (y − C x̂ − D u)` and `u = −K x̂`, around the point |

The Riccati differential equation is integrated backward once, by one helper shared by the two
time-varying verbs (and by `LQRPlanner`, outside the area): it is the one generic building
block of the family (RULES 7.8). `lqg` returns a two-block `DiagramSystem` (the observer and
the gain, the command fed back to the observer), so the compensator is built of the blocks a
student already met, not a third class; its input is `y`, its output `u`, and `@` closes it on
the plant.

### 2.5 The control laws (blocks)

- **`StateFeedback(K, x_bar=None, u_bar=None)`**, static: input `x`, output
  `u = ū − K (x − x̄)`; `K`, `x_bar`, `u_bar` in `params` (numbers only, so `jax.grad` and
  `problem.evaluate(backend="jax")` reach them).
- **`TrajectoryFeedback(t, K, x_d, u_d)`**, static and time-varying: `u = u_d(t) − K(t)
  (x − x_d(t))`, the three sampled arrays read by linear interpolation in `t`, held at the
  ends. The finite-horizon LQR is its case with a constant `x_d = x̄`, `u_d = ū`; one class, not
  two. `plot_gain_schedule()` draws `K(t)` entry by entry.
- **`P`, `PI`, `PD`, `PID`**, four classes, one law each, on the core's `ErrorDriven` port
  layout (`ports="error"`: input `e`, the compensator form `C >> H`, `C @ H`;
  `ports="reference"`: inputs `r`, `y`, the controller form wired by hand). Four, not one
  `PID` with zero gains, because the state is the lesson: `P` is static, `PI` holds `∫e`,
  `PD` the derivative filter `τ ẏ_f = e − y_f`, `PID` both; a `PID(Kp)` would carry an
  integrator pole the root locus of a P loop must not show. Each law is written in its own
  `f` and `h`:
  `u = Kp e + Ki z + Kd (e − y_f)/τ`, `ż = e`, `ẏ_f = (e − y_f)/τ`. Limits: `u_min`, `u_max`
  saturate `u`, and the integrator stops while the command is saturated and the error pushes
  further (clamping anti-windup), the one anti-windup scheme the courses teach. `dim` channels
  at once, the gains broadcast.
- **`TaskImpedance(arm, Kp, Kd, gravity_comp=False)`**: `τ = J(q)ᵀ [Kp (r − p(q)) − Kd J(q) q̇]
  + g(q)` when gravity is compensated; the arm's kinematics read from the plant it is built
  on; the task-force arrow (`show_task_force`, `task_force_scale`) declared as a shape like any
  skin, since both hard scripts draw it.
- **`NeuralPolicy`**: `u = π_θ(x)`, a static block whose `params` are the network's weights;
  its training belongs to the RL planner (another area). Not prototyped here.

## 3. What a requirement script looks like on this shape

Unchanged, every hard requirement script: the public names and their call forms are kept.
The only edits the hard cut asks of the requirement files are listed in the report (the
`lqr_gain_schedule` import in `cartpole_lqr`; the tutorial `advanced/05` passing `method=`
through `linearize`).

## 4. The options kept, and why each exists

| Option | Kept? | Why |
| --- | --- | --- |
| `x_bar`, `u_bar` on every linear verb | yes | the operating point is the textbook's; every requirement passes it |
| `of`, `wrt` on the SISO verbs | yes | the channel of a MIMO system or a diagram (`advanced/05`, the sensitivity functions are channels of one loop) |
| `t`, `params`, `method`, `eps` on every linear verb | **no**, on `linearize` and `jacobian` only | one entry for the linearization's knobs; `eps` used once (`cartpole_dynamic_controller` on `linearize`), `method` once (a tutorial) |
| `method="auto" \| "jax" \| "fd"` on `jacobian` / `linearize` | yes | JAX is an accelerator (exact derivatives, `wrt="params"` traced), differences the Basic tier's path |
| `minimal=` | no | cancellation always on; no requirement turns it off |
| `margins=` on `plot_bode` | yes | two course calls turn it off |
| `gains=` on `root_locus` | yes | the explicit sweep a student asks for |
| `tf`, `n_samples` on `step_response` | yes | the horizon of the plot |
| `method=` on `region_of_attraction` | no | the simulation method is no requirement's |
| `ports=` on the PID family | yes | the hand-wired inner loops of two hard scripts |
| `u_min`, `u_max` | yes | the PI speed loop of `racecar_kinematic_mppi` |
| `e_int_min`, `e_int_max`, `y_filt0` | no | defaults in every requirement |
| `dim` on the PID family | yes | the gains broadcast; costs nothing |
| `tracking_ref`, `gravity`, `task_target_radius` on `TaskImpedance` | no (hard cut) | defaults in every requirement |
| Two classes for time-varying and trajectory feedback | no, one | the constant path is a case of the moving one |
| A separate Riccati module | no | one backward-integration helper in `design.py` |

## 5. What the design leaves to the other areas

The `System` shortcuts (`sys.linearize`, `sys.plot_bode`, …) are the core's facades; this
design asks them to delegate with the short signature of 2.1. The figures are the graphics
area's (a frequency plot is arrays handed to the plotting contract). `kalman`, `luenberger` and
`StateObserver` live in `estimation/`, which no area of this run owns; the design uses them
as they are and names the dual verbs where they meet `lqg`. `LQRPlanner` (planners area) calls
`lqr_gain` and the Riccati helper.

## 6. What the prototype and the course changed in this design (written after the prototype ran)

Recorded here rather than folded back into the sections above, so the design as first written
stays readable next to what the prototype taught.

- **The Jacobian is the core's, not the area's.** The first prototype differentiated in the
  area (its own central differences and `jax.jacfwd`, about 70 code lines) and compiled the
  system twice per call, which made it 2 to 7 times slower than today. The compiled evaluator
  of the core already builds and keeps each derivative (`evaluator.jacobian(of, wrt, …)`), and
  trajectory optimization and MPC need it there. `jacobian` in the area is now the textbook
  entry: the operating point's defaults (the nominal state and input, `sys.realize(None)` for the
  parameters, random blocks at their mean), then the evaluator's derivative.
- **The Riccati differential equation is swept by the exact Hamiltonian step**, not by an ODE
  solver. The GRO860 notebook `cartpole_lqr` teaches that step in its own text ("no
  integration error, no stiffness, and S symmetric by construction"), so the prototype's first
  `solve_ivp` sweep, though as accurate, taught a different method than the course. One helper
  serves both time-varying verbs: `riccati_backward(A_k, B_k, Q, R, S_f, t)`, the finite horizon
  being the case of constant `A_k`, `B_k`.
- **Where `A(t)` is frozen on an interval is a choice with a measured cost.** Along the 41-sample
  swing-up plan, freezing `A, B` at each interval's first sample (today's rule, kept in the
  prototype so the numbers match) gives `K(0) = [1.05, −2.22, 2.02, −0.74]`; the same sweep on the
  plan resampled 100 times finer converges to `[0.94, −1.04, 1.79, −0.81]`. Freezing at the mean
  of the interval's two ends gives `[0.91, −0.83, 1.74, −0.88]` on the coarse plan, five times
  closer, with the same exact step. A decision for the maintainer (the report).
- **A system without inputs** (a closed loop) linearizes to `B` with no column; the first
  prototype handled it by accident, the second by name.
