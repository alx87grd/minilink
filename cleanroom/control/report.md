<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Control and analysis: the clean-room report

**What this is:** the control and analysis part of the overnight clean-room review (`minilink/control/`, `minilink/analysis/`). I designed the smallest version that runs the hard requirements, before reading today's code. I proved it with a prototype on five requirement scripts, then compared it with today's code, module by module.
**Files on `claude/cleanroom-run`, under `cleanroom/control/`:** `design.md` (the design written before reading the code, and its section 6 on what the prototype changed), `prototype/`, `run_requirements.py` and `results.json` (today against the prototype, seeded), `usage.py` (where each public name and option is written, by tier), `count_lines.py` (the line counter), `JOURNAL.md`.
**How lines are counted:** code lines only: not blank, not a comment, not a docstring (`count_lines.py`). Numbers marked *est.* are estimates; the others are measured.

## 1. In plain words

- **The prototype does the hard requirements' job in about a quarter of the code.** It covers linearization, the one-channel tools (poles and zeros, Bode, margins, root locus, step response), controllability and observability, the region of attraction, the modal motion, the LQR family, LQG, and the PID family and state-feedback blocks. That is 724 code lines, against about 2,713 for the same modules today. All five requirement scripts give today's numbers: byte-identical, or within 1e-13. The one exception is the region-of-attraction level, an estimate from random samples, which differs by 1.2 % (tolerance 10 %).
- **Most of today's extra code is not textbook mathematics.** It is a layer of options and plumbing that each grew for one use:
  - Every analysis verb (13 of them) and its `System` shortcut repeats the linearization's four knobs (`t, params, method, eps`).
  - A discrete-time (z-domain) branch runs through ten functions. Only one tutorial uses it.
  - There are two classes where one does the job, three times over: time-varying vs trajectory feedback, `Impedance` vs `JointImpedance`, and `GaussianPolicy` vs the RL planner's own Gaussian heads.
  - The four sensitivity functions each repeat the same loop computation.
  - The math module `linearization.py` imports graphics.
  - Options have no requirement user, and many have no user at all: `method="simulation"` and `basin=` on the region of attraction, six display options on `NeuralPolicy`, `minimal=`.
- **Some of today's code earns its place, and the prototype had to learn it:**
  - **The exact Hamiltonian step for the Riccati equation.** The GRO860 notebook `cartpole_lqr` teaches it in its own text. My first prototype used an ODE solver instead, which was accurate but taught a different method. I reverted to the exact step.
  - **The Jacobian belongs to the core's compiled evaluator, not to this area.** My first prototype re-differentiated in the area and was 2 to 7 times slower.
  - **Ackermann's formula for one input.** It is the textbook formula, and it gives the same numbers as the general solver to 2e-15.
- **A measured accuracy finding.** Along the 41-sample swing-up plan, today's Riccati sweep holds `A(t), B(t)` at each interval's first sample. That gives `K(0) = [1.05, −2.22, 2.02, −0.74]`, against the converged `[0.94, −1.04, 1.79, −0.81]` (the plan resampled 100 times finer). Holding the mean of each interval's two ends gives `[0.91, −0.83, 1.74, −0.88]` with the same exact step: about five times closer. Adopting it would change the numbers in `cartpole_lqr` and the swing-up example (decision 3).
- **What the hard cut must not do.** ROADMAP §4.3 promises the GMC714 robot laws on the teaching surface, with names frozen for the term starting January 9: `Impedance`, `JointImpedance`, `TaskImpedance`, `ComputedTorque`, `SlidingMode`, task-space position control with a nullspace posture. ROADMAP §4.2 marks the sensitivity functions and `OutputReference` green for GRO501. The hard cut shows how small the area can be; the middle point is the one I recommend.

**Totals at each point** (code lines, `minilink/control` + `minilink/analysis`):

| Point | Lines | What it keeps |
| --- | --- | --- |
| Today | 4,217 | everything |
| Light trim | ≈ 3,860 *est.* | today's features, with the duplication and layering removed |
| Middle (my recommendation) | ≈ 1,900 *est.* | hard cut + z-domain, port selectors, sensitivity functions, `OutputReference`, the GMC714 laws, the teaching refusals |
| Hard cut | ≈ 1,075 *est.* (724 measured for the prototyped part) | only what the examples, games and 20 course notebooks run |

## 2. The requirements and the evidence

The hard requirements that reach the area: `pendulum_classical_control`, `cartpole_lqg`, `cartpole_swingup_trajopt`, `pendulum_compare_planner`, `pendulum_pid_autotuning`, `robot_arm_impedance`, `game_ur5_setpoint`, `racecar_kinematic_mppi`, `drone_learns_to_fly` (through the RL planner's `NeuralPolicy`), and the course notebooks `numpy_state_space`, `siso_transfer_function_analysis`, `cartpole_lqr`, `cartpole_dynamic_controller` and `cartpole_static_controller`. `design.md` §1 has the table of calls and their written options.

**The prototype against today** (`run_requirements.py`, every number seeded, both sides calling today's minilink for everything outside the area):

| Requirement | Numbers compared | Result |
| --- | --- | --- |
| `pendulum_classical_control` | equilibrium, A, B, H(s), H's step response, PID loop margins, Bode, root locus at 3 gains, closed-loop poles, zeros and gain, the CL step response, ranks, LQR K, the loop's final state, region P and level | all within 1e-13; region level 1.2 % (tolerance 10 %, a sampled estimate) |
| `cartpole_lqg` | Jacobians in x, u and the disturbance port, 𝒞, 𝒪, ranks, K, L, noisy-loop final state, **LQG Monte Carlo objective (200 trials, JAX)** | all byte-identical |
| GRO501 `numpy_state_space` + `siso_transfer_function_analysis` | pzmap, 𝒞 and 𝒪, G(s), `place_gain`, `place`, `lqr_gain`, `kalman_gain`, `kalman`, step responses, Bode, margins, root locus, CL poles and zeros | all within 2e-15 |
| GRO860 `cartpole_lqr` + the swing-up tracking law | A, B, infinite and finite-horizon K, costs from 3 starts, **K along the swing-up plan**, tracking loop final state | all within 1e-14 |
| `pendulum_pid_autotuning` | ∂f/∂p, the digital PID loop's cost, **dJ/d(Kp, Ki, Kd) through `jax.grad`** | all byte-identical |

Seconds per script (one run each, today first, so today pays the JAX warm-up; not a speed measurement): 5.8 / 4.2, 4.5 / 3.4, 1.4 / 1.0, 2.9 / 4.0, 2.6 / 2.1 (today / prototype). The prototype is not slower in any way that matters. The first prototype was 2 to 7 times slower, until its Jacobian read the core's evaluator.

**Usage by tier** (`usage.py`; one file counts once; hard = examples, games and the 20 course notebooks; tutorial = minilink's `tutorials/`; teaching = the rest of the teaching repository):

- **No user in any tier:** `linearize_matrices`, `controllability_matrix`, `observability_matrix` (used internally), `modal_analysis`, the `poles` verb, `TimeVaryingFeedback` and `TrajectoryFeedback` by name (built by the design verbs), `GaussianPolicy`, `SquashedGaussianPolicy`, `angle_features`, `NeuralPolicy`'s `squash` / `show_setpoint` / `setpoint_plant` / `task_target`, `region_of_attraction(method="simulation")`, `basin=`, `K_after`, `e_int_min` / `e_int_max`, `y_filt0`.
- **Tutorial or teaching only:** `nyquist` / `plot_nyquist`, `frequency_response`, `step_info`, the four sensitivity functions, `OutputReference`, `P`, `PD`, `Impedance`, `IntegralImpedance`, `JointImpedance`, `TaskKinematic` and its nullspace twin, `ComputedTorque`, `SlidingMode`, the four path-tracking laws (teaching `driving/` and workbench `dynamic_supervisor`), diagram wires as `of=` (only `examples/triage`), the z-domain (tutorial `advanced/01`).
- **`after="stationary"`** appears only in the *prose* of the course notebook `cartpole_lqr`, never in a call.

## 3. The proposed shape

```text
minilink/analysis/
    linearization.py   jacobian (the operating point's defaults, then the core evaluator's derivative),
                       linearize → LinearizedSystem (a linear model read as is), find_equilibrium
    structural.py      controllability, observability (+ their array twins), one rank rule
    frequency.py       the one-channel tools on (A, b, c, d): pzmap, transfer_function, frequency_response,
                       bode, margins (grid-free crossings), root_locus, nyquist, step_response, step_info;
                       plot_* hand arrays to graphics
    lyapunov.py        region_of_attraction (Lyapunov method), plot_region_of_attraction
    modal.py           modal_trajectory → Trajectory; animate_modal = sys.animate of it
    sensitivity.py     one loop computation; S, T, PS, CS as four one-line verbs
minilink/control/
    design.py          lqr_gain, place_gain, lqr, place, lqr_finite_horizon, lqr_trajectory, lqg,
                       one Riccati sweep (exact Hamiltonian step), shared with LQRPlanner
    linear.py          StateFeedback, OutputReference, TrajectoryFeedback (the time-varying regulator its case)
    pid.py             P, PI, PD, PID: four classes, each its own f and h, clamping anti-windup
    robotic.py         Impedance (gravity from a plant when asked), TaskImpedance, ComputedTorque,
                       SlidingMode, TaskKinematic(+Nullspace)
    neural.py          NeuralPolicy (MLP on normalized features, bounded output)
```

The rules that shape it:

1. **Linearize first, then analyse.** Every analysis verb reads `verb(sys, x_bar=None, u_bar=None, *, of=, wrt=, <its own numbers>)`. The linearization's knobs (`t, params, method, eps`) live on `linearize` and `jacobian` only. A caller who needs them hands a linear model on (`plot_bode(linearize(loop, method="jax"), of=…)`). This also gives the planned traceable analysis (S73) one entry for `params`.
2. **The Jacobian is the core's.** The area adds the textbook defaults (nominal point, parameters at their mean via `sys.realize(None)`) and the JAX-tracing fallback.
3. **One Riccati sweep** `riccati_backward(A_k, B_k, Q, R, S_f, t)`, the exact step on each interval. The finite horizon is its case with constant `A_k`, `B_k`; `LQRPlanner` calls it too.
4. **One class per law a student learns.** `P`, `PI`, `PD`, `PID` are written separately, because the state is the lesson. `TrajectoryFeedback` covers the time-varying regulator, because a constant reference is a case of a moving one. `Impedance` covers the joint impedance, because gravity feedforward is a term, not a second law.
5. **The math modules import no graphics.** Channel labels and figure descriptions move to `graphical/control` (the graphics area's).

## 4. The spectrum, module by module

Scores: S simplicity, R readability, M modularity, V verb interface; ++ best, + better than today, 0 as today, − worse.

### 4.1 Linearization, Jacobian, equilibria (today 552: `derivatives` 63, `linearization` 454, `equilibria` 24, `discretization` 11)

*What it is for:* the bridge from any `System` to the textbook `ẋ = A x + B u`. It is the first step of GRO501 and of every LQR in GRO860. The `wrt="params"` Jacobian carries the gradient pillar (PID autotuning) and S73.

| Point | Lines | What is lost | What breaks | S R M V |
| --- | --- | --- | --- | --- |
| Hard cut (prototype) | 116 measured | `of` / `wrt` selectors on `linearize`; diagram wires; labels and units copied to the model; the off-equilibrium warning; the named refusals (`require_measured_output`, `require_continuous_model`…); the JAX-tracing fallback for `wrt="params"`; linearizing a step system in z; `linearize_matrices`; the `discretize` module | tutorial `advanced/01` (linearizes a sampled loop) and `advanced/05` (`method=` through `plot_bode`); `examples/triage` (wires); tests of the warnings | ++ ++ + + |
| Middle | ≈ 230 *est.* | wires, `linearize_matrices` | `examples/triage` | + + + + |
| Light trim | ≈ 400 *est.* | `linearize_matrices` as a public name. The 11-line `discretize` module goes (the core facade builds `SampledSystem` itself). The two selector parsers (`as_selector`, `siso_selector`) become one. The channel labels move to graphics. | none | + + + 0 |

Layering found: `design_model` and the selector machinery are two routes to the same command-port slice. The off-equilibrium warning is a real teaching guard ("linearize where the plant rests"), so the middle point keeps it.

### 4.2 The one-channel tools (today 1,041: `frequency` 563, `linear` 308, `time_response` 170)

*What it is for:* GRO501's closed-loop analysis and design-to-spec rows (ROADMAP §4.2): root locus, Bode, margins, step specs, which must agree with the hand calculation.

| Point | Lines | What is lost | What breaks | S R M V |
| --- | --- | --- | --- | --- |
| Hard cut (prototype) | ≈ 225 measured + ≈ 100 *est.* to emit figure descriptions through graphics | the z-domain (`period` threaded through about ten functions); `minimal=` and its warning (cancellation stays, always on); the adaptive root-locus gain range and its refinement (the prototype sweeps 10⁻³ to 10³); widening the grid until it brackets 0 dB (`bracket_unit_gain`); hover texts with ζ and ωₙ; `radius`, `title`, `figsize`, `ax` passthrough; `step_info`'s peak and settled test | tutorial `advanced/01` (z); teaching `frequency_response` and `sensitivity_functions` (`title=`, `renderer=`); tutorial `core/09` (`ax=`) | ++ ++ + ++ |
| Middle | ≈ 650 *est.* | the hover texts; `nyquist` as a separate verb (it is `frequency_response` on 500 points) | none of the requirements or tutorials | + + + + |
| Light trim | ≈ 800 *est.* | nothing a user writes | none | + 0 + + |

Layering found: an arrays layer (`linear.py`) under a systems layer (`frequency.py`) that repeats each verb's 9-keyword signature 13 times. The 5 `System` plot shortcuts in core repeat it again (≈ 40 lines each). `nyquist` is a 28-line rename of `frequency_response`. `plot_bode` recomputes the margin grid. `caller_stacklevel` exists twice (here and in `core.options`). The z branch goes against CONSTITUTION §5.3 ("do not complicate … for discrete convenience"). ROADMAP §4.2 says GRO501 has "no z-domain analysis family", while §3 lists the z-domain as a feature.

### 4.3 Structural (today 85)

*For:* GRO501's state-space rows (controllability at every nominal speed).
- **Hard cut:** 18 measured. Loses the array twins as public names, which the GRO501 by-hand step mirrors as `lqr_gain` mirrors `lqr`.
- **Middle = light trim:** ≈ 65. One rank rule; today counts singular values in four places.

### 4.4 Region of attraction (today 230)

*For:* the nonlinear check of a linear design (`pendulum_classical_control`, two tutorials).
- **Hard cut:** 61 measured (one pass, rays from the centre). The level differs by 1.2 % from today's.
- **Middle:** ≈ 140 *est.* Today's multi-pass uniform sampling, the JAX batch and the Hurwitz refusal are kept. Dropped: `method="simulation"`, `basin=`, the dict of several regions (no user; ≈ 60 lines with `rollout_of` and `time_scales_of`).
- **Light trim:** ≈ 210 *est.*

Note the plot is 118 lines, half the module.

### 4.5 Modal (today 83)

*For:* `animate_modal` (three hard scripts).
- **Hard cut:** ≈ 25. The verb returns a `Trajectory` (CONSTITUTION §4.6), and `sys.animate` draws it.
- **Middle:** the same.
- **Light trim:** keeps `poles` and `modal_analysis` (no user).

### 4.6 Sensitivity functions (today 139)

*For:* ROADMAP §4.2 "loop-shaping specs", marked green, served by the teaching notebook `sensitivity_functions`, which is not on a course list.
- **Hard cut:** drop. This breaks that notebook and the §4.2 row.
- **Middle = light trim:** ≈ 50 *est.* One `loop(plant, controller, filter)` returns `L`; `S`, `T`, `PS`, `CS` are one line each. Today repeats the 22-line computation four times.

### 4.7 Design verbs and Riccati (today 276: `design` 225, `riccati` 51)

*For:* GRO501 LQR and placement, GRO860's LQR family as planners beside value iteration and RL.
- **Hard cut:** 84 measured. Loses:
  - Ackermann for one input (today's textbook formula; identical numbers);
  - the teaching refusals (uncontrollable pair, repeated poles, conditioning);
  - `lqr_gain_schedule` as a public name (imported in `cartpole_lqr` but never called; `LQRPlanner` uses it, which is another area);
  - `after=`;
  - the linearization knobs on each verb.
- **Middle:** ≈ 160 *est.* Ackermann, the refusals and `after=` kept, because the course prose teaches it.
- **Light trim:** ≈ 230 *est.* `lqr_gain_schedule` keeps its own one-transition sweep only if the 1,001-step `expm` cost matters. Measured: the prototype's per-interval sweep runs the GRO860 script in 4.0 s against today's 2.9 s, one run each.

### 4.8 State-feedback blocks (today 198)

*For:* the block `lqr` and `place` return, and the gain along a plan.
- **Hard cut:** 56 measured (`StateFeedback`, one `TrajectoryFeedback`). Loses `StateFeedback`'s reference port `r`, `OutputReference`, `K_after`, the printed gain, and the shape checks. Breaks the teaching notebook `state_space_design` (`OutputReference`), ROADMAP §4.2 "reference scaling", and tutorial `advanced/04` only if it wires `r`.
- **Middle:** ≈ 110 *est.* With `r` and `OutputReference`.
- **Light trim:** ≈ 150 *est.* `TimeVaryingFeedback` merged into `TrajectoryFeedback`.

### 4.9 PID family (today 248)

*For:* GRO501 compensators (the poles and zeros of the hand calculation), the PI speed loop of `racecar_kinematic_mppi`, gradient tuning.
- **Hard cut:** ≈ 150 measured. Four classes, each its own `f` and `h`. Today has one class with `has_integrator` / `has_filter` flags that branch six times in each of `f` and `ctl`. Loses:
  - derivative on the measurement in the `r, y` form (no derivative kick; a textbook point, unused by the requirements);
  - `e_int_min` / `e_int_max`, `y_filt0` (no user);
  - `solver_info` (the simulator's smallest-time-constant hint from `τ`);
  - the state labels.
- **Middle:** ≈ 175 *est.* Derivative on the measurement, labels and `solver_info` restored.
- **Light trim:** today's lines, flags removed.

The middle point scores ++ on readability: each law reads as its equation.

### 4.10 Robot and model-based laws (today 610: `impedance` 153, `robotic` 296, `modelbased` 161)

*For:* `TaskImpedance` is hard (`robot_arm_impedance`, `game_ur5_setpoint`). The rest is GMC714's surface (ROADMAP §4.3, names frozen for the term) and tutorials `basics/01` and `basics/02` (`Impedance`).
- **Hard cut:** ≈ 120 *est.* (`TaskImpedance` with gravity feedforward). Breaks two tutorials, the GMC714 promise, and the teaching `robotic` scripts. **Not recommended.**
- **Middle:** ≈ 400 *est.*
  - `JointImpedance` becomes `Impedance` with gravity from a plant;
  - `IntegralImpedance` goes (two teaching scripts);
  - `TaskImpedance`'s target-ball radius option goes.
- **Light trim:** ≈ 560 *est.*

### 4.11 Path tracking (today 311)

*For:* teaching `driving/` (4 scripts) and workbench's `dynamic_supervisor` prototype. No hard requirement or tutorial uses it.
- **Hard cut:** drop.
- **Middle:** keep. Research uses it, and driving is a topic the teaching repository is growing into.
- **Light trim:** keep.

### 4.12 Neural and stochastic policies (today 182 + 136)

*For:* `NeuralPolicy` is the RL planner's actor (hard, through `drone_learns_to_fly` and the course `drone_ppo`). `GaussianPolicy` is the "seeded stochastic policy" pillar of v0.3 (ROADMAP §1), but no library code calls it: the RL planner has its own `GaussianHead` and `SquashedGaussianHead` with the same law.
- **Hard cut:** `NeuralPolicy` ≈ 80 *est.* `squash`, the set-point and target balls, `name`, `angle_features` and the stochastic module are gone.
- **Middle:** + `features=` (tutorials, teaching RL scripts). One Gaussian policy, owned where the RL planner reads it.
- **Light trim:** both kept, the duplication left to the planners reviewer.

## 5. Decisions for the maintainer, one at a time, with my pick

1. **The analysis verbs' signature: linearize first.** Today `plot_bode(sys, x_bar, u_bar, t, params, *, of, wrt, w, n_samples, margins, method, eps, title, figsize, renderer, show, ax)`; proposed `plot_bode(sys, x_bar, u_bar, *, of, wrt, w, margins, title, renderer, show, ax)`, and the same on every verb and `System` shortcut. Cost: tutorial `advanced/05` writes `plot_bode(linearize(loop, method="jax"), of=…, wrt=…)`. **Pick: yes.** It removes about 100 lines in the area and 60 in the core facades (*est.*), and gives S73 its one entry.
2. **The z-domain in the analysis family.** Only tutorial `advanced/01` uses it. ROADMAP §4.2 and §3 disagree on it. **Pick: keep it (middle), carried once:** the channel returns its frequency variable, instead of `period` being threaded through ten functions. The step algebra `%` is a v0.3 pillar, and "where are my sampled loop's poles" is the natural next question.
3. **Where `A(t)` is held in the Riccati sweep along a plan.** Today's rule is each interval's first sample; the alternative is the mean of its two ends. Measured on the course's 41-sample swing-up plan, K(0)'s second entry is off by 1.17 against 0.22 (converged −1.04). Both rules use the same exact step, and the notebook's text stays true. Cost: the gains printed in `cartpole_lqr` and `cartpole_swingup_trajopt` change. The tracking loop's final state moved by 6e-4 between the two schemes. **Pick: the mean of the ends.**
4. **`minimal=` on `pzmap` / `root_locus` / `transfer_function`.** Cancellation by default is a ROADMAP §4.2 gate; no requirement turns it off. **Pick: drop the keyword, keep the one-time warning.** The warning names the hidden mode, and that is pedagogy.
5. **One `TrajectoryFeedback`** (the time-varying regulator as its case), with `after=` kept on `lqr_finite_horizon` because the course text teaches it. **Pick: yes**, which removes the name `TimeVaryingFeedback`.
6. **`JointImpedance` into `Impedance`** (gravity from a plant). The names are frozen for GMC714's term. **Pick: merge after the term**, with `JointImpedance` kept as the same class until then.
7. **One Gaussian policy.** `control/stochastic.py` (136 lines, tests only) and the RL planner's heads implement the same law twice. **Pick: one implementation, in the form the RL planner reads**, decided together with the planners reviewer.
8. **`NeuralPolicy`'s unused options** (`squash`, `show_setpoint`, `setpoint_plant`, `setpoint_radius`, `task_target`, `task_target_radius`, `name`; ≈ 50 lines). **Pick: drop.**
9. **The region of attraction's simulation method, `basin=`, several regions on one plot.** No user. They show "how much a quadratic V gives up", a teaching idea that no notebook uses yet. **Pick: drop.** A notebook that wants it simulates the starts itself.
10. **The sensitivity functions.** **Pick: keep the four names on one loop computation** (≈ 50 lines instead of 139).
11. **The path-tracking laws.** **Pick: keep, outside the hard cut**, because workbench and the driving topic use them.
12. **The PID family's shape.** Four classes, each its own equations, against one flagged class. **Pick: four classes**, plus derivative on the measurement in the `r, y` form, the state labels and `solver_info`.
13. **Analysis figures and labels move to graphics** (`linearization.py` imports `graphical.control.style` today; ≈ 370 lines of figure description live in the area). **Pick: yes, with the graphics reviewer.** The math modules then import no graphics.
14. **`place`:** Ackermann's formula for one input and the robust solver for several (today), or the solver always (prototype). The numbers are identical. **Pick: keep today's**, because the formula is the textbook's.
15. **Public names with no user:** `linearize_matrices`, `modal_analysis`, the `poles` verb. **Pick: drop all three from the facade.** Keep `controllability_matrix` and `observability_matrix` as the array twins.

## 6. What I could not verify

- **The prototype's plots call matplotlib directly**, not the graphics contract (`FigureSpec`, `draw`). The ≈ 100-line cost of emitting figure descriptions is an estimate.
- **Not prototyped:** `TaskImpedance`, `NeuralPolicy`, the z-domain, the sensitivity functions, `OutputReference`. Their middle and hard-cut lines are estimates from today's per-function counts.
- **Not run on the prototype:** the test suite; `robot_arm_impedance`, `game_ur5_setpoint`, `drone_learns_to_fly` and `cartpole_swingup_trajopt` as whole scripts (its tracking law was run).
- **The prototype's fixed root-locus sweep and its margin grid** (two decades past the poles) matched today on every requirement, but are not proven on loops with very large gains or integrator crossovers far below the poles; today's adaptive range exists for those.
- **The usage counts are word matches.** "place", "poles" and "margins" are common English words; I checked each judgement that rests on a count against the call sites.
- **The timings are single runs, today first;** they show no slowdown, not a speed-up.
- **I read this area's code and no other agent's folder;** the cross-area findings (the RL Gaussian heads, the core facades' repeated signatures, figure placement) are for those reviewers to confirm.
