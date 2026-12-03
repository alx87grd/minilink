<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Control and analysis, round 2: why each piece exists

**What this is:** round 2 of the clean-room review for the control and analysis area. It covers cleanroom/SYNTHESIS.md §5.4, "Control and analysis", items 1 to 14. For each proposal I read where the piece came from: its commits, the plan doc of the time and the rulings. I then looked at who uses it outside the hard requirements, including the predecessor library pyro. Where a reason turned out to be real, I ran the old case against round 1's prototype.

**Files on `claude/cleanroom-run`, under `cleanroom/round2/control/`:**
- `usage2.py` / `usage2.txt` count each name by place: the examples, the course notebooks, the tutorials, the rest of teaching, workbench (its live folders and its frozen `log/`, kept apart), jaxnet, the tests, the benchmarks and pyro. Keyword uses are found by parsing the code, so calls split over several lines are counted.
- Four test scripts, each with its `.txt` output:
  - `test_minimal_jaxnet.py`
  - `test_place_repeated.py`
  - `test_one_trajectory_feedback.py`
  - `test_drone_analysis.py`
- `JOURNAL.md`.

**What I did not touch:** I wrote no library code and no library math. The scripts only call today's minilink and round 1's prototype. Every run was headless, with `PYTHONPATH` set to the worktree.

## 1. Summary

**14 proposals: 5 confirmed, 6 amended, 3 rejected.**

- **Confirmed:**
  - 1, linearize first, then analyse;
  - 8, drop the region of attraction's simulation method, `basin=` and several regions;
  - 9, the sensitivity functions on one loop computation;
  - 10, keep the path-tracking laws;
  - 12, keep Ackermann's formula (kept for a different reason than round 1 gave).
- **Amended:**
  - 2, the z-domain;
  - 4, one `TrajectoryFeedback`;
  - 7, `NeuralPolicy`'s options;
  - 11, the PID family;
  - 13, the public names with no user;
  - 14, `lqr_gain_schedule`.
- **Rejected:**
  - 3, drop `minimal=`;
  - 5, merge `JointImpedance` into `Impedance`;
  - 6, drop `IntegralImpedance`.

**Where round 1 missed a real reason** (one line each):

- **`minimal=`**:
  - jaxnet's two analysis notebooks pass `minimal=False` on purpose ("the map keeps every mode").
  - Today's default crashes on the 276-state rig, so the keyword is the only way that notebook runs.
- **`JointImpedance` and `Impedance`**: the maintainer's ruling of 2026-10-23 (R63) deleted exactly the merged form that round 1 proposes. The robotics notes teach the two laws in two subsections.
- **`IntegralImpedance`**:
  - It is pyro's `JointPID`, which GMC714's pendulum demo still runs on pyro.
  - Its signature was set by ruling 9.
  - ROADMAP's ledger names it as part of "one family".
  - Planned work (pyro parity, the robot PID wrappers) builds on it.
- **Ackermann's formula**:
  - It was written because the general pole-placement solver refuses a pole repeated with one input.
  - Round 1's prototype refuses GRO501's own worked exercise (critically damped, poles −10, −10).
- **The `poles` verb**: the maintainer wrote `poles(closed_loop, x_bar=hover)` into the drone flagship example on 2026-12-03, after round 1 ran. It is now a hard requirement.
- **`squash`**: SAC's planner sets it, so it lives or dies with SAC, not as a display option.
- **One `TrajectoryFeedback`**: the merged class must carry a gain for after the plan ends. The LQR planner always uses one, and `after="stationary"` needs it.
- **`e_int_min` / `e_int_max`**: these two keywords are in the constructor grammar that ruling R1 of 2026-10-15 set for the classical family. Dropping them is the maintainer's call.
- **The array twins `controllability_matrix` and `observability_matrix`**:
  - They come from ruling R3 of 2026-10-15, not from a pattern kept out of habit (as check-2 suggested).
  - GRO501's procedural notebooks in the staff kit compute these ranks from arrays.
- **The z-domain**: two rulings brought back a part of it, R122 (2026-10-25, for the native optimizers' convergence read as stability) and R175 (2026-10-29, with the sampled loop). The maintainer's research on closed-loop stability of learned policies on a computer (his website) is the same kind of question.

**Two defects found:**
1. **Today:** `pzmap`, `plot_pzmap` and `plot_root_locus` with the default `minimal=True` raise `LinAlgError: SVD did not converge` on jaxnet's 276-state rig. The cause is that the minimal realization (`minreal`) forms the controllability matrix up to A²⁷⁵B.
2. **The prototype:** `linearize` fails on a loop with no inputs that has a `y` port (`D shape must be (C rows, B columns)`). That is the drone example's loop. So on the prototype, the drone's linearization and its region of attraction fail. Today's code handles that loop.

**Revised lines (code lines, estimates marked *est.*):**

| Point | Round 1 | Round 2 | What moves |
| --- | --- | --- | --- |
| Hard cut | ≈ 1,150 *est.* (796 measured) | ≈ 1,200 *est.* | **added:** `poles` (+15), Ackermann (+15), `lqr_gain_schedule` as a wrapper (+5), the gain past the end (+8), the prototype's fix for loops without inputs (+3) |
| Middle | ≈ 1,900 *est.* | ≈ 2,060 *est.* | **added:** `IntegralImpedance` (+62 measured), `JointImpedance` as its own class (+≈35), `poles` (+15), `minimal=` (+≈10), the gain past the end (+8); **removed:** the root locus and step response in z (−≈30) |
| Light trim | ≈ 3,860 *est.* | ≈ 3,860 *est.* | unchanged (it already kept all of these) |

## 2. The table

| # | Proposal | Origin | Reason it was built | Users beyond the hard set | Class | Test | Revised verdict | Revised lines |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | Linearize first: the analysis verbs lose `t`, `params`, `method`, `eps` | c9372a564, 2026-09-06, "one calling pattern for the analysis family"; DESIGN §3 table row | uniformity: every tool `tool(sys, x_bar, u_bar, t, params, *, method, eps)` | `plot_bode(method="jax")` in tutorial `advanced_05`; the only other caller (triage `differentiable_mpc_nn_nested_loop`) was deleted 2026-12-03; jaxnet linearizes first, then plots; pyro was linearize-first (`linearize(sys, eps)` → `ss2tf` → `bode_plot`) | accretion (a uniform shape that copied knobs into 13 verbs) | none needed: no caller left but one tutorial line, which survives as `plot_bode(linearize(…, method="jax"))` | **confirmed** | as round 1 (≈ −100 in the area, ≈ −60 in the core facades, *est.*) |
| 2 | z-domain kept, carried once | z tier dropped 2026-10-17; partly back under R122 (2026-10-25) and R175 (2026-10-29, 52be6eb2d); root locus and step response in z added 2026-11-07 (ab3f3eb6f) | the native optimizers' "convergence is stability" (`native-optimizers.md` §4.7, its step NS-5); the sampled loop's poles (the digital PID's poles moving with Δ) | tutorial `advanced_01` (`linearize(sampled_loop)`, `plot_pzmap`, `plot_bode`); the planned native-optimizer row in TODO §4; the maintainer's research on stability with a policy computed beside the plant | real reason (two rulings, planned research) for linearize, poles, pzmap and Bode in z; accretion for the root locus and step response in z (no user anywhere) | none needed (kept) | **amended:** keep it, carried once; the root locus and step response in z may go at the middle point; `pyro-port-remaining.md` §5 still says "not planned" and is stale | −≈30 at the middle *est.* |
| 3 | Drop `minimal=` | a1ee89548, 2026-09-26 (cancellation by default, `minimal=False` to keep the raw realization) | the default cancellation is a GRO501 gate; the keyword is the way out | **jaxnet** `demos/minirig_analysis.ipynb` (`plot_pzmap(minimal=False, radius=3.0)`, `plot_root_locus(gains=…, minimal=False, radius=3.0)`) and `demos/trawl_analysis.ipynb` (two `plot_pzmap(minimal=False, radius=1.0)`), with the reason written in the text | real reason (research, and a defect the keyword works around) | `test_minimal_jaxnet.py`: on the 276-state rig, today's default raises `LinAlgError`; `minimal=False` gives 276 poles (45 within 3 rad/s) and the right-half-plane zero at 2.19 in 0.37 s; the prototype's pair cancellation keeps 147 poles (19 within 3 rad/s) | **rejected:** keep the keyword; also fix the crash (a reduction that never forms Aⁿ⁻¹B, or a fall back to the raw realization with the warning) | +≈10 at middle |
| 4 | One `TrajectoryFeedback`; `TimeVaryingFeedback` goes | `TimeVaryingStateFeedbackController` 2026-09-15 (45d148d5f, 5d773ab78, with `K_after`); `TrajectoryFeedbackController` 2026-09-15 (10f6c1206) | the finite-horizon course notebook; the gain past the end (`after="stationary"`) | the GRO860 course notebook `cartpole_lqr` (prose teaches `after=`); `LQRPlanner` builds one on every finite horizon with `K_after` set; nobody connects its `r` port | mixed: the second class is accretion; the gain past the end is real | `test_one_trajectory_feedback.py`: a `TrajectoryFeedback` on a constant reference matches to 1.6e-14 inside the horizon and exactly past it with the end gain held; with `after="stationary"` it is off by 31.3 past the horizon | **amended:** one class, which must take an optional gain for after the plan ends | +8 on the merged class |
| 5 | `JointImpedance` merged into `Impedance` (gravity from a plant) | `ModelJointImpedance` → `JointImpedance` and the factory deleted: **R63, 2026-10-23** (24bf65fed, a894cad77); the shared error rule 83207dc8d | GMC714 week 4 teaches the joint and task laws side by side; R63 ruled two plain classes | teaching `robotic/joint_impedance_{two_link,ur5}.py`; the robotics notes ("Commande en impédance aux joints" and "… de l'effecteur", gravity compensation ĝ as a term added to the law); pyro `JointPD` / `EndEffectorPD` | real reason (a recorded ruling; the course and the notes teach two laws) | none needed: the ruling decides | **rejected:** keep both classes; their shared error rule is the simpler part, and it already exists | +≈35 at middle |
| 6 | Drop `IntegralImpedance` (middle) | `PIDController` (2026-06-13/06-30, renamed `ImpedanceIntegralController`, then `IntegralImpedance`); the classical family rulings of 2026-10-15; ruling 9 (2026-11-10) | the rate-measured PID: "what is measured decides the derivative" | teaching `auto_tuning/pid_autotuning_{origram,animation}.py`; pyro's `JointPID`, used by GMC714's `demo_simple_pendulum_multiple_controller_options.py` (P, PD, PID on a measured `[q; q̇]`); the planned robot PID wrappers (C2, v0.5); ROADMAP's ledger "one family" | real reason (ruling, course, pyro capability, planned work) | none needed | **rejected:** keep | +62 at middle (measured) |
| 7 | Drop `NeuralPolicy`'s display options (≈ 50 lines) | `show_setpoint`, `setpoint_plant`, `task_target` for the UR5 RL-to-Bode showcase (809db6359, 2026-09-11); `squash` with the RL planner (41124ece8, 2026-09-10) | the showcase, which the maintainer removed on 2026-11-12 ("a test that tools connect, not a demonstration", 4e3fd841b) | none for the display options; `squash="tanh"` is set by the RL planner's SAC branch (`planner.py:480`; `test_rl_planner.py:486`) | display options: accretion; `squash`: tied to SAC | none needed | **amended:** drop the set-point and target display options; `squash` stays or goes with SAC (the planners' decision) | as round 1, minus ≈ 6 if SAC stays |
| 8 | Drop the region of attraction's `method="simulation"`, `basin=` and several regions | written by the maintainer on 2026-11-15 (2349ad0ed, 45e262c4d "80/20"); their demo folded away by the maintainer on 2026-11-25 (4491397a3) | "how much a quadratic V gives up" (`lyapunov-certificates.md` §5) | none: the flagships call `region_of_attraction(loop, x)` and the plain plot; TODO's NumPy basin row and its KNOWN_ISSUES entry exist only to make `basin=` usable | accretion (its one demo is gone, by the maintainer's own hand) | none needed | **confirmed:** the TODO row "The basin plot on NumPy" and its KNOWN_ISSUES entry leave with it | as round 1 |
| 9 | Sensitivity functions: four names on one loop computation | 62a59db46, 2026-10-10; ruling of 2026-10-15 ("keeps the loop's pieces") | GRO501 loop-shaping specs (ROADMAP §4.2) | teaching `control/sensitivity_functions.ipynb`; TODO's traceable-analysis row plans peak sensitivities `M_s`, `M_t` on these verbs | real reason for the names; the four copies are accretion | none needed | **confirmed** | as round 1 (≈ 50 instead of 139) |
| 10 | Keep the path-tracking laws outside the hard cut | f0d43525a, 2026-09-20 (racecar), 118f94b6c and 6672b3d0c, 2026-11-06; ruling 10, 2026-11-10 (the laws take the plant) | teaching `driving/`, workbench's `dynamic_supervisor` | the robotics notes' vehicle control chapter: *Poursuite*, *Stanley*, *Ligne de vue*, the three laws minilink has; v0.5 "laws on a `Track`"; GMC714 week 1 (lateral control of a bicycle, a pyro script in workbench) | real reason | none needed | **confirmed** | as round 1 |
| 11 | Four PID classes (+ derivative on the measurement, labels, `solver_info`) | pyro's one `PIDController` with optional `KI` / `KD`; minilink's split 2026-09-07/08 (0c5e4aaf1, 81c0ad423); **rulings R1 and R6 of 2026-10-15** | R1: one law per block, exactly the states its terms need, no mode keyword; R6: the shared pieces are pure functions and no member inherits them from another | the flags `has_integrator` / `has_filter` on `PI(PID)` and `PD(PID)` go against R6's letter | accretion (the flags); real reason (the four laws) | none needed | **amended:** four classes, as round 1, now backed by R1 and R6; dropping `e_int_min` / `e_int_max` goes to the maintainer with R1 cited (no caller anywhere) | as round 1 |
| 12 | Keep Ackermann's formula for one input | 5dd1baed2, 2026-09-26: "scipy's place_poles refuses a pole repeated more than rank B times, so every repeat with one input" | **a defect fix:** repeated poles with one input | GRO501 notes, procedural 6 (Dorf P11.11, ζ = 1, (λ + 10)², K = [30, 96]); teaching `state_space_design` (text: Ackermann); the GRO501 quiz ("ce que généralise la formule d'Ackermann") | real reason (a defect, and the course's own exercise) | `test_place_repeated.py`: today K = [30, 96] with poles at −10, −10; the prototype raises `ValueError: … repeated more than rank(B) times`; the same on the double integrator at (−2, −2); distinct poles give identical numbers | **confirmed** on a different reason; the hard cut must keep it too (round 1's hard cut dropped it) | +15 at the hard cut |
| 13 | Drop `linearize_matrices`, `modal_analysis`, the `poles` verb | `linearize_matrices` c9372a564 (2026-09-06); `modal_analysis` from pyro's `compute_eigen_modes`; `poles` 70af8af6f (2026-11-10: the examples wrote `eigvals(lin.A())` 22 times) | the `poles` verb replaced a repeated idiom; `modal_analysis` was pyro's modal analysis | **`poles` is in the flagship `drone_learns_to_fly_with_PPO.py` since fb463e126 (2026-12-03)**; `modal_analysis`: its demo was deleted by the maintainer 2026-11-25, and `animate_modal` carries pyro's capability; `linearize_matrices`: tests only | `poles`: real reason (now a hard requirement); the other two: accretion | `test_drone_analysis.py`: today's `poles` gives the six poles; the prototype has no `poles`, and its `linearize` fails on that loop (no inputs, a `y` port); the eigenvalues of its Jacobian match today's exactly | **amended:** keep `poles`; drop `modal_analysis` and `linearize_matrices`; the matrix twins stay under ruling R3 | +15 |
| 14 | `lqr_gain_schedule`: the hard cut drops the public name | 45d148d5f and 5d773ab78, 2026-09-15 | the course notebook's cell comparing the hand Euler sweep with the exact one (removed 2026-09-17, d2d8b292e; the import stayed) | GRO860 `cartpole_lqr` imports it in its first code cell; `LQRPlanner` calls it; the 2026-10-15 decision on the arrays tier (`lqr_gain` beside `lqr`); dp-notes sends students to read the LQR source | real reason | none needed (an import break is certain) | **amended:** keep it importable at every point, as the constant-dynamics case of the one sweep (one transition for the whole sweep, the measured speed reason) | +5 at the hard cut |

## 3. Each proposal

### 3.1 Linearize first, then analyse: confirmed

- **History:** the knobs came with one commit, c9372a564 (2026-09-06), "one calling pattern for the analysis family". It put `(sys, x_bar, u_bar, t, params, *, method, eps)` on every verb and every `System` shortcut. Two tests then pin it: `TestFamilyPattern` and `test_system_shortcuts.py`'s "each signature matches its band function". The reason was uniformity, not a case.
- **Users:**
  - **Before round 1:** the only callers passing a linearization knob to an analysis verb were tutorial `advanced_05` (`plot_bode(…, method="jax")`) and the triage script `differentiable_mpc_nn_nested_loop.py`.
  - **Since:** the maintainer deleted the triage script on 2026-12-03.
  - **jaxnet** (the research user) already linearizes first: `rig.linearize(x_bar, of=…, wrt=…, method="jax")`, then `P.plot_bode(…)` on the linear model.
- **pyro:** the same order, `ss = linearize(sys, epsilon)`, `tf = ss2tf(ss, u, y)`, `tf.bode_plot()`.
- **Constraints the new shape must keep:**
  - The maintainer's website presents "every analysis verb works identically on closed loops: `loop.linearize()`, `loop.bode()`, …". The shortcuts on `System` stay, so that holds.
  - TODO's traceable-analysis row (`jax.grad` of the margins with respect to `params`) gets one entry, `linearize(sys, params=p)`.
- **Verdict:** confirmed. DESIGN's "one calling pattern" row changes with it.

### 3.2 The z-domain: amended

- **History:**
  - The ruling of 2026-10-17 dropped the z tier ("not planned for any release").
  - R122 (2026-10-25, d86a53b28) brought back "the linearization of a step system at a fixed point and its eigenvalues against the unit circle, and nothing more". The reason was the native optimizers' plan: the solve as a step system, convergence read as stability, `|eig(I − ηH)| < 1`.
  - R175 (2026-10-29, 52be6eb2d) widened it with the loop grammar: `pzmap` in z, the discrete Bode, and as its demo "the digital PID's poles moving with Δ".
  - A TODO row then added the root locus and the step response in z (ab3f3eb6f, 2026-11-07).
- **Users:**
  - tutorial `advanced_01`: `linearize(sampled_loop)` and the eigenvalue radius, `plot_pzmap(model)`, `loop_20hz.plot_bode`;
  - TODO §4's native-solver row;
  - the maintainer's research page on closed-loop stability with a policy running on a computer beside the plant.
  - Nobody, anywhere (minilink, teaching, workbench, jaxnet, the notes), calls the root locus or the step response of a discrete model.
- **Verdict:** keep, carried once (the channel returns its frequency variable), as round 1 picked. Its reasons are the two rulings and the planned research, not "the natural next question". The root locus and step response in z are the one part with no user and no ruling (R122 even said "nothing more"); they may go at the middle point, about −30 lines *est.* Check-2's remark stands: the citation of CONSTITUTION §5.3 should be dropped.
- **Stale document:** `pyro-port-remaining.md` §5 still says "the z tier … is not planned, ruled 2026-10-17".

### 3.3 `minimal=`: rejected

- **History:** a1ee89548 (2026-09-26). Cancellation is the default, warned once; `minimal=False` keeps the raw realization.
- **Users missed by round 1 and both checks** (they did not search jaxnet):
  - `jaxnet/demos/minirig_analysis.ipynb`, with its text: "The rig has 276 poles, most with a zero on top (modes of the net the wings do not excite), so the map keeps every mode". It calls `P_cod.plot_pzmap(minimal=False, radius=3.0)` and `P_cod.plot_root_locus(gains=…, minimal=False, radius=3.0)`.
  - `jaxnet/demos/trawl_analysis.ipynb` (1,236 poles): `plot_pzmap(minimal=False, radius=1.0)`, twice.
- **Test:** `test_minimal_jaxnet.py` runs the notebook's code cells with a 0.5 s trim, as jaxnet's own test does, then reads the cod-end channel:
  - `minimal=False`: 276 poles (45 within 3 rad/s), 267 zeros, the right-half-plane zero at 2.19, 0.37 s;
  - `minimal=True` (today's default, the only mode round 1 keeps): `LinAlgError: SVD did not converge`;
  - round 1's prototype (pairs cancelled by distance): 147 poles, 19 within 3 rad/s. Half the modes the notebook means to show are gone.
- **Verdict:** keep the keyword. Separately, the default has a defect worth its own row: the minimal realization forms the full controllability matrix, so it fails on large models. A reduction that never forms `Aⁿ⁻¹B` (the staircase form), or a fall back to the raw realization with the existing warning, would fix it. That decision is for the maintainer.

### 3.4 One `TrajectoryFeedback`: amended

- **History:** both classes date from 2026-09-15.
  - The finite-horizon one carried `K_after` from its second commit, so that "past its end, keeps `K[-1]` or applies `K_after`; `after="hold" | "stationary"`" (5d773ab78).
  - pyro's `TrajectoryLQRController` held the end point's stationary solution as the terminal `S`; its Riccati sweep was a placeholder ("ToDo @Alex : fix differential riccati integration"). minilink's exact Hamiltonian sweep is that fix.
- **Users:**
  - the GRO860 `cartpole_lqr` notebook (`lqr_finite_horizon`, `after=` in its prose; its `simulate` helper wires `controller @ plant`, so `r` is never connected);
  - `LQRPlanner`, which builds a `TimeVaryingFeedback` on every finite horizon with `K_after = stationary_gain(…)` (`planning/dynamic_programming/lqr.py`).
- **Test:** `test_one_trajectory_feedback.py` uses the course design (the cart-pole upright, Q = diag(10, 10, 1, 1), R = 1, S_f = 0, 4 s). A `TrajectoryFeedback` on a constant reference with the same gains gives:
  - `after="hold"`: within 1.6e-14 inside the horizon, 0 past it;
  - `after="stationary"`: 31.3 apart past it.
- **Verdict:** one class, as round 1 proposed, but it must take an optional gain for after the plan ends. Without it, the LQR planner's stationary tail and the course's `after="stationary"` cannot be expressed. About 8 lines on the merged class *est.*

### 3.5 `JointImpedance` into `Impedance`: rejected

- **History:** the maintainer already ruled on this exact shape. R63 (2026-10-23, 24bf65fed, a894cad77): "Joint and task impedance are two plain classes. `ModelJointImpedance` is renamed `JointImpedance` (the class: the law on a mechanical plant, optional `gravity_comp`), and the `JointImpedance(...)` factory that returned either it or a generic `ImpedanceController` is deleted; the generic spring-damper is `Impedance(dof=…)`." Round 1's merge ("`Impedance` with gravity from a plant") would put back the switch R63 removed.
- **The course and the notes:**
  - GMC714 week 4 lists `Impedance`, `TaskImpedance` and `JointImpedance` (ROADMAP §4.3; the names are frozen for the term).
  - The robotics notes teach "Commande en impédance aux joints" and "Commande en impédance de l'effecteur" as two subsections. Gravity compensation is a term ĝ added to the law, which today's `ctl_with_gravity` writes as such.
  - pyro had `JointPD(dof)` and `EndEffectorPD(robot)`.
- **The simpler part already exists:** one error rule for both laws (83207dc8d).
- **Verdict:** rejected. Check-2's point (merging two things a student learns as two) is the reason, and R63 records it.

### 3.6 `IntegralImpedance`: rejected (keep)

- **History:** it began as minilink's `PIDController` (2026-06-13), was renamed `ImpedanceIntegralController` (892e1009c, 2026-06-30), then `IntegralImpedance` (9257fd148).
  - The classical-family rulings of 2026-10-15 made it the rate-measured member of the family. R2: "a block that measures `[q; dq]` reads the rate and carries no filter state".
  - Ruling 9 (2026-11-10) gave it the PID family's signature.
  - ROADMAP §3's Control ledger: "`P` / `PI` / `PD` / `PID` and the rate-measured `Impedance` / `IntegralImpedance` as one family".
- **Users:**
  - teaching `auto_tuning/pid_autotuning_origram.py` and `pid_autotuning_animation.py` (gradient tuning of `Kp`, `Ki`, `Kd` on a pendulum);
  - pyro's `robotcontrollers.JointPID`, the same law, which GMC714's `demo_simple_pendulum_multiple_controller_options.py` uses for its P, PD and PID cases;
  - the planned robot PID wrappers (C2, v0.5, pyro parity), which build on it.
- **Verdict:** keep. 62 code lines (measured).

### 3.7 `NeuralPolicy`'s options: amended

- **History:** `show_setpoint`, `setpoint_plant` and `task_target` arrived with the UR5 "RL to Bode" showcase (809db6359, 2026-09-11). The maintainer removed that script on 2026-11-12 (4e3fd841b: "a test that tools connect, not a demonstration"). No call passes them anywhere, jaxnet and workbench included; workbench's log passes only `features=`.
- **`squash` is different:** the RL planner's SAC branch sets `ctl.squash = "tanh"` (`learning/reinforcement_learning/planner.py:480`), and a test asserts it (`test_rl_planner.py:486`).
- **Verdict:** drop the display options as round 1 proposed. `squash` follows SAC's fate, which is the planners' decision.

### 3.8 The region of attraction's simulation method, `basin=`, several regions: confirmed

- **History:**
  - The maintainer wrote these himself on 2026-11-15 ("lyapunov update", 2349ad0ed, after his "80/20" cut of the module, 45e262c4d).
  - His demo compared `{"Lyapunov": region, "simulation": simulated}` with `basin=True`: the plan doc's lesson, "the honest price of a quadratic V, and a good lecture slide".
  - On 2026-11-25 he folded that demo into the classical examples and dropped exactly these calls (4491397a3).
- **Users:** no call passes them anywhere. The drone flagship and `pendulum_classical_control` use the plain `region_of_attraction(loop, x)` and its plot. pyro had no region of attraction.
- **Verdict:** confirmed, on the strongest evidence available: the maintainer's own 80/20 pass removed their only use. Two items leave with them:
  - the TODO row "The basin plot on NumPy";
  - its KNOWN_ISSUES entry (40,401 simulations, about ten minutes).

### 3.9 The sensitivity functions: confirmed

- **History:** 62a59db46 (2026-10-10). The ruling of 2026-10-15 kept the loop's pieces as arguments.
- **Users:** teaching `control/sensitivity_functions.ipynb`; ROADMAP §4.2 (green); TODO's traceable-analysis row, which plans the peaks `M_s = max |S|` and `M_t = max |T|` on these verbs. jaxnet's "sensitivity" hits are `jax.grad` sensitivities, not these verbs.
- **Verdict:** confirmed. One computation, four names.

### 3.10 The path-tracking laws: confirmed

- **Reasons beyond round 1's:**
  - The robotics notes' vehicle control chapter (`notes-robotique-udes/src/vehicle/vehicle_control.tex`) is, section by section, *Poursuite*, *Stanley* and *Ligne de vue*, then cascades and LQR. These are minilink's `PurePursuit`, `Stanley` and `LineOfSight`.
  - Ruling 10 (2026-11-10) and the v0.5 "laws on a `Track`" plan them further.
  - GMC714 week 1 is a lateral law on a bicycle model (pyro scripts in workbench `courses/gmc714/`).
- **Verdict:** keep, at every point but the bare hard cut.

### 3.11 The PID family: amended

- **History:**
  - pyro had one `PIDController(KP, KI=None, KD=None, tau, sat)`: the one-class-with-options shape.
  - minilink split it into `PID`, `PI` and `PD` on 2026-09-07/08 (0c5e4aaf1, 81c0ad423).
  - The rulings of 2026-10-15:
    - R1: "one law per block … carry exactly the states their terms need … no mode keyword switches a law";
    - R6: "the shared pieces are pure functions … no member inherits them from another".
  - Today's `PI(PID)` and `PD(PID)` switch `has_integrator` / `has_filter` branches inside one `f` and `ctl`. That goes against R6's letter.
- **Verdict:** four classes, each with its own equations, as round 1 picked; R1 and R6 are the reasons to cite. One amendment: R1's constructor grammar names `e_int_min` / `e_int_max` ("where there is an integrator"). They have no caller anywhere (searched by parsing calls), and R5 makes the clamp on the command limits the anti-windup, so a second end stop is accretion. Their drop still contradicts a ruled grammar, so it is the maintainer's call, with R1 cited. `y_filt0` (2026-06-13, no caller) goes as round 1 says.

### 3.12 Ackermann's formula: confirmed, on the real reason

- **History:** 5dd1baed2 (2026-09-26): "With one input, Ackermann's formula … gives the unique gain, repeated poles included (scipy's place_poles refuses a pole repeated more than rank B times, so every repeat with one input)." Round 1 kept the formula "because it is the textbook's", and check-2 noted that GRO501 teaches the solver. Both missed the defect the formula fixes.
- **Test:** `test_place_repeated.py`.
  - GRO501's own worked exercise (the notes, procedural 6, Dorf P11.11): ζ = 1 gives the double pole −10, −10.
    - Today: K = [30, 96], the notes' answer.
    - Round 1's prototype: `ValueError: at least one of the requested pole is repeated more than rank(B) times`.
  - The double integrator at (−2, −2): the same refusal.
  - Distinct poles: identical numbers.
- **Course use:** a critically damped design is a common GRO501 spec. The course quiz says the canonical-form method is "ce que généralise la formule d'Ackermann", and teaching `state_space_design` names Ackermann in its text.
- **Verdict:** keep, at every point: round 1's hard cut must not drop it (+≈15).
- **Outside minilink:** teaching `numpy_state_space` says "`scipy.signal.place_poles` implémente l'algorithme d'Ackermann", which is wrong. That is the maintainer's teaching text to fix, not a library row.

### 3.13 Public names with no user: amended

- **`poles`:**
  - Added 70af8af6f (2026-11-10), because the examples wrote `np.linalg.eigvals(lin.A())` 22 times.
  - The maintainer's "demo clean-up part 2" (fb463e126, 2026-12-03, after round 1's prototype ran) wrote into the flagship `drone_learns_to_fly_with_PPO.py`:
    - `print(poles(closed_loop, x_bar=hover))`;
    - `jacobian(closed_loop, of="controller:u", wrt="x", x_bar=hover)`, a diagram wire;
    - `plot_bode(x_bar=hover, of=("y", 1), wrt=("d", 0))` on `closed_loop(…, disturbance=True)`;
    - `region_of_attraction` on the neural loop.
  - `test_drone_analysis.py` (4,096 training steps; both sides read the same network):
    - the prototype reads the wire Jacobian exactly, and its Bode from the disturbance port matches to 0 dB;
    - it has no `poles`;
    - its `linearize` raises `D shape must be (C rows, B columns)` on that loop (no inputs, a `y` port), so its region of attraction fails too.
  - Keep `poles` at every point, and fix the prototype's `linearize`.
- **`modal_analysis`:** pyro's `compute_eigen_modes` and `animate_eigen_mode` are carried by `animate_modal` (three examples) and `poles`; `pyro-port-remaining.md` names "`poles` of `linearize(sys)` + open-loop sim" for pyro's five modes scripts. Its demo `analysis_modal.py` was deleted by the maintainer on 2026-11-25. Drop confirmed.
- **`linearize_matrices`:** tests only; the linear model carries `A()` … `D()`. Drop confirmed.
- **The array twins:** `controllability_matrix` and `observability_matrix` are ruling R3 of 2026-10-15 ("the matrices go to a named twin, as `lqr` / `lqr_gain` … the student's `np.linalg.matrix_rank` line left to them"). GRO501's staff procedurals compute these ranks from arrays (on an older signature). Check-2 read them as kept out of habit; they are a ruling.

### 3.14 `lqr_gain_schedule`: amended

- **History:** built 2026-09-15 (45d148d5f) for `cartpole_lqr`, whose cell compared the hand Euler sweep with "the exact schedule, as arrays". The cell was removed 2026-09-17 (d2d8b292e), and the import stayed.
- **Users:**
  - the GRO860 course notebook imports it in its first code cell;
  - `LQRPlanner` calls it;
  - the decision of 2026-10-15 keeps the arrays tier's twins (`lqr_gain` beside `lqr`);
  - dp-notes' LQR exercise sends students to "read the source" of the LQR (it links `minilink/control/lqr.py`, a path that no longer exists, a stale link in the notes).
- **Verdict:** keep it importable at every point, written as the constant-dynamics case of the one Riccati sweep. Constant dynamics need one transition for the whole sweep; round 1 measured 4.0 s against 2.9 s for the per-interval form on the GRO860 script, one run each.

## 4. What I could not verify

- **The full drone training** (600,000 steps) was not run. My short-trained law is unstable at hover, so today's region of attraction refuses it, as designed. The prototype's failure there comes from its `linearize`, before stability is checked.
- **The trawl notebook** (1,236 poles) was not run; only the 276-state mini rig was. Whether the default also crashes there is inferred from the same cause, not measured.
- **The line revisions are estimates,** except `IntegralImpedance` (62), `JointImpedance` (55), `poles` (15), `TimeVaryingFeedback` (44) and `linearize_matrices` (36), which are counted with check-2's `count_defs.py`.
- **GMC714's own lab notebooks** for weeks 4 and 5 are not in any repository I could read. ROADMAP says they run on pyro through Colab. I read pyro's course demos and the notes instead.
- **GRO501's staff notebooks** (`gro501-guide/staff/`) call an older API (`controllability(A, B)`, `lqr(A, B, Q, R)`, `ProportionalController`). They show what the course computes by hand, not calls that run today.
- **Usage counts are word and call matches.** Every count a verdict rests on was read at the file.

