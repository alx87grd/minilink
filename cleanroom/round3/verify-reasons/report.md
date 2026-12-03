<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Round 3, stage B2: re-verifying round 2's reasons

**What this is:** round 2 gave each proposal of the clean-room review a verdict and a reason, citing a source for each reason: a commit, a deleted plan doc, a ruling, a notebook, a jaxnet or workbench file, the class notes, or pyro. This stage re-read each cited source and asked whether it says what round 2 says. It also looked for the two opposite errors:
- a removal called "accretion" that has a real reason round 2 also missed;
- a "real reason" that is in fact a convenience a simpler design would meet.

**Files**, on `claude/cleanroom-run` under `cleanroom/round3/verify-reasons/` (last commit c21b30bc8):
- `ledger.py` writes `ledger.tsv`: 84 rows, one per verdict row of round 2's tables. Each row gives the source re-read, the finding, the outcome and the kind of error.
- `test_assignment_ruling.py` with its output `.txt`.
- `JOURNAL.md`.

**Sources:**
- minilink's history, with deleted docs read from git (`git show <commit>:<path>`);
- DESIGN, RULES, ROADMAP, TODO and KNOWN_ISSUES as they are today;
- jaxnet `dev`; workbench and teaching at `origin/dev-alex`;
- the GRO860 notes, the robotics notes, the GRO501 notes and guide;
- pyro `dev-alex`.

Every finding is marked **read** (the source was re-read), **measured** (I ran it), or **B1** (a number quoted from stage B1's ledger, not re-run).

I wrote no library mathematics, so the textbook check against `dp.py` does not apply.

## 1. In plain words

- **Round 2's reasons mostly stand.**
  - Of 84 verdict rows, 73 are confirmed as written and 11 are amended.
  - None is refuted: no verdict falls on its sources.
  - Of the 11 amendments, 9 change only the reason, not the verdict. The other two (the frozen compiled form and the parameter descriptors) turn a "drop, it is accretion" into a choice with a real reason on each side, for the maintainer.
- **Two removals have a real reason round 2 missed:**
  - **The frozen compiled form.**
    - The maintainer asked for it explicitly. The compile-once plan quotes him: "frozen parameters, or parameters as arguments … each as fast as if hard-coded".
    - It is measurably faster. Round 2's "18.8 µs both" does not reproduce: B1 measured 10.4–11.6 µs frozen against 12.1–14.0 µs for the device snapshot.
    - Dropping it is a small, real cost and a partial reversal of his ask. It is his decision, not a clean-up.
  - **The parameter descriptors.**
    - The ruling of 2026-12-01 states its own reason (commit fb00f1a6c): "Adopting the given dict would leave every holder of the replaced dict stale, a worse silence than the one it removes." Round 2 proposed reversing this ruling without quoting that reason.
    - A run on today's library shows the case. Today, `cart.params = {"spring": {"k": 2}}` keeps the law that shares the spring at k = 2. With a plain attribute that rebinds, the law silently stays at k = 1.
    - Round 2's reversal trades jaxnet's silent copy (in its `NetStep`) for this silent split.
- **Four "real reasons" are conveniences:**
  - `autowire`: three callers. The library's own LQG box uses `expose`, not `autowire`.
  - `Simulator.last_debug`: RULES 2.4 allows it but does not ask for it. One benchmark reads it.
  - `criterion=`: no caller. Its only reason is one planned row, and dropping the keyword now does not design that row out.
  - `lqr_gain_schedule`: the GRO860 course notebook imports it and never calls it.
- **Seven citations need correcting** (§3). The most consequential:
  - The robotics notes name the body-frame mass matrix `M_b` and reserve `H` for the generalized-coordinate matrix. Round 2's "H the one mass-matrix name" for `GeneralizedMechanicalSystem` contradicts the notes. Keeping `M` follows the notes and spares jaxnet a rename.
  - The Plotly-stays ruling of 2026-11-24 names the Plotly animation renderer itself. Dropping that renderer reverses the ruling; it is not a question of the ruling's scope.
  - The notes' reason for keeping `JointImpedance` apart is misapplied. The rejection stands on R63 and on the GMC714 names.
- **Four reasons are stronger than round 2 said** (§3). The biggest: the drone flagship, a hard requirement since 2026-12-03, builds `closed_loop(ctl, plant, reference=False, disturbance=True)` and plots the Bode from the disturbance. The `Sum` insertion with a `True` edge input is in the hard set, not only in a teaching notebook.

## 2. The table

Outcome: **confirmed** (the reason holds as written); **amended** (the reason needs a correction or an addition, whether or not the verdict moves). Kind:
- **A:** an accretion with a missed real reason;
- **B:** a "real reason" that is a convenience;
- **C:** a citation or fact to correct;
- **S:** a reason stronger than stated;
- **–:** nothing found against.

Every source was re-read; a row marked "measured" was also run. The full source paths and line numbers are in `ledger.tsv`.

| Verdict (round 2) | Source re-read | Finding | Outcome | Kind |
| --- | --- | --- | --- | --- |
| Core 1: one compiled class; add the boundary, drop the frozen form | `compile-once.md` at be9a23b0b; B1 | The 4–5 s retrace confirms the boundary. The frozen form is the maintainer's ask and measures faster (7 against 34 µs in the plan; 10.4–11.6 against 12.1–14.0 µs, B1). | amended | A |
| Core 1b: one rollout, `vmap` | 7de838fe4 | – | confirmed | – |
| Core 2: drop the interpreted reference | `plan.py:283`; `compiler.py`; grep for `flatten=` | Confirmed. The sampled plan already flattens every diagram. | confirmed | S |
| Core 3a: a general hand-wired sampled diagram | 52be6eb2d; jaxnet `tests/test_solvers.py:231` | Confirmed (`kind="plant"` built by hand). | confirmed | – |
| Core 3b: multi-rate | teaching `hybrid_multi_rate.py`, `mpc_dual_rate.py` | Both exist. | confirmed | – |
| Core 3c: `kind=` dropped | 52be6eb2d | – | confirmed | – |
| Core 3d: keep `substeps` | jaxnet `femnet_tow.py:33`, `getting_started`; jaxnet 7407a03 | Confirmed. | confirmed | – |
| Core 3e: an exact-hold function | dp-notes `continu.tex:527`; estimation plan; round 3 A1 | The notes' exercise is commented out. Stage A1's discrete Kalman filter needed the exact `(A_d, B_d)` and wrote it by hand. | confirmed | S |
| Core 3f: drop `NativeSampledSystem` | 537251d34; DESIGN:405 | No caller. DESIGN's slot is met by a step system holding its period. | confirmed | – |
| Core 4a: plain attributes, reverse the 2026-12-01 ruling | fb00f1a6c; `test_assignment_ruling.py` (measured) | The ruling's stated reason holds; the run shows the stale holder. The change is a trade, not accretion. | amended | A |
| Core 4b: keep the shared-part invariant | `shared-parameters.md` at fb97d1440^ | Confirmed: three defects, seven friction ports. | confirmed | – |
| Core 4c: path helpers | the same series | – | confirmed | – |
| Core 5: one `rate=` hook | R142 at 8c9013cbc; e8d9f52ce | Confirmed: one plant evaluation per step. | confirmed | – |
| Core 6: one base plus `LinearizedSystem` | 74e1bbb1c | Confirmed (6.27 rad). | confirmed | – |
| Core 7: per-kind facade sections | 40c829791; `test_diagrams.py:837-861` | The basis is a test, not a ruling; the commit's motive was MRO dispatch. | amended | C |
| Core 8a: drop `expose_state` | 752ee0358 | Confirmed. | confirmed | – |
| Core 8b: default dependencies by kind | round 2's count, not re-run | – | confirmed | – |
| Core 9i: the plant side keeps `plant` | 752ee0358; grep | No caller writes a plant box; the rule costs nothing. | confirmed | – |
| Core 9ii: keep the `Sum` insertion, `True` inputs | b92b03d4c; GRO501 guide; drone flagship lines 150–155 | Now a hard requirement (fb463e126). | confirmed | S |
| Core 9iii: first channel, visible `Demux` | 0c5e4aaf1 | Confirmed. | confirmed | – |
| Core 9iv: `Demux` | 003066831 | – | confirmed | – |
| Core 9v: `autowire`, `expose` at the middle | `control/design.py:189`; teaching | `expose` is the library's own; `autowire` is a convenience with three callers. | amended | B |
| Core 10: `GeneralizedMechanicalSystem` as a child; `H` | jaxnet `body.py`, `boat.py`; `vehiclemodeling.tex:82, 285, 296` | The reason is confirmed. The notes write `M_b` and reserve `H`: keep `M`. | amended | C |
| Core 11: four field adapters, shaping classes | c94bc76e6, 09bf4b711, aecb1a91a | Confirmed. | confirmed | – |
| Sim 1: remove the solver classes | c63ef4918; ROADMAP S27 | Diffrax is a `solver=` value, not a class. | confirmed | – |
| Sim 2: `scipy` only | round 2's test (B1 reran) | – | confirmed | – |
| Sim 3: drop `solver_warnings=` | 0e46022f2 | – | confirmed | – |
| Sim 4: keep `last_debug` | RULES.md:80-86; `benchmarks/simulation.py:513` | RULES permits it but does not require it; one benchmark reads it. | amended | B |
| Sim 5: no-state branch records | d131a8929 | – | confirmed | – |
| Sim 6: the host seam stays; R147 | 19f46f0c9; `sampled-path.md:187`; TODO:607 | Confirmed. | confirmed | – |
| Sim 7: `u(t)` at RK4's stages | 2c04d56ac | Confirmed. | confirmed | – |
| Sim 8: a constant `u` | 2c04d56ac | – | confirmed | – |
| Sim 9: drop `port=` | 7ed8a407f | A rename in a sweep; no caller. | confirmed | – |
| Sim 10: keep the headless keywords | jaxnet `tests/headless.py:108`; `trawl_game.py:123` | Confirmed. | confirmed | – |
| Sim 11: a released key returns to the nominal value | pyro `sys2game.py:121, 129` | Confirmed. | confirmed | – |
| Rules 1–3 | round 2's reads | – | confirmed | – |
| Rule 4: one Gaussian implementation | 5b1cc7265 | "The RL heads move onto it at join 1" | confirmed | – |
| Rule 5: the episode's meaning in the step model | 383d7db91, 0a79f9de7 | Confirmed. | confirmed | – |
| Rule 6: course gains; R3 twins | teaching `numpy_linear_systems.ipynb`; b9454cbde | The R3 record gives a teaching reason ("the student's `matrix_rank` line left to them"); zero callers. | amended | C |
| Trajopt 1: planner face | R148 before a7c55ad85 | Confirmed. | confirmed | – |
| Trajopt 2: multiple shooting | 422732fae (the maintainer); ROADMAP; `planif_dyn.tex:196` | Confirmed. | confirmed | – |
| Trajopt 3: one body on `xp` | DESIGN at 422732fae | – | confirmed | – |
| Trajopt 4: two failure keywords | run log at 09bf4b711; `boat_parking_ppo.py:185` | Confirmed: the maintainer's answers of 2026-10-29. | confirmed | – |
| Trajopt 5a: keep `criterion=` | TODO:674; grep | No caller; one planned row. A convenience. | amended | B |
| Trajopt 5b: drop `X0=` | fcd1da566; notes | Confirmed. | confirmed | – |
| Trajopt 6: step problem, one class | R141 | Confirmed ("a chess game"). | confirmed | – |
| Trajopt 7: `params`, `guess=` | workbench `dynamic_supervisor.ipynb:881`; pyro | Confirmed. | confirmed | – |
| Trajopt 8: optimizer methods, `callback=` | teaching (renamed files) | Confirmed. | confirmed | – |
| Trajopt 9: `as_step_system`, `live_plot` | R149; pyro | – | confirmed | – |
| Planners 1a: keep the loop engine | e5119721e; `grid_world` exercise 2 | Confirmed. The KNOWN_ISSUES entry is still missing. | confirmed | – |
| Planners 1b: matrix-free JAX engine | teaching history; B1 | Confirmed. B1: about 20 min extrapolated, not 35. | confirmed | – |
| Planners 2: keep the finite-horizon law | PP-D2, D5, D14 at 55e68480b; dp-notes; `grid_world` | Confirmed on the defect and the rulings. No course notebook calls it; `dp_exact` is written by hand there. | confirmed | C |
| Planners 3: delete `approximation.py` | the course notebook's imports | Confirmed. | confirmed | – |
| Planners 4: search plus a live callback | pyro `randomtree.py:71`; teaching; notes | Confirmed; no notes chapter names Dubins. | confirmed | – |
| Planners 5: PPO; tabular and SAC put to the maintainer | 311c762b2; 1102c4d45; dp-notes exercises | Stronger: the notes' only RL code exercise is PPO. | confirmed | S |
| Planners 6, 7 | 94188cc07, b2e7fa9e3 | – | confirmed | – |
| Control 1: linearize first | c9372a564 | Confirmed. | confirmed | – |
| Control 2: the z-domain | R122, R175, ab3f3eb6f | Confirmed. | confirmed | – |
| Control 3: keep `minimal=` | jaxnet notebooks | Confirmed. | confirmed | – |
| Control 4: one `TrajectoryFeedback` | 5d773ab78 | – | confirmed | – |
| Control 5: keep `JointImpedance` apart | R63 (rulings session 1:458); ROADMAP:776; notes | Stands on R63 and the GMC714 names; the notes' reason is misapplied. | amended | C |
| Control 6: keep `IntegralImpedance` | ruling 9; teaching; pyro | Confirmed. GMC714 runs pyro, not minilink. | confirmed | – |
| Control 7: `NeuralPolicy` options | 4e3fd841b | 4e3fd841b is an agent's draft, not the maintainer's removal. | confirmed | C |
| Control 8: region-of-attraction extras | 4491397a3 (the maintainer) | Confirmed. | confirmed | – |
| Control 9–11 | 62a59db46, f0d43525a, R1/R6 | – | confirmed | – |
| Control 12: Ackermann | 5dd1baed2; `04-proceduraux.tex:583-616` | Confirmed (K = [30 96]). | confirmed | – |
| Control 13: `poles` | fb463e126; drone flagship line 148 | Confirmed. | confirmed | – |
| Control 14: `lqr_gain_schedule` importable | `cartpole_lqr.ipynb` (one occurrence); d2d8b292e | Imported, never called. | amended | B |
| Graphics 1: Plotly line plots | f5ed4fc81; teaching | Confirmed. | confirmed | – |
| Graphics 2: drop the Plotly animation | bf491d8fe | The ruling names this piece. Dropping it is a reversal. | amended | C |
| Graphics 3: Plotly live plot | bf491d8fe | Confirmed (about 60 ms a redraw). | confirmed | – |
| Graphics 4: Meshcat pipelining | 55ab5a9f3; B1 | B1: 33 / 92 / 30 ms. | confirmed | – |
| Graphics 5–11 | the cited commits; jaxnet imports and calls | Confirmed. | confirmed | – |

## 3. The details behind the amendments

### 3.1 The two missed reasons (kind A)

**The frozen compiled form** (core 1).
- **What the plan says.** The plan `compile-once.md` (read at be9a23b0b) quotes the maintainer's ask: "frozen parameters, or parameters as arguments for a parametric computation, each as fast as if hard-coded, behind the one method entry".
  - Its measurements: a tree of 36 small leaves costs 166 µs a call to transfer, 34 µs already on the device, 7 µs frozen.
  - The plan itself declined to build frozen forms only at the problem and program layers, "the benchmark measured none faster". The evaluator's frozen form was built.
- **What B1 measured.** B1 found the frozen form at 10.4–11.6 µs against 12.1–14.0 µs for the device snapshot. Round 2's "18.8 µs both" does not reproduce.
- **What it means.**
  - The canonical boundary is confirmed: the audit's "1 compile each (4–5 s)".
  - Dropping the frozen form and its large-leaf branch costs about 1.5 to 2.5 µs a call (B1), roughly 15 %, and reverses part of an explicit ask.
  - It may still be right on lines (it is a measured, small gain), but it is the maintainer's call, not accretion.

**The parameter descriptors** (core 4a).
- **The ruling's reason.** The ruling of 2026-12-01 (fb00f1a6c): "a whole-tree assignment given another object's dict copies its numbers and ties nothing … Adopting the given dict would leave every holder of the replaced dict stale, a worse silence than the one it removes."
- **The run** (`test_assignment_ruling.py`, measured). A cart and a law are built on one spring dict, and the cart's `params` is assigned a new dict:

  | Shape | The law's k after `cart.params = {"spring": {"k": 2}}` | The loop's ẍ at x = 1 |
  | --- | ---: | ---: |
  | today (descriptors) | 2.0 | −4.000 |
  | a plain attribute that rebinds (round 2's proposal) | 1.0 (stale) | — |
  | an item write, `cart.params["spring"]["k"] = 2` | 2.0 | −4.000 |

- **What it means.**
  - Round 2's reversal removes one silence: jaxnet's `NetStep` (`self.params = net.params` at `net_step.py:122`) gets a copy today, not the net's dict. But it brings back the other silence, the one the ruling names.
  - The case is rare either way. Every user assignment I found in examples, tutorials, teaching, workbench and jaxnet is `self.params = {...}` inside `__init__`. The exceptions are workbench `models.py:228`, on a freshly built car, and tutorial `core/07`'s `pid.params = program.unpack(z)["controller"]`.
  - A descriptor-free shape that admits neither silence exists: refuse a whole-tree assignment after construction, and edit by item. It costs tutorial 07's line.
  - This is a three-way trade for the maintainer, not accretion.

### 3.2 Conveniences called reasons (kind B)

- **`autowire`** (core 9v).
  - The library's LQG box calls `box.expose("r", "y", "u")` (`control/design.py:189`), not `autowire`.
  - `autowire`'s callers are teaching's `robotics/five_link_task_kinematic_nullspace.py`, workbench's `estimation.py` and tutorial `core/01`.
  - Keeping it at the middle is a choice; the hard cut would cost one teaching script an explicit wiring.
- **`Simulator.last_debug`** (simulation 4).
  - RULES 2.4 (lines 80–86) lists it among "diagnostics of the machinery that no tool reads": it says such a record is not run state, so it is allowed. It does not ask for one.
  - `benchmarks/simulation.py` reads it; counting `f` calls in the benchmark would do the same.
- **`criterion=`** (trajopt 5a).
  - No call passes it anywhere. Tutorial `core/05` only prints the signature.
  - Its one reason is TODO's planned row for MPPI's stochastic branch (TODO:674).
  - Round 1's bar is "do not design out, do not build". Dropping the field today does not design the row out: the row adds it when it lands.
- **`lqr_gain_schedule`** (control 14).
  - In teaching's `state_space_control/cartpole_lqr.ipynb` the name occurs once, in `from minilink.control import lqr_gain_schedule`. The cell that called it left on 2026-09-17 (d2d8b292e).
  - Keeping it importable avoids breaking one unused import during the term. Removing that import between terms is the alternative; both are the maintainer's.
  - `LQRPlanner`'s internal call needs no public name.

### 3.3 Corrections (kind C)

- **Core 7, the facades.** The per-kind visibility is pinned by `TestFacadeMixinMRO` (`test_diagrams.py:837-861`). No ruling and no line of CONSTITUTION or RULES asks for it. The building commit (40c829791) gives MRO dispatch in place of isinstance routers as its motive. The test also pins that a `Gain` has `compute_trajectory` and `animate`. The verdict stands; cite the test.
- **Core 10, the mass matrix's name.** The robotics notes write the body-frame form `M_b ν̇ + C_b(ν) ν + g_b(q) = τ_b` and define `H(q) = Jᵀ M_b J` for the generalized-coordinate form (`vehiclemodeling.tex:285, 296`).
  - Naming the child class's matrix `H` therefore contradicts the notes. Keep `M`, as pyro and jaxnet do, and jaxnet needs no `def M` → `def H` rename.
  - The notes use `N(q)` for the kinematic map (`q̇ = N(q) u`, line 82), which supports today's `N`.
- **Rule 6, the array twins.** The R3 record (`docs/reviews/2026-10-15-linear-analysis-rulings.md` at b9454cbde) gives a teaching reason that neither round-2 reading quotes. The twin returns "the stacked Kalman matrix, the student's `np.linalg.matrix_rank` line left to them". No caller exists in teaching, workbench, jaxnet or the notes.
- **Planners 2, the finite-horizon law.** The GRO860 `grid_world` notebook writes `exact_dp` by hand and uses `solve()` and `solve_steps(N)`. No course notebook calls the finite-horizon law. The verdict stands on the defect and on the rulings PP-D2, D5 and D14 (`plans-as-policies.md` at 55e68480b).
- **Control 5, the two impedance classes.** The robotics notes' two subsections are joint against end-effector impedance, which is `JointImpedance` against `TaskImpedance`, not `Impedance` against `JointImpedance`. The notes write gravity compensation as a term ĝ added to the law, which is round 1's merged form.
  - The rejection stands on R63 ("two plain classes", rulings session 1, line 458) and on the GMC714 week-4 table, which names `Impedance`, `TaskImpedance` and `JointImpedance` (ROADMAP:776; the names are frozen through the term).
  - Teaching's `two_link_joint_impedance.py` passes `gravity_comp=False`.
- **Control 7, the UR5 showcase.** 4e3fd841b is an agent's "second draft of the proposed demos", not the maintainer's own removal. Nothing passes the display options either way, so the verdict stands.
- **Graphics 2, the Plotly animation.** The ruling (bf491d8fe) answered "your call on Colab" with "Stays, all three pieces". It names the animation renderer ("plays `animate(renderer="plotly")` … Not a removal candidate").
  - The measured reason in that text is the live plot's.
  - Dropping the animation renderer reverses the ruling for that piece. It may still be right, since the matplotlib player and Meshcat both play in Colab.

### 3.4 Reasons stronger than stated (kind S)

- **Core 9ii, the disturbance input.** `examples/drone_learns_to_fly_with_PPO.py` (fb463e126, the maintainer, 2026-12-03) calls `control.closed_loop(ctl, plant, reference=False, disturbance=True)`, then `plot_bode(x_bar=hover, of=("y", 1), wrt=("d", 0))`. The control batch saw only this file's `poles` call.
- **Core 3e, the exact hold.** Stage A1's discrete Kalman filter (the GRO860 notes' own filter) needed the double integrator's exact `(A_d, B_d)` and wrote it by hand.
- **Core 2, walking nested diagrams.** `build_sampled_execution_plan` already flattens every diagram unconditionally, so walking by path is today's practice on one of the two plans. `flatten_diagram`'s commit (92be035ef) has no message, so the default `False` has no recorded reason.
- **Planners 5, reinforcement learning.** The GRO860 notes' only RL code exercise is PPO (`exer/actorcritic.tex:6-12`). REINFORCE and Q-learning are paper exercises. The course list's "Acteur-critique" notebook is the PPO comparison.
  - For the maintainer: his commit 311c762b2 called REINFORCE, actor-critic and the tabular methods "the course's foundational algorithms".
  - He deleted the ladder notebook and its REINFORCE/actor-critic script the next day, but kept the library code.

### 3.5 Checked along the way

- Teaching's local checkout is one commit behind `origin/dev-alex`: the style pass e5dbe80, 88 files. I read teaching through `origin/dev-alex`.
  - Several files round 2 cites are renamed there: `numpy_state_space` → `numpy_linear_systems`, `rrt_star_live` → `holonomic_robot_rrt_star_live`, the auto-tuning scripts.
  - The uses persist under the new names.
- The KNOWN_ISSUES entry for `grid_world`'s refused `backend="loop"` (round 2's synthesis, §5.1, item 10) is still missing today.

## 4. What I could not verify

- **NetStep's copy today.** That `NetStep` gets a copy of the net's dict today is round 2's claim. I read the code (`self.params = net.params`) but did not build a jaxnet net.
- **The dependency count** (core 8b) and the presets test were not re-run here. B1 reran round 2's scripts.
- **GMC714's own lab notebooks** are not in any repository I could read. The impedance and PID findings rest on ROADMAP §4.3, pyro and the notes.
- **The website's "PPO / SAC"**: whether it is a commitment is still unknown.
- **Inferred, not tested.** That no other user passes a whole-tree `params` assignment after construction rests on a grep for `.params =`. An assignment written another way (`setattr`, a loop) would be missed.

