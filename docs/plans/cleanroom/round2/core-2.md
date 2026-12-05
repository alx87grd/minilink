<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Round 2, core architecture part 2: why each piece exists (items 6 to 11)

The proposals are cleanroom/SYNTHESIS.md §5.2, items 6 to 11. Round 1's areas are core-a and core-b. The scripts and their outputs are in `cleanroom/round2/core-2/` on `claude/cleanroom-run`, last commit 21ddbd1e8.

## 1. Summary

I judged eleven proposals: items 6, 7, 8 (split in two), 9 (split into its five points), 10 and 11.

- **Confirmed: 4.**
  - Dropping `expose_state`.
  - Documenting the "first channels" rule.
  - Keeping `Demux` instead of slicing in `connect`.
  - Keeping `autowire` and `expose` at the middle point.
- **Amended: 7.**
  - The linear classes.
  - The facades.
  - The default output dependencies.
  - The merge rule.
  - `closed_loop`'s inputs.
  - `GeneralizedMechanicalSystem`.
  - The math objects.
- **Rejected: none outright.** Five of the options round 1 put on the table are rejected:
  - reviewer A's `LinearSystem` that ignores its operating point;
  - B's "the generalized base goes with the boat and the plane";
  - dropping the `Sum` insertion;
  - "refuse a wider `y`";
  - the hard cut of the blocks and math objects.

**Where round 1 missed a real reason, one line each:**

1. **`GeneralizedMechanicalSystem`.** jaxnet builds every rigid body on it (`RigidBody`, `Boat`, and through `RigidBody` `Door`, `Gate`, `Aquarius`). Teaching `dev-alex` has three boat-parking scripts on `Boat2DWithCurrent`. The robotics notes teach the body-frame form (`M_b ν̇ + C_b(ν) ν = τ_b`, `J(q) q̇ = ν`) as a form of its own.
2. **`closed_loop`'s `Sum` insertion and its `True` inputs.** They were built for the sensitivity notebook. The GRO501 guide asks students to check their law in simulation under a force disturbance and a speed-measurement noise on the nonlinear model (`core.tex`, lines 214 to 239). The prototype cannot build that loop.
3. **The per-kind facades.** A verb is absent where it does not apply (a `Gain` has no `game` or `plot_phase_plane`; a continuous plant has no `compute_rollout`). A test pins this, and it is what a student sees in `help()` and in tab completion.
4. **The merge rule.** Nesting a plant box under `plant` keeps the role. Under B's rule, `K @ (Saturation >> pendulum)` holds no block named `plant`. That role is what `traj.of("plant")`, the animation camera and the observer's wiring look for.
5. **The default output dependencies.** 28 of the 29 ports that leave `dependencies` to its default are on plants (through inheritance). A default chosen by the port's name ("none for a plant's `y`") would turn those 28 extra plant outputs into feedthroughs.
6. **The first-channel rule.** Teaching's `frequency_response.ipynb` teaches the visible `Demux` that picks θ out of the pendulum's `[θ, θ̇]`. B's prototype slices invisibly; A would refuse, as pyro did.
7. **Shaping as classes.** "Every number a parameter" (commit d0eabf3fe, DESIGN line 564): the threshold is a leaf of the cost's parameter tree.
8. **The four field adapters.** They are four textbook entries of a problem (a state set X, an input set U(x), a running cost g, a terminal cost h), and all four verbs are called. Making them "one" needs a mode switch.
9. **The linear classes.** Ruling 11 (check-1 already flagged it). The test confirms it: the point-ignoring model ends at 6.13 rad instead of π. pyro shows where that model came from: pyro's own `linearize`.

## 2. The table

Lines are code lines and, apart from the item-10 child class, are estimated; "today" is the round-1 count.

| Proposal | Origin | Reason it was built | Users beyond the hard set | Classification | Test | Revised verdict | Revised lines |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 6. Linear systems as one class | pyro `statespace.py` (one `StateSpaceSystem`, delta `linearize`); cc8a0b9e2 (2026-11-10, ruling 11); 697446cf8 (2026-11-11, discrete models are tick laws); 517b75063 (`OperatingPoint` mixin) | the 6.27 rad defect: a deviation model whose `f` ignored `x̄` | `deviation_model` in teaching (`frequency_response`, `cartpole_lqr`) and two tutorials; `LTISystem` named in 1 teaching notebook and 1 tutorial; jaxnet calls `linearize` | mixed: the ruling is real; five classes and two mixins are accretion | `test_linear_one_class.py`: a point-ignoring `f` ends at 6.1316 rad; a merged `StateSpace` base is byte-identical to `LTISystem`; a ruling-11 subclass with no mixin is byte-identical to `LinearizedSystem` (final angle π); `SingleMass` on the base is byte-identical | **amended**: one `StateSpaceSystem` base (matrices read `params`, `LTISystem` and `ConstantMatrices` folded in) plus `LinearizedSystem` as its ruling-11 subclass with `deviation_model()`; the step pair the same way, with no `period` | today 361; B's middle ≈ 200; amended ≈ 270 |
| 7. Facades as one section of delegations | 322726530 (2026-07-09, per-kind mixins "to avoid isinstance routers"); 50bc746a3 (2026-10-24, split by category); pyro: verbs as methods on one base | a verb present only on the kinds it applies to | `TestFacadeMixinMRO` in `test_diagrams.py`; every student's `help()` | mixed: the per-kind visibility is real; eight mixins split by category are accretion | none needed: the test states the contract, and placing a section on its class keeps it by construction | **amended**: one section of two-line delegations per kind, on `System`, `DynamicSystem` and `StepSystem` themselves; no mixins; the sampled runner moves to `simulation/` | today 1 082; middle ≈ 220; amended ≈ 240 |
| 8a. Drop `expose_state` (the state always readable as `x`) | a0108445c (2026-10-13): filters "no longer expose x" for `@`'s name rule | keep a filter's state out of the port list that `@` read roles from | teaching `step_fibonacci.py`, `particle_gymnasium_sb3.ipynb`; tutorial `core/01`; workbench `log/` only (6 files, counted) | accretion of the explicit-port design | none needed: under the implicit `x`, `@` wires `x` only to a law that reads `x`, so a filter's state cannot be picked up | **confirmed**: the keyword is accepted silently for a release; DESIGN states the implicit port | about −40 mentions |
| 8b. Default dependencies: "all" for a law, none for a plant's `y` | the default `()` on `add_output_port` | an output reads no input unless declared | 28 plant ports (`DynamicBicycle`, `SuspensionCar3D`, `DrivetrainBicycle`, `BicycleDynRate`, workbench `OffRoad*`) | mixed | `count_output_dependencies.py`, rerun on `dev-alex` exports: 109 calls, 29 undeclared, 28 of them on state-holding classes | **amended**: the default follows the system's kind, not the port's name (any port of a system with a state: `()`; a stateless block: `"all"`), plus the compile check | ±0 |
| 9(i). One merge rule for the operators | a0108445c: "only @ nests … pid @ (sat >> plant) keeps the roles" | roles kept through a plant box | no caller of `@ (a >> b)` in examples, tutorials, teaching, workbench or jaxnet; one test (`test_diagrams.py` line 503) | mixed: a real reason with no caller | `test_merge_rule_plant_box.py`: today `['controller', 'plant']`; the prototype gives `['InvertedPendulum', 'Saturation', 'controller']` with no `plant` | **amended**: merge on the controller side; the plant side keeps the role `plant` (nested, or the box's last block named `plant`) | ±0 |
| 9(ii). `closed_loop` and `feedback`: drop the `Sum` insertion and the boolean switches | 99dfd70f0, c7ecb57b5 (2026-10-10, the four sensitivity functions and their notebook); eb7bfebbe (2026-10-14, by role) | the load and noise sensitivities simulated and linearised on a plant with no `d` or `n` | teaching `sensitivity_functions.ipynb` (cell 22: `disturbance=True, noise=True` on `SingleMass`); the GRO501 guide's two specifications | **real reason** | `test_loop_disturbance_noise.py`: today `d → y` is `PS` and `n → y` is `−T` to 1.9e-15; the prototype raises `KeyError` for both the PID and the LQR | **amended**: keep `feedback(L)`, `filter=`, the reference source **and** the `Sum` insertion with `True` edge inputs (`sum_into`, about 15 lines, plus two branches) | B's middle +≈ 30 |
| 9(iii). An error-driven law on a wider `y` | 9fcbf3729 (2026-09-07: "visible Demux when a scalar error meets a vector output"); pyro's PID refused a mismatched `y` | `PID @ pendulum` reads θ | teaching `frequency_response.ipynb` (teaches the `Demux`), `pid_anti_windup.py`, `sensitivity_functions.ipynb` | **real reason** | none needed: the case runs today (`PID @ InvertedPendulum` builds `controller, demux, error, plant`) | **confirmed as B**: keep the rule and the visible `Demux`, and state it in `@`'s docstring; A's refusal rejected | +≈ 10 over the prototype's slice |
| 9(iv). `Demux` or slicing in `connect` | 46297c6f1 (2026-06-13) | a block the student sees | as 9(iii) | real reason | none needed | **confirmed**: `Demux` | ±0 |
| 9(v). `autowire`, `expose` | ec283821c (2026-05-27, "optional shortcuts and autowiring") | wire by name | `autowire`: teaching `kinematic_nullspace_five_link.py`, workbench `dynamic_supervisor/estimation.py`, tutorial `core/01`. `expose`: the library's `lqg` box and `plant_box_with_state` | `expose`: real (the library builds on it); `autowire`: a convenience with three users | none needed | **confirmed** at the middle point (keep both); the hard cut rejected | autowire ≈ 90, expose ≈ 55 |
| 10. `GeneralizedMechanicalSystem` | pyro `rigidbody.py` (2024, a sibling of `MechanicalSystem`, under `Boat2D`, `RigidBody2D`, `DynamicBicycle`); 63a36f597 (2026-05-11, the port) | the body-frame form `q̇ = N(q) v` | **jaxnet**: `RigidBody` (6 dof, Euler angles), `Boat`, `Door`, `Gate`, `Aquarius`; **teaching**: three boat-parking scripts (`x2qv`); the robotics notes | **real reason**; `pos ≠ dof` never passed (accretion) | `test_mechanical_child.py`: a 13-line child of `MechanicalSystem` gives `f` byte-identical for `Boat2D`, `Plane3D`, jaxnet's `Boat`, `Door`, `Gate` (50 draws each); an `N = I` hook keeps a pendulum byte-identical too | **amended**: option (c), a child of `MechanicalSystem` (the TODO row), `H` the one mass-matrix name; (b) rejected; (a) works but writes `q̇ = N(q) v` on every pendulum page | today 115; amended ≈ 30 |
| 11. Blocks and math objects | `Step` (pyro: `t2u` on every system); `CallableSet` 3a45ac9c9 (2026-04-25); `Particles` 245eabb1f (2026-09-10, RL); field adapters 253686e38 (2026-10-28); shaping classes d0eabf3fe (2026-10-29, "every number a parameter"); `OutputField`, `IntersectionInputSet` be5577145 (2026-11-27, "ported from the workbench's dynamic-supervisor prototype"); `SampledCost` 6b56be108 (the step problem) | see each | `Step(`: 13 teaching files, 5 tutorials; `OutputField`: workbench 3; `Particles`: 2 tutorials, workbench 1; the four field verbs all called (`as_cost`: 6 examples or tutorials, 5 teaching, 2 workbench) | mostly real; second names are accretion | none needed for the blocks (usage counts); the field and shaping points rest on the code and the ruling | **(a) confirmed, amended twice**: the four field adapters stay four types sharing one body (not one class with modes); shaping keeps one class per shape as the holder of its numbers, one public name each. `SampledCost`'s fate goes with the step problem (another batch) | middle ≈ 1 500; amended ≈ 1 550 |

## 3. The evidence, proposal by proposal

### 6. The linear systems as one class

**History.** pyro had one `StateSpaceSystem(A, B, C, D)`. Its `linearize` returned that class in the deviations, with labels `Delta θ` and an `xut2q` that added `xbar` back only for the drawing (`pyro/dynamic/statespace.py`, lines 188 to 285). minilink carried that shape over, and the maintainer's ruling 11 removed it. Commit cc8a0b9e2 (2026-11-10):

> linearize returned an LTISystem in the deviations that stored x_bar, u_bar, y_bar as attributes its f and h ignored, while the design verbs put the law in plant coordinates: lqr(lin, Q, R) @ lin settled the upright pendulum at 6.27 rad instead of pi.

Ruling Q1 (697446cf8, 2026-11-11) made the discrete models tick laws with no `period`. The `OperatingPoint` mixin (517b75063) only deduplicates two views shared by the two linearized classes.

**Test.** `test_linear_one_class.py`, output in `test_linear_one_class.txt`:

1. A model whose `f = A x + B u` ignores its stored point (reviewer A's prototype), closed under today's `lqr(lin)`, ends at 6.1316 rad.
2. A `StateSpace(A, B, C, D)` built on `StateSpaceSystem`, its matrices read from `params`, simulates byte-identically to `LTISystem`.
3. A `Linearized(StateSpace)` subclass with no mixin (`ẋ = f(x̄, ū) + A (x − x̄) + B (u − ū)`) is byte-identical to today's `LinearizedSystem` and holds π.
4. `SingleMass`'s matrices on the merged base are byte-identical.

**Verdict.** Amended. Keep one base and the ruling-11 subclass, and drop `ConstantMatrices`, `OperatingPoint` and the separate `LTISystem`. If the names change, `deviation_model()` returns the base class. The step twins follow the same pattern, with no period. pyro supports the base-plus-computed-matrices shape (its mass-spring-dampers subclass `StateSpaceSystem`). It also shows that one class alone, with no operating point, is exactly the defect.

### 7. The facades

**History.** 322726530 (2026-07-09) split the facades into shared, dynamic and step mixins. Its message says so that `DiagramSystem` inherits the dynamic verbs ("MRO dispatch"), and it removed the isinstance routing tests. 50bc746a3 (2026-10-24) split them again by category (simulation, analysis, plotting, animation), which gives eight mixins. pyro had every verb as a method on `ContinuousDynamicSystem`: `compute_trajectory` is three lines over `simulation.Simulator`, and `plot_linearized_bode` calls `linearize` then `ss2tf`. `ClosedLoopSystem` overrides `compute_trajectory` with its own simulator.

**The real part.** `TestFacadeMixinMRO` asserts that `type(Gain).plot_phase_plane`, `game` and `compute_rollout` do not exist, and that a continuous plant has no `compute_rollout`. Under the round-1 pick, one section on `System` with every verb refusing at its tool, those verbs would appear on every block and fail when called. For a student, `help(Gain())` would list a phase plane.

**Verdict.** Amended. Each kind's verbs go in one section of two-line delegations on that kind's class (`System`, `DynamicSystem`, `StepSystem`). There are no mixins, the visibility is the same, and the keywords stay written out (B's form, which check-1 preferred). The recording and grid policy now in the facades moves to `simulation/`, as round 1 proposed.

### 8a. Dropping `expose_state`

**History.** a0108445c (2026-10-13):

> every controller input named y or x is wired to the plant output of the same name … The three filters (LowPassFilter, NotchFilter, Washout) are u -> y and no longer expose x: TransferFunction, LTISystem and StateSpaceSystem take expose_state=False for that.

The keyword exists because `x` was an explicit port and `@` read roles off port lists. Under the implicit `x` that both reviewers propose, `@` wires `x` only to a law that has an `x` input, so a filter's state is never read by mistake. pyro had no such keyword: its plants defaulted to `y = x`.

**Callers on `dev-alex`:**

- teaching: `discrete_time/step_fibonacci.py` and `reinforcement_learning/particle_gymnasium_sb3.ipynb`;
- tutorial `core/01`;
- workbench, only in frozen `log/` entries (6 files, among them `12-03_jax_physics_engine`, which postdates round 1);
- jaxnet: none.

**Verdict.** Confirmed. The keyword is accepted silently for a release, and DESIGN states the implicit port.

### 8b. The default output dependencies

**Test.** I reran `count_output_dependencies.py` on `git archive` exports of teaching and workbench `dev-alex`, because the local checkouts sit on a `claude/` branch. Results:

- 109 `add_output_port` calls in classes, 29 of them leaving `dependencies` to today's default `()`;
- 11 are in classes whose header names a state-holding base;
- the other 18 (listed in the run) are all plants through inheritance (`DrivetrainBicycle`, `BicycleDynRate`, workbench's `OffRoadBicycle`), except `Source`.

So 28 of the 29 are extra plant outputs. A default chosen by the port's name ("none for a plant's `y`", "all" otherwise) would make them feedthroughs. Closed on through a loop, each would then be reported as an algebraic loop.

**Verdict.** Amended. The default follows the system's kind:

- every port of a system with a state defaults to `()`;
- a stateless block defaults to `"all"`;
- the one compile check stays. It would also catch a plant port that does read `u` and declared nothing, which the count cannot tell from the source.

### 9(i). The operators' merge rule

**History.** The nesting of `@` was built so that "pid @ (sat >> plant) keeps the roles … a plant box gives its own state to an x controller, read from a copy that shares its blocks" (a0108445c). The library reads that role in several places:

- `propagate_animation_camera(diagram, plant_box)`;
- `plant_box_with_state` (the observer's wiring);
- `traj.of("plant")`.

**Test.** `test_merge_rule_plant_box.py`:

- today, `lqr @ (Saturation >> InvertedPendulum)` holds `['controller', 'plant']`;
- B's prototype holds `['InvertedPendulum', 'Saturation', 'controller']`, with no `plant`;
- the same happens with a PID.

No caller in examples, tutorials, teaching, workbench or jaxnet writes `@ (a >> b)` inline; one test does.

**Verdict.** Amended. B's merge stays on the controller side, where `(C >> G) @ P` flattening changes no read id. The plant side keeps the role `plant`, either nested as today or by giving the box's plant block the id `plant`.

### 9(ii). `closed_loop`: the `Sum` insertion and the `True` inputs

**History.** 99dfd70f0 (2026-10-10):

> closed_loop(C, plant, r=True, w=False, v=False) exposes the reference, a load disturbance w summed into the plant input and a measurement noise v summed into the measurement, each through a visible Sum block … The w-to-y channel equals load_sensitivity and v-to-u equals -noise_sensitivity to 1e-9.

It was built with `teaching/control/sensitivity_functions.ipynb`. That notebook is not on the GRO501 list, but its subject is the guide's: two specifications, "Sensibilité à une perturbation en force" and "Sensibilité au bruit sur la mesure de vitesse". The guide also says: "Vérifiez le comportement de votre loi de commande par simulation lorsqu'une force de perturbation est simulée ainsi que lorsque du bruit sur la mesure de vitesse est simulé" (`gro501-guide/src/core.tex`, lines 214 to 239). The `True` value matters too. An edge input is what `linearize` or `transfer_function` read from `d` to `y`; a source block fixes the signal and gives no transfer function.

pyro's `ClosedLoopSystem` had a reference only (`t2r`), with no disturbance or noise.

**Test.** `test_loop_disturbance_noise.py`:

- today, the loop builds, and its linearisation from `d` to `y` is `PS = H / (1 + L)` and from `n` to `y` is `−T`, worst relative error 1.9e-15;
- B's prototype `closed_loop` raises `KeyError: 'y'` for the PID and `KeyError: 'd'` for the LQR on the same plant.

**Verdict.** Amended against B's pick. Keep the `Sum` insertion and the `True` edge inputs: `sum_into` is about 15 lines, plus two branches. The rest of B's pick stands: sources on the plant's own ports, a reference source, `feedback(L)` and `filter=`.

### 9(iii) and 9(iv). A wider `y`, and `Demux`

**History.** 9fcbf3729 (2026-09-07) brought in "visible Demux when a scalar error meets a vector output". pyro had the opposite rule: its `PIDController.b` raises `ValueError("Expected r and y with shape …")`. Teaching's `frequency_response.ipynb` now teaches the minilink rule: "The pendulum reports y = [θ, θ̇] while the compensator takes one error, so a Demux picks θ; the diagram shows exactly what was wired." `pid_anti_windup.py` and the sensitivity notebook depend on the same rule.

**Verdict.**

- 9(iii): confirmed as B (keep the rule and state it in `@`'s docstring), with one amendment. The rule must insert the visible `Demux` that the notebook teaches, not the prototype's invisible slice. A's "refuse" is rejected: it would undo a taught behaviour and go back to pyro's rule.
- 9(iv): confirmed, keep `Demux`.

### 9(v). `autowire` and `expose`

`autowire` came in with ec283821c (2026-05-27, "optional shortcuts and autowiring") and is about 80 lines in `operators.py`, plus the method. Its callers on `dev-alex`:

- teaching `robotic/kinematic_nullspace_five_link.py` (`(ref_q + (ref_p >> (ctl @ arm))).autowire(strict=True)`);
- workbench `prototypes/dynamic_supervisor/supervisor/estimation.py`;
- tutorial `core/01` (4 mentions);
- jaxnet: none.

`expose` is used by the library itself: the `lqg` box (`box.expose("r", "y", "u")`) and `plant_box_with_state`.

pyro had no diagrams; `ctl + sys` built a `ClosedLoopSystem`.

**Verdict.** Confirmed at the middle point (keep both). The hard cut is rejected: it breaks a teaching script, workbench, a tutorial, and the library's own `lqg` box.

### 10. `GeneralizedMechanicalSystem`

**History.**

- pyro `rigidbody.py` (2024): `GeneralizedMechanicalSystem` as a sibling of `MechanicalSystem`, "where the generalized velocities are not the time derivative of the generalized coordinates", with `dq = N(q) v`. It is the base of `Boat2D`, `RigidBody2D` and `DynamicBicycle`.
- minilink ported it in 63a36f597 (2026-05-11).
- `docs/plans/pyro-port-remaining.md` records `RigidBody2D` and the `…WithPositionInputs` branch as dropped, and this class as ported.

**Users round 1 did not see.**

- **jaxnet** (research, `dev`, 2026-12-01): `RigidBody(AttachableSystem, GeneralizedMechanicalSystem)` with 6 dof, ZYX Euler angles and `N(q) = blockdiag(R, E)`. `Door`, `Gate` and `Aquarius` build on it, and so does its own `Boat`. Both base classes override `M`, `N`, `C`, `g`, `d` and `generalized_force`.
- **teaching `dev-alex`:**
  - three scripts subclass `Boat2DWithCurrent` and read `x2qv`: `control/boat_parking_cascade.py`, `mpc/boat_parking_mpc.py`, `reinforcement_learning/boat_parking_ppo.py`;
  - they were added on 2026-12-03 (2d86310) and port pyro's boat demos (`demos_by_system/boat/boat_position_controller.py`, `boat_with_ppo_demo.py`);
  - the cascade law writes `v_ref = N(q)ᵀ K_p e`, the computed-torque ruling's body-frame form.
- **The robotics notes** (`notes-robotique-udes/src/vehicle/vehiclemodeling.tex`, lines 281 to 297 and 629 to 633) teach the body-frame form `M_b ν̇ + C_b(ν) ν + g_b(q) = τ_b`, `J(q) q̇ = ν`, as distinct from generalized coordinates.

**Accretion inside it.** `pos ≠ dof` is never passed, in pyro or in minilink. Apart from that and the labels, the class duplicates `MechanicalSystem` line for line, with `M` for `H` and `x2qv` for `x2q`.

**Test.** `test_mechanical_child.py`. A child of today's `MechanicalSystem`, 13 code lines, that adds `N(q)` and writes `q̇ = N(q) v`, with the mass matrix read as `H`, gives `f` byte-identical to today on 50 random states each for `Boat2D`, `Plane3D` and jaxnet's `Boat`, `Door` and `Gate`. Option (a), an `N = I` hook inside `MechanicalSystem`, also keeps a pendulum byte-identical.

**Verdict.** Amended to option (c), the child class that TODO's open mechanical-hierarchy row proposes. It keeps the course's two forms as two pages: the parent states `q̇ = v`, the child states only what differs.

- B's option (b) is rejected: it breaks jaxnet and three teaching scripts.
- Option (a) is numerically sound, but it writes `q̇ = N(q) v` on every pendulum's page, where the GRO501 student reads `q̇ = v`.

What the child changes for its users: jaxnet renames `def M` to `def H` in two files, and teaching's boat scripts call `x2q` in place of `x2qv`, unless the child keeps those names.

### 11. The blocks and the math objects

**Blocks.**

- `Step(` appears in 13 teaching files and 5 tutorials. pyro set a step input through `t2u` on every system; minilink made it a source block.
- The middle point (keep every standard block) is confirmed, and the hard cut is rejected.

**`OutputField` and `IntersectionInputSet`.** be5577145 (2026-11-27):

> An actuator box and a limit that reads the input now share one U … OutputField(system, port, entry) is one entry of an output port as a field … Ported from the workbench's dynamic-supervisor prototype.

That is a research reason (a power limit as a constraint), and workbench uses `OutputField` in 3 files. Keep both. The two intersection classes exist because `Set.margin(z)` and `InputSet.margin(u, x)` are two interfaces. Making them one class means merging those interfaces first: mixed, and not this batch's call.

**The four field adapters** (253686e38). `as_set`, `as_input_set`, `as_cost` and `as_terminal_cost` are all called:

- `as_set`: 1 tutorial, 2 teaching, 1 workbench, 4 library;
- `as_input_set`: 1 tutorial, 1 workbench, 1 library;
- `as_cost`: 6 examples or tutorials, 5 teaching, 2 workbench, 7 library;
- `as_terminal_cost`: 2 tutorials.

They are four entries of the problem (X, U(x), g, h); pyro's `CostFunction` likewise held `g` and `h` on one object. Their bodies repeat one margin computation and one shaped value. Amended: keep the four types and verbs, and share the body in two helpers, about 40 lines saved. "One adapter" would need a mode keyword (CONSTITUTION §4.4).

**Shaping** (d0eabf3fe, "Every number a parameter"; DESIGN line 564: "Every number that is not structure is a leaf"). The class holds the threshold as `params`, a leaf of the cost's tree under `"shaping"`. "Functions only" would have the cost store that number itself. Amended: keep one class per shape and one public name each, either the lower-case factory or the class; the second name is the accretion.

**`Particles` and `CallableSet`.** `Particles` came with the RL work (245eabb1f) and `CallableSet` with the planning pipeline (3a45ac9c9). They are used by tutorials `core/03` and `core/04`, and `Particles` also by workbench. Keep them (the middle point).

**`SampledCost` and `StepCost`** belong to the step planning problem (6b56be108). Their fate is decided with "drop `StepPlanningProblem`" (§5.4, planning), not here.

## 4. What I could not verify

- **jaxnet:** its own tests were not run under the child class; only `f` was compared, on three of its bodies. `Aquarius` was not constructed.
- **The merge rule:** the plant-side amendment was not prototyped. Its effect on `plot_diagram` figures in notebooks was not checked.
- **The per-kind facade sections** were not prototyped. The verdict rests on the MRO test and on placement.
- **The dependency count** reads class headers. A plant whose base is not named in its header was found only by reading the list of 18 by hand. Whether any of the 28 plant ports actually reads `u` (a mis-declaration the compile check would catch) was not tested.
- **Line estimates:** every revised figure is estimated except the item-10 child class (13 code lines, measured).
- **Workbench `log/`** entries were counted, not read.
- **Teaching and workbench `dev-alex`** were read through `origin/dev-alex` (`git grep`, `git show`, `git archive`), because the local checkouts are on another branch.
- **pyro** was read, not run. The GMC714 scripts in workbench that still run on pyro were not checked against these verdicts.
- **Items 6 to 8:** their history reads come from the interrupted first attempt (its journal) and the commit messages re-read here. The plan docs of that time were not reopened.

