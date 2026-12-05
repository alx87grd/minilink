<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Round 2, core 1: why the core's architecture is built as it is (synthesis §5.2, items 1 to 5)

One agent covered the whole batch, as you asked, to spare the token limits. Every test is a script under `cleanroom/round2/core-1/` on `claude/cleanroom-run` (last commit b976e1070), with its output saved beside it in a `.txt` file. Every run was headless.

I wrote no library mathematics, so the textbook check against `dp.py` does not apply.

## 1. Summary

**The count over the five proposals:** none rejected.
- **Confirmed, with a correction:**
  - item 1, one compiled evaluator for every kind of system;
  - item 2, dropping the interpreted reference evaluation.
- **Amended:**
  - item 3, the sampled loop;
  - item 4, parameters as plain dicts;
  - item 5, where the running cost is integrated.

Round 2 confirms these removals as real accretion:
- the frozen form and its large-leaf branch;
- the nine evaluator classes over the plan objects;
- `flatten=`;
- `kind=`;
- `NativeSampledSystem`;
- the parameter descriptors, if you reverse one ruling;
- the six cost functions spread over four modules.

**Where round 1 missed a real reason (one line each):**
- **Parameters (item 4).** `ParamTree` was not built "so a planning problem can hold the plant twice" (reviewer A's reading) nor "because diagrams held their subsystems' dicts" (reviewer B's).
  - It was built to fix three defects, which you ruled on 2026-11-29 after comparing three designs.
  - The defects: a number held by two blocks split apart on an edit; `jax.grad` returned half the derivative; a family over the number moved one block only.
  - All three come back on core A's prototype.
- **The sampled loop (item 3), the wiring.** jaxnet builds a sampled diagram by hand with `add_subsystem` and `connect`:
  - the clocked block is an implicit FEM net, not a controller;
  - its ports carry their own names (`p_bottom`, `f_net`);
  - a continuous plant is integrated with 100 substeps inside each period.

  Core B's `sampled @ plant`-only design cannot express it; core A's design can.
- **The sampled loop (item 3), `discretize`.** jaxnet's towed-trawl demo and its getting-started notebook need `discretize(sys, Δ, solver="rk4", substeps=N)`.
  - Neither prototype keeps `substeps`.
  - Core A's prototype steps any clocked continuous block by a single Euler step.
- **The interpreted reference (item 2).** It is not "tests only" (check-1). It runs every nested diagram compiled with the default `flatten=False`: 400 interpreted calls on a 100-step RK4 run, and 2.3 times slower on NumPy.
- **The compiled forms (item 1).** `CompiledCall` was built because a Python `9.0`, a `np.float64(9.0)` or an `int` each forced a 4 to 5 s retrace (the compile-once audit of 2026-10-28).
  - Core B's bare `jax.jit` retraces on 6 of 7 such calls.
  - A ten-line boundary brings it back to one trace.
- **The running cost (item 5).** Its integration beside the state is a ruling: the core-vision decision on the stage cost, 2026-10-27. It asks for one J shared by the judge, value iteration and the learners, and one plant evaluation per step.
  - Reviewer B's "ten lines on the judge's side" matches the number (6.5e-16 relative here).
  - But it costs one extra signal pass per RK4 stage, and B's own prototype puts the hook in core (`cost_rate=`).
- **The exact hold (item 3).** It has no caller today, but two things in the direction name it:
  - the GRO860 notes list "discrétiser exactement (bloqueur d'ordre zéro) … comparer à Euler" as a candidate exercise;
  - the estimation plan builds the discrete Kalman filter on the exact discretization.

## 2. The table

| Proposal | Origin | Reason it was built | Users beyond the hard requirements | Class | Test | Revised verdict | Revised lines (code) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1a. One `Compiled` class instead of the plan, nine evaluator classes and `@compiled` | evaluator fold 105cafc0b (2026-10-24); one body per method (38554404e, 2026-10-24); "Compile once" (f71203d1a to 04545e42a, 2026-10-28; plan `compile-once.md`, read from history) | one body per backend; one name with frozen and parametric forms (your ask: "each as fast as if hard-coded, behind the one method entry"); no retrace on a number's type; a large leaf kept as an argument | jaxnet (`compile(backend).f`, `rollout(..., params)` under `grad`, `compute_internal_signals_dict`); teaching (`pid_autotuning_animation`, `pendulum_sys_id`, `cartpole_rollout_gradients`); workbench (`neural_controller_jax`, `mpc_path`); tutorials 05, 06 and 08 | mixed | `test_compile_forms.py`: today 2 traces in 7 calls; core B bare `jax.jit` 6; core B behind a canonical boundary 1. Per call: today frozen 18.8 µs, boundary with the snapshot on the device 18.8 µs. `test_numpy_speed.py`: NumPy per call, prototypes 1.2 to 1.9 times today, harness included | **confirmed (a), amended:** keep a canonicalizing boundary (leaf dtype and shape, scalar `t` as float64), the snapshot put on the device once, and NumPy speed in the class's budget. Drop the frozen form and the large-leaf branch. | ≈ 450 – 560 (round 1's 420 – 520, plus about 30 for the boundary and the device snapshot) |
| 1b. The evaluator's rollout families and its 25 methods | `rollout_batch` (1f8b05fe6, 2026-11-24); a family's batch axis found by path (shared-parameters series, 2026-11-29) | DESIGN, parameters rule 4: "a tree of several runs" (problem trials, `J(p)` families) | planning, MPPI, trajectory optimization; jaxnet's `rollout` under `grad` | real reason (the run axis), accretion (25 methods reached into) | none needed: `vmap` over one run axis covers it (round 1's scan and `vmap`) | confirmed: one `rollout` and its `vmap` over the run axis | in 1a |
| 2. The interpreted reference evaluation (`DiagramSystem.f`/`.h` walking the wiring; `flatten=`) | June 2026 diagram tier (187b9e960); `flatten_diagram` (6659d95d9, 2026-10-25, no message); RULES 1.5 | RULES 1.5's parity oracle; also, without anyone saying so, the run path of every nested diagram | every hand-nested diagram: jaxnet's game around its rig, and the plant diagram inside its sampled loop; `flatten=True` in tests only | accretion (a second evaluation that became a run path) | `test_nested_reference.py`: 100 `ev.f` calls give 100 interpreted calls; a 1 s RK4 run gives 400; NumPy 107.8 ms against 46.5 ms flattened (2 000 calls, median of 5) | **confirmed (a), corrected:** drop it; the compile walks nested diagrams by path (both prototypes do; jaxnet's nested plant ran on core A to 2e-14); `flatten=` goes; reword RULES 1.5 to parity against hand-written `f`s. (b), "test-only", would move a run path into tests, not keep a test helper. | today ≈ 120 + the `flatten` code in `assembly` (≈ 200) → 0 in the library |
| 3a. Plant integrated inside the tick, no `SampledSystem(kind="plant")` wrapper | the loop's grammar (624dde7fb, 2026-10-29; consolidation plan §5): `kind` split the three meanings one class had carried | two defects: `pid % Δ` alone was run adaptively by the host runner; a chain of two Euler blocks was refused | jaxnet `tests/test_solvers.py` builds `kind="plant"` by hand, because today refuses the bare plant in a hand-wired `SampledDiagramSystem` | real reason (the split of meanings) delivered by accretion (`kind`) | `test_jaxnet_sampled.py`: today with the wrapper, as the reference; today's bare plant is refused (`TypeError`); core A, no wrapper: net 3.3e-16, full state 2.1e-14 | **confirmed, amended:** the sampled diagram stays a general hand-wired diagram (any port names; the clocked block may be the physics); core B's `@`-only shape breaks jaxnet | as round 1 (≈ 260 middle) |
| 3b. Multi-rate (each block on its multiple of a base tick) | the sampled diagram (6bb633faf, 2026-10-28) | teaching `hybrid_multi_rate`, `mpc_dual_rate` | `tutorials/advanced/01`, a workbench log | real reason | none needed (both reviewers keep it) | confirmed (b) | in 3a |
| 3c. `kind=` dropped | 624dde7fb | the three meanings (law, model, plant) | jaxnet's test (`kind="plant"`) | accretion | as 3a | confirmed: "law" is `%` (Euler, one step); "model" is `discretize` (`solver`, `substeps`); "plant" is an unwrapped continuous leaf | −10 |
| 3d. `discretize(..., substeps=)` | SM-2 (3e721f8de, 2026-10-23) | a model integrated finely, recorded at its period | jaxnet `demos/femnet_tow.py` and `getting_started.ipynb` (`discretize(rig, 0.1, solver="rk4", substeps=100)`, then `compute_rollout(u=)`); jaxnet commit 7407a03 moved to it from `kind="plant"` | real reason (research) | read, not run: core A's `tick` steps a clocked continuous block by `x + Δ f` whatever its solver (`cleanroom/core-a/prototype/compile.py`, `tick`) | **amended:** keep `substeps`, and step a clocked continuous block by its own solver and substeps | +5 to +10 |
| 3e. The exact hold (`solver="exact"`) | SM-2 (3e721f8de, 2026-10-23) | a linear model's matrix-exponential step | tests (one discrete `step_response`); GRO860 notes `continu.tex`, a commented candidate exercise; `docs/plans/estimation-and-state-feedback.md` (discrete Kalman on the exact discretization); GRO501 says "not a ZOH treatise" | mixed (no caller, a named direction) | none needed: no caller to reproduce | **amended:** do not design it out. Simplest: a function returning `(A_d, B_d)` (about 15 lines), or keep today's 26-line branch | ≈ 15 – 26 |
| 3f. `NativeSampledSystem` | 7a46d8a8b (2026-10-28) for the delayed MPC law; orphaned by the one MPC architecture (3233c4a09, 2026-10-29); its signature ruled 2026-11-11 | the delayed predictive controller | none (tests only); the noise blocks and `GaussianPolicy` take `sample_period=` without it | accretion | none needed: no caller | confirmed drop; yours to confirm, since you ruled its signature | −72 |
| 4a. Live objects' `params` as plain dicts | `ParamTree` and descriptors (shared-parameters series, 2026-11-29; plan `shared-parameters.md` from history); "an assignment declares numbers" (2026-12-01) | assignment writes in place, so a part another object holds stays current | one workbench file reassigns `car.params`; jaxnet's `NetStep` assigns `self.params = net.params` and its docstring promises "its params the net's own", but today it gets a copy | accretion if the 2026-12-01 ruling is reversed; otherwise the ruling's | read: the descriptors' only job is in-place assignment | **amended:** plain attributes, with sharing by building on a dict or an item write. This reverses the 2026-12-01 ruling, so it is your decision. | descriptors −75 |
| 4b. The tool tree holds a shared part once | the same series; DESIGN, parameters rule 2 | three defects: an edit at one path, `jax.grad` half, a family on one block | the planning problem (plant inside a field limit, a track read by a law, a cost and a set); workbench's MPC "seven friction ports"; tests | **real reason** (defects plus a ruling) | `test_shared_part.py` on core A: edit gives ẍ = −3 (should be −4); grad −1 and −1 (total −2); family x(1) = [0.339, −0.161] (should be [0.540, −0.416]). A 30-line once/spread restores −2 and −4 | **amended:** keep the invariant. Simplest: the pytree registration (65 lines today), a split-tree refusal (≈ 25) and the path helpers | ≈ 130 – 150 (today `params.py` 510) |
| 4c. The path helpers (`lookup`, `with_leaf`, `checked`) | the same series | name a number by path | `J.program(wrt=["plant.k"])`; workbench (4 files); tests | real reason | none needed | confirmed (b), in core | in 4b |
| 5. Where the running cost is integrated | c3ffd6731 (2026-10-28), the core-vision decision on the stage cost (2026-10-27) | `c_k = ∫ e^{−ρτ} g dτ` beside the state with the same scheme, so one J serves the judge, value iteration and the learners, in one plant evaluation per step | the judge, value iteration, RL; nothing outside the library calls the internals | mixed (the math is ruled; the six functions are accretion) | `test_running_cost.py`: caller-side augmentation on core B gives 5.485214380010873 against today's …876 (6.5e-16 relative), at the cost of 2 000 extra signal passes on 500 RK4 steps | **amended:** one `rate=` hook on core's one rollout, continuous and sampled (B's own prototype has `cost_rate=`), booked in core. The loop-block option (A) remains your choice about what the diagram shows. | ≈ 15 – 25 in core, nothing in the judge |

## 3. The proposals, one by one

### 3.1 One compiled evaluator for every kind of system (item 1)

**The history.**
- Before the evaluator fold of 2026-10-24 there were ten `Numpy*`/`Jax*` classes. The fold made each method one body on the array module (105cafc0b), and R12 (38554404e) made it "one body per evaluator method, compiled once on JAX".
- The present `CompiledMethod` and `CompiledCall` (152 physical lines) came with "Compile once" on 2026-10-28.
- Its plan (`docs/plans/compile-once.md`, read at 7ec39d674) quotes your ask: "frozen parameters, or parameters as arguments for a parametric computation, each as fast as if hard-coded, behind the one method entry; `jit` at the right place on every pipeline".
- Its audit measured "`pe.evaluate(p)` with a leaf as `9.0`, `np.float64(9.0)` or `10`: 1 compile each (4–5 s)".
- Its contract C1 makes `params=None` the frozen form, the values constants of the trace, "unless a leaf is large (over 1 000 elements: network weights)".
- The same plan records that the frozen forms at the problem and program layers "are not built: the benchmark measured none faster". The compile cache it added was removed the next day (b06688a2b, R168).

**The test** (`test_compile_forms.py`). Seven calls of a pendulum's `f` with the same values in different Python types:

| Side | Traces in 7 calls |
| --- | ---: |
| today | 2 (the frozen form, then the parametric one) |
| core B's prototype, bare `jax.jit` | 6: the defect the audit found, back |
| core B behind a ten-line boundary (each leaf to the snapshot's dtype and shape, `t` to `np.float64`) | 1 |

Per call from Python, warm, median of 7 × 2 000:

| Side | Per call |
| --- | ---: |
| today, frozen form | 18.8 µs |
| the boundary with the snapshot put on the device once | 18.8 µs |
| today, given a NumPy tree | 59.0 µs |
| the boundary, given a NumPy tree | 44.8 µs |

So the frozen form buys nothing measurable at this level, and the large-leaf branch only exists to protect the frozen form.

**The verdict.**
- The real reason is the canonical boundary: about 10 lines, applied once at the jitted entry.
- Today's 81 lines of descriptor and per-method jitting are accretion, and so are the frozen form and the large-leaf check.
- NumPy speed (`test_numpy_speed.py`, `lqr(CartPole) @ CartPole` and `PID @ Pendulum`):
  - today: 27 to 44 µs and 66 to 71 µs per call (two runs);
  - core A: 37 to 58 µs and 86 to 90 µs;
  - core B: 48 to 53 µs and 106 to 128 µs;
  - all agree with today to 0.
- The harness (`Foreign`, `Hosted`) adds a layer, so this is an upper bound. The compile-once work had made the NumPy evaluator "back to main's speed" by writing its buffers in place: the single `Compiled` class must keep that budget on the Basic tier.
- The rollout families answer DESIGN's parameters rule 4 (one run axis) and are met by `vmap` over that axis.
- The 25 methods other areas reach into are, as round 1 said, the sign of a missing small surface.

**The callers to rewrite**, beyond round 1's list:
- jaxnet: `compute_internal_signals_dict`, and `rollout(x0, None, 0.0, dt, params, n_steps=5)` under `grad` in `tests/test_flying.py`;
- the teaching scripts' `evaluator.step(..., dt=)` and `rollout(..., hold="linear")`.

### 3.2 The interpreted reference evaluation (item 2)

**The history.** `DiagramSystem.f` calls itself "the interpreted reference implementation; `compile` produces the fast equivalent". RULES 1.5 asks to "guard compile-versus-reference parity".

**What round 1 missed.** The plan builds one `StateOperation(f_func=sys.f)` per subsystem (`plan.py`, line 283). For a nested diagram added with `add_subsystem`, `sys.f` is that interpreted `f`, and its outputs are the interpreted `compute_subsystem_output_port`. `flatten=` defaults to `False`, and only tests pass `True`.

**The test** (`test_nested_reference.py`), on a pendulum inside a diagram inside a diagram:

| Run | Interpreted `f` calls | `get_local_input` calls |
| --- | ---: | ---: |
| 100 `ev.f` calls | 100 | 200 |
| a 1 s RK4 run at `dt = 0.01` | 400 | 800 |

On NumPy, 2 000 calls take 107.8 ms against 46.5 ms flattened (median of 5). Under JAX it is traced once, so the cost there is only at trace time.

**The verdict.**
- Confirmed: drop it. The reason it exists is a parity oracle that became a run path.
- The cut needs the compile to walk nested diagrams by path. Both prototypes do. Core A carried jaxnet's nested plant diagram to 2.1e-14 (§3.3).
- The drop takes `flatten=` and its parameter remap with it.
- RULES 1.5 should read "parity against hand-written `f`s of known diagrams". Option (b), "test-only", would move a run path into tests, not keep a test helper.
- `DiagramSystem.f` should still exist and call the compile, as core A does, so a diagram is a leaf to any tool that only knows `f` (compositional closure).

### 3.3 The sampled loop (item 3)

**The history.**
- The loop's grammar (624dde7fb, 2026-10-29; consolidation plan §5, read at 8f8a30e44) split one `SampledSystem` that "served three meanings":
  - a law on the computer;
  - a plant simulated between samples (`discretize(sys, Δ, substeps=round(Δ / SIM_DT))` in every MPC demo);
  - a discrete-time model.
- The defects named: `pid % Δ` alone was integrated adaptively by the host runner, and a chain of two Euler blocks was refused.
- `kind="plant"` was to be "implementation … never by the user".

**What jaxnet shows.** It is the user the docstring rules out.

- `tests/test_solvers.py` builds `SampledSystem(plant, h, substeps=100, kind="plant")` inside a hand-wired `SampledDiagramSystem`. The clocked block is the FEM net's implicit step (`NetStep`, on its own clock), and the plant is a body and a cable.
- Today refuses the bare plant there:

  > `TypeError: DiagramSystem 'plant' has continuous states and cannot join a SampledDiagramSystem: put it on a clock …`

- `getting_started.ipynb` (cell 42) wires a clocked net with a controller through ports `p`, `v`, `f_loaded`.
- `femnet_tow.py` runs the whole towed rig as `discretize(rig, 0.1, solver="rk4", substeps=100)`, then `compute_rollout(u=)`. It integrates at 1 ms and records every 0.1 s, over 300 s of a net with a 1 ms time constant. jaxnet commit 7407a03 moved to this from `kind="plant"`, bit for bit.

**The test** (`test_jaxnet_sampled.py`). Core A's prototype, with no `kind` and no wrapper (the net as `SampledSystem(Foreign(NetStep), 0.1)`, the plant a nested prototype diagram, 50 ticks of 100 RK4 substeps), against today's wrapped run:
- net positions equal to 3.3e-16, full state to 2.1e-14;
- 9.5 s on NumPy against 4.2 s today on JAX.

Core B's `SampledDiagramSystem(controller, plant)` reads only `y`, `e` and `x` into the controller and requires a plant input `u` (`plant_input_slice` raises `KeyError`), so it cannot express either jaxnet loop.

**The verdict, part by part:**
- **Plant integrated inside the tick, no wrapper, no `kind=`:** confirmed. It also closes today's gap, where a hand-wired loop cannot hold a bare plant.
- **The shape:** core A's general wiring, not core B's `@`-only class.
- **`discretize`:** keeps `substeps=`, and a clocked continuous block is stepped by its own solver and substeps. Core A's `tick` Euler-steps every clocked continuous block, which would make `femnet_tow`'s 0.1 s step on a 1 ms net blow up. I read this from the code and did not run the trawl.
- **Multi-rate (b):** confirmed.
- **`NativeSampledSystem`:** accretion, built for `DelayedPredictiveController` and orphaned when the MPC became one box of pure blocks the next day. Since you ruled its signature (2026-11-11), you confirm the drop.
- **The exact hold:** has no caller, but the GRO860 notes' candidate exercise (exact ZOH against Euler on the double integrator) and the estimation plan's discrete Kalman both name it. Keep it as a 15-line `(A_d, B_d)` function, or today's 26-line branch; do not design it out.

### 3.4 Parameters as plain dicts (item 4)

**The history.** `docs/plans/shared-parameters.md` (deleted 2026-12-02; read at 3cc83f77f):

> A part can be held by two objects of one problem: a car that is the plant and the system of an `OutputField` limit; a body mounted on the plant; a track a path-following law, a cost and a corridor set all read … an edit at the plant left the limit at the old value, `jax.grad` gave 0 at the plant for a true 4.5, a law on the plant drew the plant and not the limit, and the workbench MPC needed seven friction ports for one estimate.

- You ruled "one dict at every path" on 2026-11-29, after three designs were built (merged, pruned tree, one dict).
- On 2026-12-01 you ruled "an assignment declares numbers, never structure".
- DESIGN's parameters rules 2 and 3 carry both rulings.

Round 1's two readings both miss this reason: "mostly there so a planning problem can hold the same plant at two places" (reviewer A) and "because diagrams held on to their subsystems' dicts" (reviewer B).

**The test** (`test_shared_part.py`), with the repository's own test case `SpringLaw(spring) @ SpringCart(spring)` (`ẍ = u − k x`, `u = −k x`) on core A's prototype:

| Check | Expected | Core A, plain dicts |
| --- | --- | --- |
| The live tree | one dict at both paths | holds it |
| The compiled tree | one dict at both paths | split (its JAX snapshot is a `tree_map`) |
| An edit at `plant.spring.k = 2` | ẍ = −4 | ẍ = −3 |
| `jax.grad` | total −2, read at either path | −1 at each path |
| A `vmap` family over k, x(1) | [0.540, −0.416] | [0.339, −0.161] |

A 30-line `once`/`spread` boundary restores −2 at both paths and −4.

**The verdict, part by part:**
- **The invariant** (a shared part is one number in every tool's tree) is a real reason and must be kept. Its simplest shape is today's pytree registration, which walks a shared dict once (65 code lines), plus the split-tree refusal and the path helpers: about 130 to 150 code lines against `params.py`'s 510.
- **Plain dicts on the objects:** confirmed.
- **The descriptors** (`own_params`, `DelegatedParams`, `held_params`, write-in-place; about 75 lines) exist only to make `obj.params = {...}` write into the dict already held. They are accretion if you reverse the 2026-12-01 ruling to "an assignment rebinds; two objects share by being built on one dict or by an item write".
  - jaxnet's `NetStep` (`self.params = net.params`, documented as "its params are the net's own") expects exactly that, and today silently gets a copy: an edit at the net no longer reaches the law. I checked this; no jaxnet run is wrong today, because its edits come before construction.
  - One workbench file reassigns `car.params`.
- **The path helpers** (option (b)) are confirmed: `J.program(wrt=["plant.k"])` and workbench's four files.

### 3.5 Where the running cost is integrated (item 5)

**The history.** The core-vision decision on the stage cost (R142, 2026-10-27; `docs/reviews/2026-10-27-core-vision-decisions.md` at a3ccb7f64) says:

> `c_k` is integrated with the state inside the step (one plant evaluation per step), not by a post-pass … `c_k = ∫₀^dt e^{−ρτ} g dτ`, so `c_k` does not depend on `k` and value iteration's backup `c + γ J'` reads it as is.

It landed as c3ffd6731 and moved the judge's J by 0.15 %, re-pinned. The math is ruled; the location is not.

**The test** (`test_running_cost.py`), `PID @ Pendulum`, continuous, 5 s at `dt = 0.01`:
- today's J: 5.485214380010876;
- core B's compiled loop with the cost carried by the caller in `ż = [f; g]`: 5.485214380010873, 6.5e-16 relative;
- but the plant's input comes from a second `signals` pass: 2 000 extra passes on 500 RK4 steps.

Core B's own prototype integrates the cost through a `cost_rate=` argument on core's `sampled_rollout`, not on the judge's side. Reviewer A's loop block gave today's cost bit for bit (round 1).

**The verdict.**
- The six functions across four modules are accretion.
- The R142 requirement of one pass is real.
- The simplest location that keeps it: one `rate=` hook on core's one rollout, continuous and sampled, about 15 to 25 lines, booked in core.
- A's block is the alternative if you want the cost on the diagram and in `traj.of` (check-1's flag).

## 4. What I could not verify

- **jaxnet's towed trawl (`femnet_tow`)** on either prototype. The Euler-only stepping of a clocked continuous block is read from core A's `compile.py`, not run.
- **Core B's prototype on jaxnet's loops.** I read that its design cannot express them and did not try a port.
- **Large parameter leaves.** The cost of compiling a large leaf as a constant (the reason for the large-leaf branch) was not measured. Since the simpler shape never embeds constants, it does not arise.
- **NumPy speed** is measured through the prototypes' harnesses, on 4 shared cores, median of 7. Run to run it moved by up to 1.6 times on the same side. The figures in §3.1 are the observed ranges over two runs.
- **The shared-part boundary** (`once`/`spread`) is a 30-line test helper, not a design. Calling `jax.grad(J)(J.params)` directly on a plain dict with a shared part still needs either the pytree registration or a refusal.
- **Multi-rate on core A's prototype** (one clock only: the minimum period) and the exact hold were not run.
- **Not checked for items 1 to 5:** jaxnet's notebook end to end, and the workbench files.

