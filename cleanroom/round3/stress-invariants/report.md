<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Round 3, stage D1: the invariants and the numerics

**What this is:** the integrated prototype (`cleanroom/integrated/`, the round-2 picks joined by stages C1 to C3), tested against the five contract invariants of CONSTITUTION §2. It is also tested against the numerical checks the round-3 plan names: every float parameter's gradient, batches against loops, a part shared at two paths, the retraces a student's number types cost, and every defect the round-2 synthesis names. Each check runs on today's `dev-alex` library and on the prototype, so each failure can be pinned on the prototype, on today, or on both.

**Where it sits:** stage D1 of round 3 (`docs/plans/cleanroom-round3.md`), after the integration (C1 to C3) and beside the speed stage (D2). Nothing in the library changed.

**Marks:** M = measured (I ran it; the command is in the file's docstring), R = recounted, E = estimate. Every number below is M unless marked.

**Files:** `cleanroom/round3/stress-invariants/` on `claude/cleanroom-run`: the scripts, with their `.out` and `.json` beside them, and the journal. The textbook check against `dp.py` does not apply: I wrote no library mathematics, only tests.

---

## 1. In plain words

**The picks hold. The prototype has ten defects of its own, and five of them break an invariant (items 1, 4, 5, 6 and 10 below).** None of the failures argues for keeping a piece that round 2 drops. Each is a place where the integrated code does not yet do what its own pick promises, and each has a small fix, named in §3.

What holds, on the prototype as on today:

- **Every object is a System.** This covers 76 objects of the requirements: 50 plants, the blocks, the laws, the loops, the clocked views and a linearized model. The step algebra closes beside the continuous one.
- **The equation paths are pure.**
  - Every plant's `f` and outputs, the blocks, the sets, the costs and the Gaussian give the same bits on every call, and move no argument or attribute.
  - Every plant's jitted `f` equals its NumPy `f` to 3e-15 (relative).
- **Compositional closure.** Each of these gives the hand-written equation, with gap 0 on NumPy and at most 8.9e-16 on JAX:
  - `>>`, `+` and `feedback`;
  - `@` with the error junction, with a plant box, and with `closed_loop`'s `Sum` insertion;
  - a two-level nested diagram;
  - a sampled loop `(law % Δ) @ plant`.
- **The continuous contract.**
  - Every plant's `f` is a rate, with no step and no tick.
  - A clock applied from outside leaves the block's `f` bit-identical.
  - The composite's `f` is the rate its step integrates: RK4's difference quotient converges at order 1, with a ratio of 9.99 per decade, on both sides.
- **Gradients.**
  - 832 float leaves of 62 systems: every plant, the blocks, the laws and five loops.
  - On every leaf, `jax.grad` through the compile equals the central difference, on both sides; through a 200-step rollout too.
  - No leaf is read from `self` instead of `params`.
- **Batches.** `vmap` of every plant's `f` equals the loop to 5.5e-15. `vmap` of a closed loop's rollout over 8 starts and over 8 gains equals the loop exactly.
- **The shared spring** (the 2026-11-29 cases):
  - an edit at one path reaches both readers (ẍ = −4);
  - the gradient is the total (−2);
  - a family moves both blocks;
  - a split given as plain dicts is refused at the compile.
- **JAX blocked (JAX made absent).**
  - The same 19 of the 34 examples and course notebooks run on both sides.
  - The other 15 ask for JAX by name (12), or miss `stable_baselines3`, `torch` or an exercise (3).
  - On the prototype, every JAX-absent run gives the numbers of its run with JAX: identical, or within 4e-11.
  - Today's live off-road game does not: relative gap 3.4, because today's physics step is calibrated per machine (round 2's defect 4).
- **Round 2's §5.1 defects.** Six checks have today's code as the ruled-out pick: the swing-up infeasible at 100 iterations, `eps` ignored, the automatic RK4 on JAX, the Riccati hold, `control_cost=`, and the minimal-realization crash. Today fails all six; the prototype passes five.

What fails on the prototype (each a defect of the integrated code, not of the pick):

1. **A family over a shared number given at its second path is silently ignored under JAX.**
   - Inside `vmap`, the cart's spring given at `plant/spring/k` with values 1, 3 and 5 gives ẍ = −2, −2, −2.
   - `jax.grad` of a plain two-dict tree reports −2 at the law's path and 0 at the cart's.
   - Today refuses both. The prototype's split check skips traced values (`spread_checked`, `is_traced`).
   - This is the defect class round 2 kept the invariant for ("a family on one block", "half the gradient").
2. **The canonical boundary does not cover the parameter leaves.**
   - A Python float, an int or a `np.float32` written into the tree retraces `f`: 4 traces in 11 calls, where 1 is the floor. Today traces 3 times, and refuses a Python list `x` on JAX.
   - A rollout recompiles for every new number type of an edited gain: 16 traces in 9 runs (today 2).
   - Each recompile costs 220 to 320 ms on PID @ Pendulum (today none).
   - Round 2 kept "dtype and shape of each leaf"; the prototype casts `x`, `u` and `t` only.
3. **The JAX boundary costs about 200 µs a call.**
   - Today: 14 to 21 µs (two alternated runs, median of 7 × 300 calls).
   - The cause: three eager `jnp.asarray` calls at about 70 µs each.
   - Round 1's core B did the same boundary in 12 µs. This is a speed defect, for D2 to confirm.
4. **A compiled `discretize(loop)` integrates each block alone.**
   - PID @ Pendulum, discretized at 0.1 s with 100 RK4 substeps, ends 0.716 off the loop's RK4 at 1 ms after 1 s, through both `view.compile().step` and `compute_rollout`.
   - `view.step` is exact (gap 0), and today is exact on all three paths.
   - This reproduces stage C3's femnet drift on a pendulum.
5. **A cached compile goes stale when a block's `params` is rebound.** The round-2 pick says this is exactly how two objects stop sharing ("an assignment rebinds"). The diagram's `f` then raises "edit it once", where a fresh diagram gives ẍ = −4.
6. **A flow diagram built by hand accepts a tick law** (`add_subsystem(UnitDelay())` into a `DiagramSystem`). Its `f` silently returns zeros for the delay. Today refuses it at `add_subsystem` and names `block % dt @ plant`.
7. **`Compiled.step` on a continuous system returns `(x⁺, Δc)`**, not `x⁺`.
8. **The finite-horizon value iteration's cost-to-go reads stage 0 at every time.** It gives `J(x, 0.9) = 0.463904`, where today's staged table gives 0.275000. The law itself is right: `u(x, t)` equals today's at t = 0, 0.5, 0.95 and 2.
9. **The RRT and the trajectory optimization need a box `U`.** On a problem whose `U` is a level set of a power output, both fail with `AttributeError`, where today builds.
10. **Native `gd` and `adam` run only on JAX.** With JAX absent, a NumPy copy of `pendulum_mpc_autotuning.py` stops on `import jax` in the optimizer. Today stops earlier, for another reason: `adam` refuses its constrained program on NumPy.

Some pieces are not built in the prototype, so their checks fail for that reason alone:
- multi-rate loops (today matches the hand-written multi-rate loop exactly, gap 0);
- the minimal-realization fallback (pick (b)); both sides crash on a 276-state model with `LinAlgError`;
- `Simulator.last_debug`;
- the released key returning to the nominal input: the prototype borrows today's pilot, and the plane still falls to 0.40 m.

---

## 2. The checks, side by side

### 2.1 The five invariants (`test_invariants.py`)

Four runs: each side with JAX, and each side with JAX blocked (`--numpy-only`, `run_blocked.sh`, the brief's `sys.modules["jax"] = None`).
- With JAX: today 20 of 20, the prototype 16 of 20.
- With JAX blocked: today 16 of 16, the prototype 13 of 16, with the same three failures (2d, 3c, 4c′). These runs came before check 1d was added, and skip the JAX-only checks.

| Check | Today | Prototype |
| --- | --- | --- |
| 1a 76 objects of the requirements are Systems | PASS | PASS |
| 1b one `System` class under every object | PASS | PASS (`integrated.core.system`) |
| 1c the step algebra closed beside the continuous one (7 cases) | PASS | PASS |
| 1d a hand-built flow diagram refuses a tick law | PASS (refused at `add_subsystem`) | **FAIL**: accepted, `f = [0, 0]` |
| 2a every plant's `f` and outputs: same bits, no argument or attribute moved (50 plants) | PASS | PASS |
| 2b blocks, `BoxSet.margin`, `QuadraticCost.g/h`, `Gaussian.sample(key)` | PASS | PASS |
| 2c every plant jitted against NumPy | 3.1e-15 | 3.1e-15 |
| 2d a cached compile after a params rebind equals a fresh one | PASS (−6 both: today's in-place ruling) | **FAIL**: `ValueError` against −4 |
| 2e a cached compile after two blocks are made to share | PASS (−3) | PASS (−4) |
| 3a `>>`, `+`, `feedback`, `@`, plant box, `Sum` insertion, two-level nesting; NumPy | 0 | 0 |
| 3a the same on JAX | ≤ 8.9e-16 | ≤ 8.9e-16 |
| 3b `(law % 0.1) @ plant`, 100 ticks, 3 RK4 substeps a tick; NumPy, JAX | 0, 6.7e-16 | 0, 0 |
| 3c multi-rate (a 0.06 s source into a 0.02 s loop), 60 ticks | 0 | **not built** (`NotImplementedError`) |
| 4a every plant's `f(x, u, t, params)`, no step or tick | PASS | PASS |
| 4b a clock from outside leaves the block's `f` bit-identical | PASS | PASS |
| 4c the composite's `f` is the rate its step integrates | PASS (ratio 9.99) | PASS (ratio 9.99) |
| 4c′ `Compiled.step` on a continuous system returns `x⁺` | PASS | **FAIL**: a tuple |
| 4d scipy (its default tolerances) against RK4 at 1 ms | 1.1e-4 | 1.1e-4 |
| 4e a composite of continuous blocks is a continuous System | PASS | PASS (`kind = "continuous"`) |

One attribute moves on both sides and is excluded from the purity digest. A plant fills its time-constant hint (`own_solver_info`) the first time it is read. That is a memo of a solver hint, not an equation path.

### 2.2 Gradients (`test_grad.py`)

The setup:
- the quantity differentiated is `L(p) = wᵀ f(x, u, t; p) + Σ vᵀ y(x, u, t; p)` at a seeded point;
- every finite float leaf is checked, at most 12 elements a leaf;
- tolerance: |ad − fd| ≤ 1e-7 + 1e-5 · max(1, |fd|), with the finite-difference step 1e-6 · max(1, |p|).

| | Today | Prototype |
| --- | --- | --- |
| Systems | 62 | 62 |
| Float leaves checked | 832 | 832 |
| Leaves off the central difference | 0 | 0 |
| Leaves read from `self`, not from `params` | 0 | 0 |
| Rollout, PID @ Pendulum, 200 RK4 steps: worst error over tolerance | 5.0e-5 | 1.4e-5 |

The `self`-read probe edits the system's own `params` in place and calls the system with `params=None`. A leaf that moves that call, but not the call with the tree passed, would be invisible to `jit`, `grad` and a family. No leaf does.

Stage A2 counted 40 `self.` reads in the math. Those are field reads such as dimensions and geometry, not parameters; this probe does not see them, and they do not break the gradient.

### 2.3 Batches, the shared part, retraces (`test_batches.py`, `time_retrace.py`, `time_boundary.py`)

| Check | Today | Prototype |
| --- | --- | --- |
| `vmap` of every plant's `f` over 16 states vs a loop (relative) | 5.5e-15 | 5.5e-15 |
| `vmap` of a rollout over 8 starts / 8 gains vs a loop | 0 / 0 | 0 / 0 |
| Spring: edit at one path, ẍ (due −4) | −4 | −4 |
| Spring: the paths the tree names, gradient at each (due −2) | two paths, −2 at each | one path, −2 |
| Spring: family x(1) against cos √(2k) | 3.9e-12 | 3.9e-12 |
| Spring: a split given as plain dicts | refused | refused |
| **Spring: a family given at the cart's path inside `vmap`** | refused | **ẍ = −2, −2, −2 (ignored)** |
| **Spring: `grad` of a plain two-dict tree** | refused | **(−2, 0): the cart's path dropped** |
| `f`: traces in 11 calls of mixed number types (floor 1) | 3, and a Python list `x` refused (`TracerArrayConversionError`) | 4 (leaf edits as Python float, int, float32) |
| Rollout: traces in 9 runs | 2 | 16 (a recompile for each new number type of `Kp`) |
| One recompile, PID @ Pendulum, 500 steps (two alternated runs) | none happens | 221 to 318 ms |
| One `f` call on JAX, params `None` (two alternated runs, median of 7 × 300) | 14 to 21 µs | 197 to 210 µs |
| One `f` call on NumPy | 14 to 22 µs | 23 to 32 µs |

Today also has boundary defects: it retraces `f` for an int `t`, a float32 `x` and a Python-float leaf, and it refuses a Python list `x`. The prototype's boundary fixes these for `x`, `u` and `t`.

### 2.4 Today's shared-parameter unit tests on the prototype (`pytest/`)

`tests/unittest/test_shared_parameters.py` has 92 tests, all passing on today. I copied it with two changes: a `NativeSampledSystem` import that may be missing, and each tool built on its own. 68 tests fail on the prototype. By cause (the per-cause split is E; the total of 68 is M; the one-line reasons are in `pytest/test_shared_parameters_copy.integrated.lines.log`):

| Cause | Tests | What it is |
| --- | ---: | --- |
| The part shown once (its first path, `{}` at the others) instead of one dict at every path: `assert a is b`, the `ParamTree` type, a path helper naming the second path (`plant.spring has []`) | ≈ 15 | the pick's representation; a student who names the second path gets a `KeyError` |
| A split given as two dicts not refused (judge evaluator, every evaluator verb, a leaf's assignment, one number named twice, a number a law draws) | 9 | partly the pick (equal copies are accepted); under JAX transforms a real defect (§1, item 1) |
| `U` with no box (power limit): trajectory optimization and RRT | ≈ 10 | defect 9 |
| APIs the pick removes or the prototype does not carry (`build_kwargs`, `rollout_batch`, `merged`, `problem_at`, `edge_is_free`, `precompute_backend`, `Simulator.params`, `n_steps` required, `NativeSampledSystem`) | ≈ 17 | picks, or pieces not built |
| A problem's set numbers not in the planner's tree, or a stochastic planner's limits read off the law's mean | ≈ 12 | not traced further; open |
| Other assertions | ≈ 5 | not traced |

`test_diagrams.py` and `test_feedback_composition.py` all pass on today; 15 and 3 of their tests fail on the prototype.
- Most pin today's evaluator and facade classes or messages (picks).
- Two carry an invariant, and are in §2.1 (1d, the tick law in a flow diagram).
- One is a speed point: a selective signal reconstruction evaluates the controller 10,001 times, where today evaluates it 0 times.

### 2.5 The defects (`test_defects.py`, `probe_finite_horizon_law.py`, `round2_on_integrated/`)

| Defect (round-2 synthesis) | Ruled out | Today | Prototype |
| --- | --- | --- | --- |
| §5.1.1 swing-up at the default `maxiter` | today | FAIL: 100 iterations, infeasible, J 12.198 | PASS: 179, feasible, J 9.9735 |
| §5.1.3 `linearize(eps=0.1)` | today | FAIL: exact (eps ignored; 6.2e-3 from FD) | PASS: FD to 0 |
| §5.1.5 a 20,001-point grid on JAX vs NumPy | today | FAIL: 5.3e-4 apart (automatic RK4) | PASS: 0 |
| §5.1.7 `lqr_trajectory` on 41 knots vs the converged sweep | today | FAIL: 0.691 | PASS: 0.0136 |
| §5.1.8 `control_cost=` refused | today | FAIL: accepted | PASS |
| §5.1.10 the loop engine equals the table | (both keep) | PASS: 0 | PASS: 4.7e-10 |
| §5.1.11 `minimal=True` on 276 states | today | FAIL: `LinAlgError` | FAIL: pick (b) not built |
| §5.1.12 the released key | today | plane at 0.40 m | not built (today's pilot borrowed): 0.40 m |
| §5.1.4 the live game's physics step | today | the off-road car's run differs 3.4 (rel) between two runs | identical between two runs |
| core 3d `discretize(loop, substeps=100)` | (both keep) | PASS: 0 on three paths | **FAIL: 0.716** compiled |
| planners 2, the finite-horizon law | round 1 | PASS: J(x, 0) 0.463904, J(x, 0.9) 0.275 | law PASS; **cost-to-go FAIL**: 0.463904 at both |
| sim 4 `last_debug` | (keep) | PASS | not built |
| sim 10 headless live keywords | (keep) | PASS | PASS |
| control 12 Ackermann, poles (−10, −10) | round 1 | PASS: K = [100, 20] | PASS |
| round 3: RRT on a level-set `U` | — | PASS | **FAIL** |

Stage C2 measured §5.1.2 (open-loop scoring), §5.1.6 (VI edge cells) and §5.1.9 (RRT's cost) on the full examples and notebooks (C2's report). I did not re-run them.

I also ran round 2's own scripts with the prototype activated (`run_round2_integrated.sh`, 27 runs). 15 ran. Their printed results equal today's (B1's reruns), except where the prototype is meant to differ:
- `test_compile_forms` shows the retraces of §2.3 (np.float64 and int leaf edits, 1 trace each, today 0) and a JAX call of 194 µs (today 10.4 µs);
- `test_merge_rule_plant_box` prints `KeyError: 'x'` for the boundary-output read, where today prints the blocks.

The numbers of these are identical to today's:
- `test_running_cost`, `test_shared_part`, `test_linear_one_class` (the 6.27 rad case);
- `test_loop_disturbance_noise`, `test_mechanical_child`, `test_failure_switch`;
- `test_multiple_shooting`, `test_mppi_exit_rule`;
- the VI engines and the minimum-time grid.

The other 12 stop on a name the pick removes, or on a round-1 prototype name (`kind=`, `flatten=`, `scipy_stiff`, `port=`, `OperatingPoint`, `call_params`, multi-rate). They do not test the prototype; the checks above test their properties directly.

### 2.6 JAX blocked (`sweep_blocked.sh`, `compare_blocked.py`, `compare_runs_blocked.txt`)

For the sweeps, JAX was made absent with an import-path blocker (`blocked_finder/`). The brief's form, `sys.modules["jax"] = None` (`blocked/`), also breaks SciPy: its array-API helpers read a `None` entry as an imported JAX, and raise `AttributeError: 'NoneType' object has no attribute 'Array'` inside `scipy.linalg`. The first sweep attempt with that form is kept in `runs_blocked_none/`. The invariant tests (§2.1) ran under the brief's form; none of their paths reaches the affected SciPy helpers.

| | Today | Prototype |
| --- | --- | --- |
| Run with JAX absent (of 34) | 19 | 19 (the same) |
| Fail asking for JAX by name (`backend="jax"`, `import jax`, MPPI, PPO) | 12 | 12 |
| Fail for the environment | 3 | 3 |
| JAX-absent numbers against the side's own run with JAX | identical or within tolerance, except the live off-road car (rel 3.4) and one array of the UR5 game | identical, or within 4e-11 |

**The scripts that ask for JAX, asked for NumPy instead.** These are copies in `numpy_copies/` with `backend="jax"` turned to `"numpy"`, run with JAX absent (`cases_numpy.txt`, `compare_runs_numpy.txt`):

| Script | Today | Prototype |
| --- | --- | --- |
| `cartpole_lqg.py` (the 200-run Monte Carlo) | runs, 172 s; within 2.8e-10 of its JAX run | runs, 155 s; within 2.8e-10 |
| `game_cartpole.py` | runs | runs |
| `cartpole_swingup_trajopt.py` | runs, 25 s | runs, 58 s |
| `racecar_dynamic_mpc.py` | runs, 669 s | runs, 878 s |
| GRO860 `cartpole_lqr.ipynb` | runs, 30 s | runs, 62 s |
| `pendulum_mpc_autotuning.py` | fails: `adam` refuses a constrained program on NumPy | fails: native `gd`/`adam` import JAX (`native_descent`) |
| GRO501 `racecar_lqr_to_mpc.ipynb` | fails at its MPPI cell (JAX-only), 465 s | times out at 1,500 s before the MPPI cell (the MPC drawn by re-solving each frame, C3's pick) |

On both sides, the numbers of these NumPy runs differ from the JAX runs in the same places: a plan's inputs by 2.4e-2 relative, and the racecar's run by 4.7e-2 today and 1.1e-1 on the prototype. The cause is finite differences against exact derivatives in an optimizer, not the invariant. MPPI and PPO are JAX-only on both sides. Wall times are single runs with two jobs on the machine, so they are indicative only.

So invariant 5 holds as well on the prototype as today, with one regression: the prototype's native descent (`gd`, `adam`) has no NumPy path, although round 2 keeps it at every point for `pendulum_mpc_autotuning`.

---

## 3. What to change in the prototype, and what it means for the picks

| # | Defect | Fix (E: lines) | Pick affected |
| --- | --- | --- | --- |
| 1 | split under JAX transforms read at one path | refuse a traced value given at an alias path, as today does (≈ 5) | none: it restores round 2's own refusal |
| 2 | parameter leaves not canonical | cast each leaf to the snapshot's dtype and shape at the boundary (≈ 10) | none: round 2 named it |
| 3 | 200 µs boundary | cast with NumPy outside the jitted call, or inside it (≈ 5) | none |
| 4 | compiled `discretize(diagram)` integrates blocks apart | a sampled view of a continuous box flattens to flowing leaves integrated jointly (C3's fix) | none |
| 5 | stale compile after a rebind | key the cache on the identity of every block's `params` dicts (≈ 3) | 4(ii)(a) needs it to be safe |
| 6 | tick law accepted in a flow diagram | refuse at `add_subsystem`, as today (≈ 5) | none |
| 7 | continuous `step` returns a tuple | return `x⁺` (1) | none |
| 8 | finite-horizon cost-to-go | a `Field` of `(x, t)` over the stage tables (≈ 10) | none |
| 9 | RRT and trajopt need a box `U` | read the set's box where it has one, the plant's input box else (≈ 5) | none |
| 10 | native descent JAX-only | central differences of `J` on NumPy (≈ 10) | none: round 2 keeps `gd`, `adam` at every point |

None of these fixes reverses a round-2 pick. One pick changes how it reads: **parameters 4(ii)(a)** (an assignment rebinds) works only with defect 5 fixed. With defect 1 fixed, a student who writes a tree with both paths gets a refusal instead of a silent half-family.

One question is the maintainer's. The pick shows the shared part once (at its first path, `{}` at the others); about 15 of today's shared-parameter tests disagree with that representation. Should the tree show the part at every path (today) or once (the prototype)?

---

## 4. What I could not verify

- **Multi-rate, the host seam, `last_debug`, the released key and the minimal fallback** are not built in the prototype; their checks only show the gap.
- **The 68 shared-parameter failures** are classified from their one-line reasons, not traced one by one. About 12 are open: a problem's set numbers in the planner's tree, and a stochastic planner's limits.
- **Speed:** the boundary and retrace timings are two alternated runs on this shared 4-core machine. Stage D2 owns speed.
- **jaxnet and workbench** were not run under these checks (stage C3 ran them).
- **Purity under every input:** the purity checks call each equation at two seeded points. A hidden state that shows only on a path those points do not reach would not show.
- **A plant that does not build with defaults:** `KinematicManipulator` (it needs `dof` and `task_dim`) is outside every catalog-wide check; the other 50 plants are in.

