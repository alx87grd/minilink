<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Round 3, stage C1: the integrated prototype's spine

## In plain words

The round-2 picks for the core, the simulation and the judge (`evaluate`, `compare`, `J(p)`) now
sit in one package, `cleanroom/integrated/`. A script runs on that package unchanged: an
activation module redirects minilink's core, simulation and judge modules to the prototype. Every
other part of minilink is today's, running on the prototype's base classes. Those other parts are
listed in `cleanroom/integrated/BORROWED.md` for the later stages to replace.

What the run shows:

- **The pieces fit.** Of the 31 example scripts and course notebooks that run on today's
  `dev-alex`, 26 run on the integrated prototype. Their numbers are today's, byte for byte or
  within the stated tolerance. Some numbers move only where a round-2 pick changes them on
  purpose:
  - the `eps` rule changes one GRO501 notebook's linear model;
  - the live physics step changes the games, and moves them closer to an exact RK4 run.

  The judge reproduces two flagships exactly:
  - the LQG Monte Carlo of `cartpole_lqg`: 200 runs, objective 8.852, std 0.6224;
  - the gradient tuning of `pendulum_pid_autotuning`: `J`, `jax.grad J` and the tuned gains.
- **Five cases fail, all on planner and MPC code** that still calls today's internal evaluator
  methods: four MPC or MPPI cases and the planner comparison. Porting them is stage C2's work.
- **Three cases fail on both sides**, for the environment (`stable_baselines3` and `torch` are
  not installed, and one notebook is an exercise stub).
- **The size.** The prototype is 2,017 code lines (recounted). The today's code it replaces is:
  - core: 3,998;
  - simulation: 1,563;
  - judge: 840.
- **One large debt.** Round 1's two diagram prototypes do not carry the surface round 2 put
  back:
  - `closed_loop` with its disturbance and noise `Sum` blocks, `observer=` and `filter=`;
  - `expose` and `autowire`;
  - boundary outputs of nested boxes.

  So the integrated diagram sits on today's wiring layer (1,689 code lines). It replaces only how
  a diagram is evaluated: through the one compile, with no interpreted path.
- **Every amendment checked holds.** Each of round 2's amendments that I tested on the prototype
  holds:
  - the shared part held once;
  - the canonical boundary;
  - the nested diagram walked by path;
  - the plant integrated inside the tick;
  - the no-state branch;
  - `substeps` and the exact hold.

  Multi-rate loops were not built; a loop with two clock periods is refused.

Every number below is marked: **M** measured (I ran it, how is stated), **R** recounted with
check-1's counter (`cleanroom/check-1/count.py`), **E** estimate.

## 1. What was built

`cleanroom/integrated/integrated/`, code lines R (`round3/integrate-spine/lines.txt`):

| Module | Code lines | What it is | Starts from |
| --- | ---: | --- | --- |
| `core/system.py` | 276 | The page (today's surface: ports, `params`, `x0`, `solver_info`, drawing hooks), with `params` a plain attribute. The state is always readable as the port `x`; `expose_state=True` warns. Output dependencies default by the system's kind. Verbs are one section of delegations per kind (`System`, `DynamicSystem`, `StepSystem`), keywords written out. | core B's page, round 2 picks 4a, 7, 8 |
| `core/diagram.py` | 90 | `DiagramSystem`, `StepDiagramSystem`, `SampledDiagramSystem`: one wiring, read off one compile (`f`, `h`, exposed outputs, a block's input); the compile kept per wiring | core A's "one class, thin names"; round 2 core 2 (a) |
| `core/compile.py` | 609 | One `Compiled` class: `f`, `h`, `output`, `signal`, `step`, `rollout` with `rate=`, `jacobian`. Its plan walks nested diagrams by path. The sampled loop's tick integrates the plant inside each period. It keeps the canonical boundary and device snapshot on JAX, the shared part held once (pruned tree, spread inside, split tree refused), and gate 1 (feedthrough probe, init guard). | core A's compile and tick; round 2 core 1, 2, 3a, 4b, 5 |
| `core/sampled.py`, `core/discrete.py` | 102 | `SampledSystem` (`block % h`), `discretize(solver=, substeps=)`, `exact_hold(A, B, h)`, the base period | round 2 core 3d, 3e |
| `core/linear.py` | 199 | `StateSpaceSystem` reading `params` or a subclass's `A(t, p)`; `LinearizedSystem` (ruling 11) with `deviation_model()`; the step pair | core B's class, round 2 core 6 (b) |
| `simulation/simulator.py` | 205 | `Simulator` with `scipy` only, `rk4` and `euler` on core's rollout, the no-state branch recording every output, the clocked run with each period's plant substeps kept, the tick run | simulation prototype; round 2 sim 2, 3, 5, 9 |
| `simulation/realtime.py` | 120 | The live session at the plant's automatic step. It keeps `renderer=None`, `input=None`, `tf=`, `sim_dt=`, `output=` and `camera_axes`; it drops `sync=` and `max_steps`. | simulation prototype; round 2 sim 10 and defect 4 |
| `judge.py` | 251 | `ProblemEvaluator`: `params`, `realize`, `J(p)`, `evaluate`, `trajectory`, `program`. The running cost is integrated beside the state by core's `rate=` hook. Runs are batched by `vmap` on JAX. The problem's disturbance sources and per-trial seeds are as today's. | trajopt prototype's judge; round 2 core 5 |
| `activate.py` | 146 | The import finder (`ALIASES`) and the function patches (`PATCHES`) | new |

The scoring formula (`score_run`) and the `Evaluation` record are today's, unchanged
(`planning/evaluation.py`, 274 code lines R).

### The activation, and how honest it is

`activate.install()` aliases 12 module names. The 13th entry, `analysis.linearization`, is
patched, not aliased.

The patches, each one function inside a borrowed module:
- `on_the_loop_clock`: the plant is not wrapped as `SampledSystem(kind="plant")`;
- `check_measurement`: a controller reading `x` closes on the plant's state;
- `feedthrough_inputs`: the implicit state port breaks a feedthrough path;
- `algebra_of`: a clocked operand beside a continuous plant makes the sampled loop;
- the analysis `jacobian`: from the one compile;
- `linearize`: the `eps` rule.

The harness (`run_case.py`) wraps today's plan builders and evaluator classes and records any
call. In the final sweep, none of the 34 integrated runs used today's compile (M).

## 2. The sweep

Cases: the 15 example scripts (10 flagships after the clean-up, plus the 4 games and
`drone_learns_to_fly_with_PPO`) and the 19 notebooks on the two course lists, teaching read at
`origin/dev-alex` (e5dbe80).

Method:
- Each case runs unchanged, headless (`MINILINK_HEADLESS=1`, `MPLBACKEND=Agg`,
  `SDL_VIDEODRIVER=dummy`), seeded (`np.random.seed(0)`, `random.seed(0)`), two at a time.
- A live session runs with `renderer=None`, `input=None`, `tf=2 s`.
- The fingerprint is every number left in the namespace (arrays, scalars, trajectories, a
  system's last run) and every number printed, with wall-clock lines dropped.
- Tolerance: `|gap| ≤ 1e-6 · max|today| + 1e-9`.
- One run per side (M).

### The cases

| Case | dev-alex | Integrated | Numbers (identical / within / differ) | Printed numbers | Note |
| --- | --- | --- | --- | --- | --- |
| `cartpole_lqg` | ok | ok | 18 / 1 / 0 | 131 identical | Monte Carlo objective 8.852, std 0.6224, both |
| `pendulum_classical_control` | ok | ok | 12 / 4 / 0 | 44 vs 42 | the model printout drops `x (2)` (`expose_state` gone); `gm` is a numerical zero, 1.6e-13 against 3.4e-13 |
| `pendulum_pid_autotuning` | ok | ok | 5 / 0 / 0 | identical but for key order | `J`, the gradient and the tuned gains identical; `jax.grad`'s dict comes back with sorted keys |
| `robot_arm_impedance` | ok | ok | 13 / 0 / 0 | — | |
| `game_cartpole` | ok | ok | 4 / 1 / 1 | — | the live physics step, §3 |
| `game_offroad` | ok | ok | 4 / 1 / 1 | — | the live physics step: 0.40 relative |
| `game_udes_racecar` | ok | ok | 2 / 1 / 0 | — | |
| `game_ur5_setpoint` | ok | ok | 4 / 2 / 0 | verbose panel differs | |
| `cartpole_swingup_trajopt` | ok | ok | 12 / 0 / 0 | — | borrowed planner on the spine |
| `pendulum_value_iteration` | ok | ok | 8 / 0 / 0 | identical but for timings | borrowed planner |
| `drone_learns_to_fly_with_PPO` | ok | ok | 5 / 0 / 0 | 2 differ at 8e-16 | borrowed planner |
| `pendulum_compare_planner` | ok | **failed** | — | — | RRT's extender calls today's positional `rollout` (C2) |
| `pendulum_mpc_autotuning` | ok | **failed** | — | — | MPC imports `plant_run_of` (C2) |
| `racecar_dynamic_mpc` | ok | **failed** | — | — | same |
| `racecar_kinematic_mppi` | ok | **failed** | — | — | same |
| GRO501 `ode_simulation` | ok | ok | 13 / 0 / 0 | — | |
| GRO501 `numpy_state_space` | ok | ok | 46 / 0 / 0 | 167 identical | |
| GRO501 `cartpole_static_controller` | ok | ok | 6 / 0 / 0 | — | |
| GRO501 `cartpole_dynamic_controller` | ok | ok | 5 / 1 / 0 | 2 differ (7.7e-5) | `eps=0.01` now means finite differences: `A[2,1]` 0.98092 against 0.981; the trajectory moves 7.9e-7 (the pick) |
| GRO501 `siso_transfer_function_analysis` | ok | ok | 13 / 0 / 0 | — | |
| GRO860 `sgd_line` | ok | ok | 13 / 0 / 0 | — | |
| GRO860 `cartpole_lqr` | ok | ok | 37 / 0 / 0 | 62 identical | |
| GRO860 `racecar_toward_mpc` | ok | **failed** | — | — | MPC imports (C2) |
| GRO860, the 6 DP notebooks | ok | ok | all identical or within 2.4e-13 | identical but for timings | borrowed planner on the spine |
| GRO860 `drone_ppo` | ok | ok | 13 / 0 / 0 | 7 identical | |
| GRO860 `pendulum_value_iteration_vs_lqr_vs_rl` | ok | ok | 31 / 2 / 0 | identical but for timings | |
| GRO860 `gymnasium_interface` | failed | failed | — | — | `stable_baselines3` not installed |
| GRO860 `particle_gymnasium_sb3` | failed | failed | 10 / 0 / 0 | identical | "à compléter": an exercise stub |
| GRO860 `pendulum_value_iteration_vs_lqr_vs_ppo_sb3` | failed | failed | 10 / 0 / 0 | — | `torch` not installed |

Totals over the 34 cases (M): 367 numbers identical, 19 within tolerance, 2 differ (the two
games), 92 present only on today's side (the five failed cases).

### What the planner cases do and do not show

The planner and trajectory-optimization cases pass on the spine with today's planners borrowed.
That shows those planners already run on the integrated compile through its small surface. It
does not test round 2's planner picks; that is stage C2's work.

## 3. The live physics step

Round 2 keeps the plant's automatic step whatever the machine (defect 4, pick (a)). Today
calibrates the step from a probe frame.

The cart-pole game with no pilot, `tf = 2 s`, against RK4 at `dt = 1e-5 s`, largest error over
the 61 frames (M, `measure_live.out`):
- today: 3.8e-5;
- integrated: 2.4e-6.

The off-road car moves 0.40 relative between the two. I did not run a reference for it.

## 4. The amendments, checked on the prototype

`test_spine.py` (M, `test_spine.out`):

| Amendment (round 2) | Check | Result |
| --- | --- | --- |
| The shared part held once (core 4b) | `SpringLaw(spring) @ SpringCart(spring)` on JAX: `params` holds the part at one path; edited there, ẍ = −4; `jax.grad` gives −2; a `vmap` family over `k` matches cos(√(2k)) to 1e-6; a tree that splits the part is refused | pass |
| The canonical boundary (core 1) | seven calls of `f` with `9.0`, `np.float64`, `int`, a JAX scalar, a list, a float32 array: one trace | pass (1 trace) |
| The nested diagram walked by path (core 2) | `(PID @ Pendulum)` nested in a box: `f` equals the flat compile's | pass (gap 0) |
| The plant inside the tick (core 3a) | `(pid % 0.01) @ plant`, 50 ticks, against a hand loop (the law held, 10 RK4 substeps of the plant, one Euler step of the law) | pass (gap 0.0) |
| The no-state branch records every output (sim 5) | a static block's `y = sin t` | pass |
| `discretize(substeps=)` and the exact hold (core 3d, 3e) | 100 RK4 substeps against `exact_hold` | pass (3.9e-15) |
| Multi-rate (core 3b) | a loop with periods 0.01 and 0.03 | refused: **not built** |

Two defects were found in the prototype during the sweep and fixed:
- the JAX snapshot was created before double precision was enabled, so its numbers were
  float32;
- the device snapshot lost the sharing of a part two blocks hold.

## 5. Findings against the picks

1. **The round-1 diagram prototypes are not enough for the amended picks.**
   - Round 2 restores `closed_loop`'s `Sum` insertion, `observer=` and `filter=`, `expose`,
     `autowire` and nested boundary outputs.
   - Neither core prototype has them, and borrowed graphics reads today's connection table.
   - The spine therefore borrows today's wiring layer, 1,689 code lines (R), and replaces only its
     evaluation.
   - Round 2's middle-point core figure (≈4,330–4,890, E) assumes a diagram of about 300 lines.
     Writing the amended surface on the prototype's shape is still unmeasured.
   - The alternative to name: keep today's wiring layer, which is what the spine does now. It is
     about 1,400 lines more than round 1 assumed (E: 1,689 against ≈300).
2. **Plain parameter dicts reorder a gradient's keys.** `jax.grad` of a plain-dict tree comes
   back with sorted keys. Today's `ParamTree` keeps the insertion order. This is only a display
   difference (`pendulum_pid_autotuning` prints `{'Kd', 'Ki', 'Kp', …}`). Round 2's pick 4a (plain
   attributes) carries it.
3. **The `eps` pick (b) reaches further than one notebook.** "A given `eps` means finite
   differences" only works if the analysis and design verbs stop passing their own `eps=1e-6`
   default:
   - `controllability`, `design_model`, `lqr`, `kalman` and the others do pass it today;
   - left as they are, every design would silently become finite differences.

   The spine sets those defaults to `None` (`activate.EPS_DEFAULTS`, six modules). With that, the
   only number that moves is the GRO501 notebook that passes `eps=0.01`.
4. **Today's evaluator surface leaks into planners.** The failures name stage C2's port list:
   - `plant_run_of`, `samples_per_period`, `with_plant_steps`;
   - the positional `rollout(x0, u_seq, t0, dt, params, …)`.
5. **Speed, indicative only** (single cold runs, not alternated):

   | Case | Integrated | Today |
   | --- | ---: | ---: |
   | Swing-up | 21–24 s | 12 s |
   | `cartpole_lqr` | 28 s | 18 s |
   | PPO drone | 82 s | 50 s |

   Most other cases are equal or faster; the games are 3 to 4 times faster, which suits the
   headless run. Stage D should measure these.

## 6. What I could not verify

- jaxnet's demos and tests, the workbench prototypes, the 18 tutorials: not run (stage C3's
  sweep).
- Runs with JAX blocked (the Basic tier).
- Whether the graphics output is right. The plotting and animation calls ran headless on today's
  borrowed graphics, but nothing compared what they drew.
- `J.trajectory` of the PID case directly: today's returns JAX arrays the fingerprint skips. Its
  numbers are covered by the printed `J.evaluate` lines, which are identical.
- The off-road game against a reference.
- The integrated live session's pilot with a real keyboard: only `input=None` was run.

## 7. Files

All on `claude/cleanroom-run`:

- `cleanroom/integrated/integrated/`: the package.
- `cleanroom/integrated/BORROWED.md`: what is borrowed, patched, and not built, and which stage
  replaces each piece.
- `cleanroom/round3/integrate-spine/`:
  - `run_case.py`, `sweep.sh`, `compare_runs.py`: the harness;
  - `cases.txt`, `cases_examples.txt`, `cases_retry.txt`, `cases_one.txt`: the case lists;
  - `runs/today/`, `runs/integrated/`: one JSON and one log per case. The `.npz` trajectories are
    kept out of git (59 MB); `sweep.sh` regenerates them;
  - `comparison.txt`, `comparison.tsv`: the comparison;
  - `test_spine.py`, `test_spine.out`, `test_spine.json`: the amendment checks;
  - `measure_live.py`, `measure_live.out`: the live session against RK4;
  - `lines.txt`: the line counts;
  - `JOURNAL.md`.

I read the new mathematics beside `planning/dynamic_programming/dp.py`: the RK4 and Euler steps,
the zero-order hold, the linear models' `f` and `h`, the running-cost rate and the tick. Each names
its numbers, states its equation in a comment, then returns.

