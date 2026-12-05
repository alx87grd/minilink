<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Simulation: the clean-room report

**What it is:** the clean-room review of `minilink/simulation/`: the continuous simulator, its solver backends, the runners for systems without state and for sampled loops, and the live game mode. It covers steps 4 to 6 of PLAN.md §3. The design came first (`cleanroom/simulation/design.md`). A prototype (`cleanroom/simulation/prototype/`) was then run on nine requirement scripts (`run_requirements.py`, `results.txt`). Only after that was today's code opened. Nothing in the library changed.

## 1. In plain words

The simulator does one textbook thing: it integrates `ẋ = F(x, u(t), t)` from `x₀` and reports the result on a time grid. The student meets three choices in the GRO501 template that writes this by hand:
- the input `u(t)`;
- the integration (`solve_ivp`, or Euler or RK4 at a fixed step);
- the reporting grid.

- **Today:** 2 072 code lines (3 433 physical lines, 19 files).
- **Prototype:** 416 code lines (677 physical lines, 2 files). It does what the hard requirements need and gives byte-identical numbers on every non-live script it ran.

The extra 1 650 lines, largest first:

1. **The live game mode (845 lines).** It has:
   - two abstract base classes for inputs and outputs, with callback adapters that nobody uses;
   - a step size chosen by timing a frame on the wall clock, so the physics depend on the machine's speed;
   - a second synchronisation mode, a frame cap, a gamepad camera orbit, and a key overlay.

   The four games need about 210 lines.
2. **A hierarchy of solver classes (338 lines).** An abstract `SolverBackend` has three subclasses, each with three `integrate` methods and a `last_debug` record. They wrap two fixed-step formulas that already live in core's step function (`step_body`, which value iteration, MPPI, shooting and the sampled loop call), plus one `solve_ivp` call.
3. **Records that only feed other records.** `last_traj`, `last_debug`, `last_solve_time_s` and `last_solve_ivp_solution` keep the last run; RULES 2.4 says an engine keeps no run state. The verbose panels that print them add 128 lines.
4. **Parallel paths:**
   - a separate `StaticSimulator` (100 lines) for systems without state, which one branch of the main simulator covers;
   - a `solver_warnings=` keyword with its note-collecting layer (113 lines), which redoes what Python's warning filters already do;
   - four SciPy presets besides `"scipy"`, run only by tests and benchmarks;
   - an automatic switch to RK4 on JAX when the grid is long;
   - the host clock runner (59 lines), which only cross-checks core's compiled sampled-loop run and still ships in the library.

None of these is wrong; each was added for the case in front of it. A design from scratch does not reach for any of them, and the requirements never run them.

**My recommendation is the middle point, about 680 lines (a third of today).** It is the prototype plus:
- the stiff solver preset (the explicit-versus-implicit contrast a course can teach);
- `u(t)` read at RK4's intermediate stages;
- the input checks and nested record names.

In the live band it adds back what a player feels: a session without a window, compiling before the clock starts, the warning when a frame runs late, the gamepad camera, and a duck-typed `output=` kept for the v0.5 hardware-in-the-loop runner. Twelve decisions follow in §7, each with my pick.

## 2. The proposed shape

```python
sim = Simulator(sys, tf=10.0, *, x0=None, t0=0.0, n_samples=None, dt=None,
                solver=None, backend="numpy", verbose=False)
traj = sim.solve(u=None, *, port=None, params=None, record=())

traj = RealtimeSimulator(sys, *, frame_dt=1/30, sim_dt=None, renderer="pygame",
                         is_3d=False, input=None, plot=False, plot_renderer="matplotlib",
                         backend=None, tf=None, verbose=False).run(x0=None, t0=0.0)
pilot = PygameInput(key_axes=None, *, joystick_axes=None, mode="hold", rate=1.0)
```

`Simulator.solve` reads top to bottom:
1. **The input:** `input_of` gives `u(t)` and its samples.
2. **The run**, one of three branches:
   - `n == 0`: no integration;
   - adaptive: `solve_ivp`, reported on the grid;
   - fixed step: core's `ev.rollout` with RK4 or Euler.
3. **The result:** a `Trajectory`.

What changes from today:
- **No solver classes.** One table configures SciPy: `ADAPTIVE = {"scipy": ("RK45", 1e-4, 1e-7)}`. A stiff preset is one more row.
- **One rule per choice.**
  - Solver: Euler on a loop declared discontinuous, RK4 when a block holds a signal over a period, otherwise adaptive.
  - Grid: `n_samples` points, or steps of `dt` landing on `tf`, or the solver's own default. That default is 10 001 points for the adaptive solver, or core's `automatic_step_of` for a fixed step, the same rule the sampled loop and the planners use.
- **Plain warnings.** `warnings.warn`, filtered by Python's own warning filters.
- **No run state** kept on the engine.
- **The live session** is the RULES 5.26 loop in five named blocks: read the pilot, advance the plant `⌈frame_dt/sim_dt⌉` steps with `u` held, draw, keep time, record. The pilot is a duck type with `open`, `read` and `close`. The plant's step is the automatic step unless given.

## 3. The proof

**Tolerance:** byte-identical where the same scheme runs; otherwise a relative difference of 1e-9 on the states, with any larger difference explained.

| Script | What it exercises | Result |
|---|---|---|
| `cartpole_lqg` | automatic RK4 on held noise, the plant's record, 2 401 samples | byte-identical |
| `robot_arm_impedance` | adaptive solver, 12 states, `n_samples=260` | byte-identical |
| `double_integrator_minimum_time` (course notebook) | Euler, `n_samples` | byte-identical |
| `drone_ppo` (course notebook) | `u=lambda t`, adaptive; and a `dt=0.01` run | byte-identical (both runs) |
| `formula_car_3d` (teaching) | sampled `(m, N)` input held, solver restarted each period | byte-identical |
| `game_cartpole` | live, pygame, JAX | relative difference 3.6e-5 |
| `game_udes_racecar` | live, Meshcat, Plotly live plot | 1.4e-15 (car at rest) |
| `game_ur5_setpoint` | live, `mode="rate"` | 2.5e-13 (arm at rest) |
| `game_offroad` | live, 17-state car | 0.26; today's run is the coarse one |

Both live differences come from the plant's step size (decision 10):
- **How today picks the step:** it times a probe frame and caps the frame at 10 steps.
- **On the off-road car**, that gives 3.3 ms steps where the car's own automatic step is 0.45 ms. Against an RK4 reference at `dt = 1e-4`:

  | Run | Error in `x(2 s)` |
  |---|---|
  | Today | 0.26 |
  | Prototype | 2.6e-13 |
- **Frame cost of the prototype** on JAX at the automatic step (median of 30 warm frames, this machine, shared with one other agent), all under the 33 ms budget:

  | Game | Frame cost |
  |---|---|
  | Off-road | 2.8 ms |
  | Racecar | 0.3 ms |
  | Cart-pole | 0.1 ms |
  | UR5 | 13 ms |

## 4. What today has that the prototype does not

Lines are code lines (no blank lines, comments or docstrings), counted with `ast` by `count_lines.py`; physical lines are in brackets.

| Module | Today | Prototype instead | What needs today's extra |
|---|---|---|---|
| `simulator.py` | 323 (533) | engine, 205 lines in all | see below |
| `solvers/solver.py` | 88 (197) | `integrate_fixed_step` (25) on `ev.rollout` | tests |
| `solvers/scipy_ivp.py` | 120 (186) | `integrate_adaptive` (25) | the stiff preset's Jacobian: tests, benchmarks |
| `rk4_fixed.py` + `euler_fixed.py` | 130 (190) | core's step function | `u(t)` at RK4 stages: tutorial `01_systems` only |
| `input_coercion.py` | 84 (160) | `input_of` (25) | `port=`: no caller passes it; the checks: tests |
| `time_grid.py` | 74 (147) | `time_grid_of` (15) | argument checks: tests |
| `solver_warnings.py` | 113 (165) | `check_solver_on_loop` (20) | `"error"` / `"ignore"` modes: tests |
| `sim_reporting.py` | 128 (173) | `print_run` / `print_session` (10) | nothing asserts the panels |
| `static_simulator.py` | 100 (164) | the `n == 0` branch (3) | tests (the name) |
| `discrete/clock_runner.py` | 59 (105) | none | `test_sampled_loop.py` only (4 calls) |
| `realtime/simulator.py` | 344 (562) | about 95 | §5.5 |
| `realtime/pygame_input.py` | 294 (433) | about 60 | §5.6 |
| `realtime/live_plot.py` | 163 (251) | about 45, on the graphics' signal plot | none |
| `realtime/io.py` | 26 (127) | a duck type | tests; the v0.5 hardware-in-the-loop design |

Who uses which feature:
- **Used by the hard requirements:** `scipy` (5 examples, 7 course notebooks); `euler` (4 course notebooks, 36 calls in teaching); `rk4` (1 example, 1 course notebook).
- **Listed only in tutorial `01_systems`:** the four extra presets, and `solver_warnings=` / `port=`, which appear only in a printed signature. None runs.
- **Tests or benchmarks only:**
  - `last_*`, the host runner, `StaticSimulator` by name;
  - the live `sync="realtime"`, `max_steps`, and the `output=` base classes.
- **No reader at all:** the automatic RK4 on JAX; its threshold constant is read nowhere else.
- **Default of `game()`:** the gamepad camera orbit (`camera_axes`).
- **`game_udes_racecar`:** relies on the default key axes.
- **Workbench:** 2 prototypes use `PygameInput`.

## 5. The spectrum, module by module

Hard-cut lines are measured on the prototype; middle and light-trim lines are estimates (marked ~). Scores are against today on four axes: simplicity, readability, modularity, and the user's calls (`compute_trajectory`, `game`, `Simulator.solve`).

**5.1 The engine and its solvers (661 today).** What it is for: the student's `compute_trajectory`, and the research user's held engine (`solve(params=)` compiles once for a sweep). Both stay at every point. The solver classes are not taught: the course teaches Euler and RK4 as formulas, and `solve_ivp` as the adaptive tool.

| Point | Lines | What is lost | What breaks | Scores |
|---|---|---|---|---|
| Hard cut | 205 | classes; extra presets; `u(t)` at RK4 stages; nested record names; JAX `vmap` of the record; `params` check; `__str__`; `"auto"` | `test_simulation.py`, benchmarks, the preset list in tutorial `01_systems` | simplicity, readability and modularity much better; the user's calls unchanged |
| Middle (recommended) | ~280 | adds back `scipy_stiff` with its Jacobian, `u(t)` at RK4 stages, nested names, `vmap`, `params` check, `__str__`, `"auto"`; still drops the classes, the other 3 presets, `last_*`, auto-RK4 on JAX | tests of those; two benchmarks' preset names | as hard cut |
| Light trim | ~400 | only the class hierarchy | tests importing `SolverBackend` / `fixed_steps_of` | better on all three; calls unchanged |

**5.2 The input, the grid and the warnings (271 today).** The input is the template's `f_open_loop` and the grid its `t_eval`; both are taught. The warnings are the course's lesson on discontinuous laws. `solver_warnings=` is not in that picture: a dedicated warning category lets Python's filters name it.

| Point | Lines | Notes |
|---|---|---|
| Hard cut | 60 | loses `port=`, the argument checks, `solver_warnings=` |
| Middle (recommended) | ~110 | keeps `port=` and today's checks and messages; drops the keyword |
| Light trim | ~180 | keeps the keyword as a filter; drops the note-collecting layer |

**5.3 Reporting (128 today).** Hard cut 10; middle ~25 (recommended); light trim ~70. Nothing asserts the panels.

**5.4 The static runner and the host clock runner (159 today).**

| Point | Lines | Notes |
|---|---|---|
| Hard cut | 3 | the `n == 0` branch; the runner is gone. Breaks the import and vocabulary tests and `test_sampled_loop.py` |
| Middle (recommended) | ~10 in the library, 59 moved to `tests/` | the runner stays as the tests' cross-check |
| Light trim | ~90 | |

**5.5 The live session (370 today).** What it is for: the four games, workbench's friction and supervisor prototypes, the v0.5 hardware-in-the-loop runner, and the recorder of human demonstrations after v1.0. The recorder needs the returned trajectory and a pilot, kept at every point. Hardware in the loop needs an output; a duck-typed `output=` keeps that door open without the base classes. The wall-clock step choice is the one piece here that changes numbers.

| Point | Lines | Notes |
|---|---|---|
| Hard cut | ~95 | loses `sync`, `max_steps`, `output=`, the base classes, the wall-clock step choice, `renderer=None`, warm-up, the late-frame warning, the status line, `last_traj`. `game()` loses 3 keywords |
| Middle (recommended) | ~150 | adds back `renderer=None`, warm-up, the throttled late-frame warning, duck-typed `output=`, the verbose status line |
| Light trim | ~300 | keeps both `sync` modes and `max_steps` |

**5.6 The pilot (294 today).**

| Point | Lines | Notes |
|---|---|---|
| Hard cut | ~60 | loses the camera orbit, `gain=`, default keys (`game_udes_racecar` would need `key_axes=`), hot-plug, the overlay |
| Middle (recommended) | ~120 | keeps default keys, `gain=`, camera orbit, deadzone |
| Light trim | ~230 | |

Behaviour difference at every point: a released key returns the channel to the port's nominal value instead of 0 (decision 12). Every hard-set plant has a nominal input of 0, so no game moves.

**5.7 The live plot (163 today).** Hard cut and middle: ~45, drawn through the graphics' `open_time_signal_plot`, so matplotlib and Plotly have one home. Light trim: ~120.

**5.8 Totals.**

| Point | Library code lines | What the user loses |
|---|---|---|
| Today | 2 072 | |
| Hard cut | ~430 | `solver_warnings=`, the 4 extra presets, `sync=`, `max_steps=`, `output=` |
| Middle | ~680 (+59 moved to tests) | as hard cut, but keeps `scipy_stiff`, `port=`, `output=`, the camera orbit |
| Light trim | ~1 400 | no keyword lost |

## 6. Where the prototype differs from today

- **The grid:** built as `t0 + k·dt`. Identical at `t0 = 0`, which every requirement uses; an ulp apart otherwise. Keep today's form, it costs nothing.
- **A constant `u` vector:** one adaptive solve. Today restarts the solver at every sample, about 10 000 `solve_ivp` calls. No requirement passes a constant (decision 9).
- **`u(t)` under RK4:** held over each step. Today reads it at each stage, and decision 8 keeps today's.
- **The live step:** the automatic step (decision 10).

## 7. Your decisions, with my pick

1. **The solver classes** (`SolverBackend` and its three subclasses).
   - (a) Remove them; the engine calls core's step function and `solve_ivp` directly.
   - (b) Keep them as an extension point for a user's own integrator.

   **Pick (a):** the formulas already have one home, and RULES 5.21 asks for an abstract base class only where enforcement helps.
2. **The SciPy presets.** (a) `scipy` only; (b) `scipy` + `scipy_stiff`; (c) all five.

   **Pick (b):** explicit against implicit is a contrast a course can teach. Tight tolerances belong in a benchmark's own `solve_ivp`.
3. **`solver_warnings=`.** **Pick: drop it**; give the warnings their own category for Python's filters.
4. **The `last_*` records** and the live `last_traj` / `n_overruns`. **Pick: drop them** (RULES 2.4). The two benchmarks that read the solve time time the call themselves.
5. **`StaticSimulator`.** **Pick: fold it into `Simulator`** as the `n == 0` branch. `compute_trajectory` on a static block is unchanged.
6. **The host clock runner** (`solver="scipy"` on a sampled loop). **Pick: move it to the tests**, which are its only users.
7. **The automatic RK4 on JAX for grids of 10 000 points or more.** **Pick: drop it.** The same system on two grids should not get two integrators; a user who wants speed names `solver="rk4"`.
8. **`u(t)` read at RK4's stages.** **Pick: keep it** (the textbook RK4, about 15 lines).
9. **A constant `u` under the adaptive solver.** **Pick: one solve.** Nothing jumps, so nothing needs a restart.
10. **The live plant's step.**
    - (a) The automatic step, with a warning when a frame runs late.
    - (b) Today's timing-based choice capped at 10 steps per frame.

    **Pick (a):** the physics stop depending on the machine. The off-road car's error drops from 0.26 to 3e-13, and every game fits its frame on this machine.
11. **The live options.** **Pick:**
    - keep: `camera_axes`, `renderer=None`, a duck-typed `output=`;
    - drop: `sync="realtime"`, `max_steps` (`tf` already bounds a session), and the `RealtimeInput` / `RealtimeOutput` base classes with their adapters.
12. **What a released key returns to in `mode="hold"`.** (a) The port's nominal value; (b) 0, as today.

    **Pick (a):** a plant whose nominal input is a hover thrust would fall when the player lets go under (b). Nothing in the hard set changes.

## 8. What I could not check

- **No gamepad was attached,** so the camera orbit, analog axes, hot-plug and deadzone were read, not run.
- **No visible window:** sessions ran with SDL's dummy video driver, with Meshcat's open-and-wait stubbed out on both sides. A real player session was not tried.
- **Frame costs are from this shared cloud machine only.** A slower laptop on NumPy may run late at the automatic step, where today's timing-based choice would coarsen the step instead. Whether you prefer a slower game to a coarser plant is decision 10.
- **Course notebooks:** run through their run cells only; the four Stable-Baselines3 notebooks were read, not run.
- **Middle and light-trim line counts are estimates;** only the hard cut is measured.
- **Tutorials:** only `01_systems` uses this area's extras, and only as text (the preset list and printed signatures). They are reported, not counted as breaks.

Files are in `/home/user/cleanroom-wt/simulation/cleanroom/simulation/`:
- design.md
- run_requirements.py
- results.txt
- count_lines.py
- JOURNAL.md
- prototype/
