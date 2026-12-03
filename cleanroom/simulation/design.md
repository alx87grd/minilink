# Simulation, designed from the requirements

**What it is:** the from-scratch design of `minilink/simulation/`, written before the area's
code was opened (PLAN.md §3, step 2). It rests on the two inventories, the four game scripts,
the course template that writes the simulator out by hand (`dynamics/ode_simulation`, GRO501),
CONSTITUTION, RULES, and the contract parts of DESIGN.  
**The seam:** the user's verb is `sys.compute_trajectory(...)`, a facade in
`core/facades/simulation.py` (core's area). It builds the area's engine and returns its
`Trajectory`. A sampled loop's run (`(ctl % dt) @ plant`) is core's compiled scan and touches
this area only through the host clock runner. The game is `sys.game(...)`, a facade over the
realtime runner.

## 1. What the requirements ask of the area

From the inventories (every call the 14 scripts and the 20 course notebooks make, with the
values received) and the four game scripts:

| Need | Who (hard set) | Who else |
| --- | --- | --- |
| A continuous run on a grid, `compute_trajectory(tf)`, the solver picked for the user | 7 examples, 12 course notebooks | 15 tutorials |
| The adaptive solver (SciPy RK45) as the default on a smooth loop, on `DEFAULT_N_SAMPLES` points or the user's `dt` / `n_samples` | 5 examples (`cartpole_swingup_trajopt`, `drone_learns_to_fly`, `pendulum_classical_control`, `pendulum_value_iteration`, `robot_arm_impedance`), 7 course notebooks | tutorials |
| Fixed-step RK4, picked automatically when a block holds a signal over a period (white noise) | `cartpole_lqg`; course `cartpole_dynamic_controller` (`dt=0.01`) | |
| Fixed-step Euler, named by the user, with `n_samples` (the value-iteration loops, on the DP's own step) | 4 course notebooks | tutorial `02_analyze_and_control` |
| `dt=` and `n_samples=` setting the grid | 2 examples, 8 course notebooks | |
| `x0=` on the run | | tutorials, showcase |
| A prescribed input: a function `u(t)` | course `drone_ppo` (`u=lambda t: …`, `n_samples=2001`) | tutorial `core/01_systems` |
| A prescribed input: samples `(m, N)` held on the grid | | teaching `driving/` scripts, workbench `friction` |
| `record=`: the plant's input by default (`traj.of("plant")`), or names | every diagram run (default) | tutorial `core/01_systems` (`("plant:u", "plant:energy")`) |
| `verbose=False` written | 3 course notebooks | |
| The engine held by the user, `Simulator(sys, tf, dt, solver).solve()` | | tutorial `core/01_systems` |
| A library tool simulating a start (`plot_region_of_attraction(basin=True)` / `trajectories=`) | | analysis, not run by the set |
| A live session: `RealtimeSimulator(sys, frame_dt, renderer, is_3d, input, backend, verbose).run()` and `sys.game(renderer, is_3d, plot, plot_renderer, input, joystick_axes)` | the four games | workbench `friction`, `dynamic_supervisor` |
| `PygameInput(key_axes, joystick_axes, mode="hold" \| "rate", rate)` | three games | workbench (two prototypes) |
| A live signal plot of named outputs, on Plotly (`plot=("loads", "rollover")`) | `game_offroad`, `game_udes_racecar` | workbench `friction` (`"block:port"` names) |

What nothing in the requirements reaches (inventory: never executed by a script, a tutorial
or a course notebook): the static-leaf simulator, the host clock runner of a sampled loop
(`solver="scipy"` on `(ctl % dt) @ plant`), the adaptive presets beyond `"scipy"`
(`scipy_stiff`, `scipy_max`, `scipy_ultra`, `scipy_lsoda`: tests only), the
`solver_warnings="error" | "ignore"` modes, `sync="realtime"`, `max_steps`, a custom
`output=` of a live session. Euler is never run by the 14 scripts (only by four course
notebooks and one tutorial); RK4 by one.

## 2. The textbook object

A simulation integrates the closed-loop rate from a start and reports it on a grid:

    ẋ = F(x, u(t), t),   x(t₀) = x₀,   t ∈ [t₀, t_f]

`F` is the system's `f`: on a diagram it already closes every loop (CONSTITUTION §2,
invariant 3), so the simulator never sees a controller, only `F`. The only things the
simulator adds are the three choices the student meets in the GRO501 template that writes it
by hand: **the input** `u(t)` (substituted into `f`, the template's `f_open_loop`), **the
integration** (`solve_ivp` there; Euler and RK4 as the fixed-step alternatives the course
names), and **the grid** the run is reported on (`t_eval`). The result is the `Trajectory`
`(t, x, u)`, with the internal signals a diagram run records.

## 3. Public calls

```python
# The facade (core), unchanged in shape:
traj = sys.compute_trajectory(tf=10.0, u=None, *, port=None, x0=None, t0=0.0,
                              n_samples=None, dt=None, solver=None, record="plant",
                              backend="numpy", show=False, verbose=False)

# The engine, a tool held to run one model many times (compile once):
sim = Simulator(sys, tf=10.0, *, x0=None, t0=0.0, n_samples=None, dt=None,
                solver=None, backend="numpy", verbose=False)
traj = sim.solve(u=None, *, port=None, params=None, record=())

# The live session (the game facade unchanged in shape):
traj = RealtimeSimulator(sys, *, frame_dt=1/30, sim_dt=None, renderer="pygame",
                         is_3d=False, input=None, plot=False, plot_renderer="matplotlib",
                         backend=None, tf=None, verbose=False).run(x0=None, t0=0.0)
pilot = PygameInput(key_axes=None, *, joystick_axes=None, mode="hold", rate=1.0)
```

`solver` takes `"rk4"`, `"euler"` (fixed step, the step model's words on every tool, RULES
2.7) and `"scipy"` (adaptive RK45). Everything else of today's surface that the requirements
do not reach is a point on the spectrum (report), not part of this shape.

**Why a `Simulator` class at all**, when the facade could call a function: the engine
compiles the system once (on JAX, the jitted `f` and the jitted rollout) and `solve(params=)`
runs a parameter sweep on the one compile. That is the research surface of CONSTITUTION §3
("tunable solver backends", "speed is a tool held by the user", DESIGN §5), and CONSTITUTION
§4.3 names `Simulator` as the tool behind `compute_trajectory`. It keeps **no run state**
(RULES 2.4: an engine keeps none): no last trajectory, no last solve time, no debug record.

## 4. Internal pieces of the continuous engine

One module, `simulation/simulator.py`, read top to bottom as the template's three steps.

```python
class Simulator:
    def __init__(...):
        # The model, compiled once
        self.evaluator = compile(sys, backend=backend)
        # The solver, then the grid sized to it
        self.solver = solver_of(sys, solver, dt, n_samples)
        self.t = time_grid_of(sys, t0, tf, n_samples, dt, self.solver)
        check_solver_on_loop(sys, self.solver, self.t)   # the announced cases

    def solve(self, u=None, *, port=None, params=None, record=()):
        ev, t = self.evaluator, self.t
        p = ev.call_params() if params is None else params

        # The input: u(t), the nominal input when none is given
        u_of_t, u_samples = input_of(ev, u, port, t)

        # The run: ẋ = F(x, u(t), t) from x₀
        if self.solver in ADAPTIVE:
            x = integrate_adaptive(ev, u_of_t, t, x0, p, self.solver)
            signals = record_after(ev, x, u_samples, t, p, record)
        else:
            x, signals = integrate_fixed_step(ev, u_samples, t, x0, p, self.solver, record)

        return Trajectory(t=t, x=x, u=u_samples, signals=signals)
```

- **The grid** (`time_grid_of`, ~20 lines). `n_samples` points on `[t₀, t_f]`; or a step
  `dt` landing on `t_f` (a shorter last step when `dt` does not divide the run); or, with
  neither, the solver's own: `DEFAULT_N_SAMPLES = 10001` points for the adaptive solver (a
  plotting resolution, the integrator choosing its own steps), and for a fixed-step solver the
  automatic step `Δt = 0.1 τ_min` that core already owns (`automatic_step_of`, rounded to
  divide a hold period). One home: the rule of the automatic step stays in core, shared with
  the sampled loop and the planners.
- **The solver** (`solver_of`, ~10 lines). The user's, else: Euler on a loop that declares a
  discontinuous law (`sign(s)` re-solved inside RK4's stages flips and cancels), RK4 when a
  block holds a signal over a period (the held noise switches on the grid), else the adaptive
  solver. The choice never changes the input model.
- **The input** (`input_of`, ~25 lines). `None` the evaluator's nominal input; a scalar or a
  constant vector; a function `u(t)`; samples `(m, N)` on the run's grid, held over each
  period (refused off the grid, naming `n_samples=` and `dt=`); `port=` describes one port,
  the others nominal. Returns the function the adaptive solver reads and the samples the
  trajectory stores and the fixed-step run holds.
- **The adaptive run** (~10 lines): `solve_ivp(lambda t, x: ev.f(x, u(t), t, p), (t₀, t_f),
  x₀, t_eval=t, method=…, rtol=…, atol=…)`, the presets one small table
  `ADAPTIVE = {"scipy": ("RK45", rtol, atol)}` (a stiff preset is one more row and, for
  Radau, the Jacobian the evaluator already gives). A failed integration raises with SciPy's
  message.
- **The fixed-step run** (~12 lines): the step model core already owns, `ev.rollout(x₀,
  u_seq, t₀, dt, p, solver=, n_steps=, record=)`, which is RK4 or Euler on NumPy and one
  `lax.scan` on JAX, and returns the record from each step's own first stage. A shorter last
  step is one `ev.step`. **No solver classes**: the two fixed-step formulas have one home, the
  step model (`step_body`), which value iteration, the RL environment, MPPI, shooting and the
  sampled loop already call; the adaptive one is SciPy's.
- **The record** (`record_after`, ~8 lines): an adaptive run's named signals, one signal pass
  per saved sample after the run (`ev.record_layout`, `ev.record_at`), the numbers of the run.
- **The announced cases** (`check_solver_on_loop`, ~15 lines): `warnings.warn` when a
  discontinuous loop is run with RK4 or the adaptive solver, when the adaptive solver is forced
  on a loop with held blocks, when a step does not divide a hold period. No
  `solver_warnings=` keyword: Python's warning filters already turn a warning into an error
  or silence it, and the warnings carry their own category so a filter can name them.
- **The verbose panel** (~15 lines): solver, grid, backend, wall time, printed only under
  `verbose=True` (RULES 4.6, 4.7).

**A static leaf** (`n = 0`, a source or a gain alone): no separate simulator. The same
`Simulator` with an empty state: no integration, `x` of shape `(0, N)`, the outputs on the
grid in the record (a few lines in `solve`). Nothing in the requirements simulates a static
leaf; this keeps `Step().compute_trajectory()` working at the cost of one branch.

**A sampled loop's host runner** (`solver="scipy"` on `(ctl % dt) @ plant`): not in the
library. It is a cross-check of core's compiled scan, a test's job; it lives in the tests or
nowhere.

## 5. The live session

What the four games need, per frame of wall period `frame_dt`:

1. **Read the pilot**: the input source returns `u` (and whether to stop) from the keys, a
   gamepad, or nothing (the nominal input).
2. **Advance the plant**: `S = ⌈frame_dt / sim_dt⌉` steps of the step model with `u` held
   (`ev.rollout(x, u, t, sim_dt, n_steps=S)`, one compiled scan on JAX); `sim_dt` the
   automatic step of the continuous engine unless given (one rule, `automatic_step_of`).
3. **Draw**: the `Animator`'s live frame on the chosen renderer (graphics area); the live
   signal plot of the named outputs, when asked.
4. **Keep time**: sleep to the next wall tick; when the frame took longer, the session runs
   slower than real time (simulated time is locked to `frame_dt` per frame).
5. **Record** one sample per frame; the run returns the `Trajectory`.

Pieces, by file:

- `realtime/simulator.py` (~130 lines): `RealtimeSimulator`, the loop above as named blocks
  (RULES 5.26, an iterative algorithm), the stop on ESC, window close, `Ctrl+C` or `tf`.
- `realtime/pygame_input.py` (~120 lines): `PygameInput`. `key_axes` pairs a key that pushes a
  channel to its port's upper bound with one that pushes it to its lower bound, the nominal
  value when none is held (`mode="hold"`); `mode="rate"` slews the channel at `rate` per
  second from the nominal value (a setpoint steered by keys); `joystick_axes` maps a gamepad
  axis and its sign to a channel, between the same bounds. A small pygame window opens to
  receive the keys when the renderer draws elsewhere (Meshcat).
- `realtime/live_plot.py` (~80 lines): the rolling window of the named outputs (a port of
  the system, or `"block:port"` on a diagram), drawn by matplotlib or by Plotly.
- No input/output base classes: the session reads `input.read(sys, x, t)` and nothing else,
  a two-method duck type stated in the docstring (RULES 5.21: ABC only when enforcement
  helps); no custom `output=` hook.

Options left out and why: `sync="realtime"` (nothing asks for a session that skips
simulated time), `max_steps` (`tf` bounds a session), `output=` (the live plot is the only
output the games use), the gamepad camera orbit (no script passes `camera_axes`; it stays on
the spectrum).

## 6. What stays outside the area

- `compute_trajectory` and its static and sampled branches (core facades), `rollout_batch`
  (core), the step model and the automatic step (core/compile, core/system), the `Trajectory`
  (core), the drawing (graphics). The facade's role layout (`subsystem_layouts`) stays where
  it is.
- Consequences for the facades of this design: the static branch calls `Simulator`; the
  `solver_warnings=` keyword and the sampled loop's `solver="scipy"` branch leave.

## 7. The prototype and its proof

`prototype/` holds `simulator.py` (the engine above) and `realtime.py` (the live session and
the keyboard input). `run_requirements.py` runs the most demanding scripts twice, once on
today's minilink and once with the prototype in place of the area's code on the script's
path (the facade's lazy import of `minilink.simulation.simulator.Simulator` and the game
scripts' imports point at the prototype), and prints the final states and the trajectories'
largest differences. Chosen for the area's demand:

1. `examples/cartpole_lqg.py`: the automatic RK4 on held white noise, the plant's record.
2. `examples/robot_arm_impedance.py`: the adaptive default on a 12-state arm diagram with
   `n_samples`.
3. course `dynamic_programming/double_integrator_minimum_time.ipynb` (its run cells): Euler
   with `n_samples` on a value-iteration loop.
4. `examples/game_mode/game_cartpole.py`: the live session, pygame, JAX, keys, a bounded `tf`.

Tolerance: byte-identical where the same scheme runs (the adaptive solver with the same
tolerances on the same grid, the step model with the same step); a stated relative tolerance
where a scheme changes (the live session's sub-step count, a function of time read at the
grid rather than at RK4's stages).
