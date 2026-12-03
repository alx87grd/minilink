# Simulation clean-room journal

## Done

- Worktree `/home/user/cleanroom-wt/simulation` on `claude/cleanroom-run` (6d95c6ed at start).
- Read PLAN.md, README.md, requirements/context.md, the simulation parts of both
  inventories (calls, option values, per-module coverage), CONSTITUTION, RULES, the DESIGN
  sections on simulation (contract only), the four game scripts, the GRO501 template
  `dynamics/ode_simulation` (the mechanism the simulator writes out), the core facades that
  call into the area (`core/facades/simulation.py`, `core/facades/animation.py::game`), and
  the evaluator API the simulator stands on (`core/compile/evaluators/base.py`, `diagram.py`).
  The area's own code (`minilink/simulation/`) is not opened yet: only its file list and line
  counts.

- design.md written and pushed before the area's code was opened.

- Prototype written: prototype/simulator.py (the engine), prototype/realtime.py (the live
  session, PygameInput, a matplotlib live plot), harness.py (runs one script, captures every
  continuous run and live session), run_requirements.py (both modes, compares).
- cartpole_lqg: byte-identical on the prototype (auto RK4 on held noise, plant:u record).
- robot_arm_impedance (adaptive, n_samples=260), double_integrator_minimum_time (course,
  Euler + n_samples), drone_ppo (course, u=lambda + adaptive, and dt=0.01),
  formula_car_3d (teaching, sampled (m, N) input, per-period restarts): byte-identical.
- game_cartpole: 61 samples, max rel diff 3.6e-5 (today's sim_dt calibrated on wall time;
  the prototype's is the automatic step). game_ur5_setpoint: 2.5e-13 (arm at rest).
- Opened the area's code (step 4): simulator, solvers, input coercion, time grid, solver
  warnings, reporting, static simulator, the realtime package.

## Next

- Write the comparison (comparison.md): every feature the prototype lacks, lines both sides,
  who needs it. Then the spectrum and report.md.

## Decisions taken during the run

- The seam: the continuous verb `compute_trajectory` and the sampled loop's run live in
  `core/facades/simulation.py` (core's area). This review designs what sits under them:
  the `Simulator` engine, its solvers, grid, input and record rules, the static and host
  clock runners, and the realtime band. The facades are read as the interface the area
  serves, and changes to them are named as consequences, not designed here.
- The harness makes Meshcat's open and wait no-ops (both modes), as the inventory did: without
  it the UR5 game blocks waiting for a browser.
- A constant `u=` vector runs as one adaptive solve in the prototype (today: one restart per
  sample, as for sampled inputs). No requirement passes one; noted as a behaviour change.
- Sampled inputs restart the adaptive solver at each sample, as today (adopted after reading
  the code: it is the faithful zero-order hold).
- The live plot rebuilt on the graphics' signal plot (`open_time_signal_plot`), so Plotly
  comes with it; the harness drops the options the game facade passes that the prototype
  does not have (sync, output, max_steps, camera_axes), as the facade change would.
- game_udes_racecar 1.4e-15 (at rest); game_offroad 0.26 against today, but today's run is
  the coarse one: against an RK4 reference at dt = 1e-4, today's x(2) is off by 0.26 and the
  prototype's by 2.6e-13. Today caps a frame at 10 substeps (3.3 ms) where the car's
  automatic step is 0.45 ms. Frame cost on JAX at the automatic step (median of 30 warm
  frames, this machine): offroad 2.8 ms, racecar 0.3 ms, cart-pole 0.1 ms, UR5 13 ms, all
  under the 33 ms budget.
