# Stage C3 journal: graphics on the integrated prototype, then the full sweep

Worktree: /home/user/cleanroom-wt/r3-integrate-sweep (detached, rebased on origin/claude/cleanroom-run).
Started from e8b5b3b71 (stage C2's last commit).

## Plan

1. Graphics into `cleanroom/integrated/integrated/graphics/`: round 1's minigfx with round 2's
   amendments (helpers `rod`, `ground_line`, `torque_arc` with chevron, `arrow` with today's barbs,
   `point_pose`, `spring_between`, `extruded`; Meshcat one pose per frame on the pipelined window;
   constant `camera=`; `render` as a one-sample `animate`; port tables in the diagram).
   Verbs swapped onto the facade classes by `activate`.
2. Harness: C2's run_case.py plus a figure fingerprint (every matplotlib figure's lines, images,
   fields, contours; every animation's frame count and last extents; Meshcat commands recorded).
3. Sweep, both sides, seeded: 15 examples, 19 course notebooks, 18 tutorials, jaxnet demos and
   pytest, workbench prototypes and course scripts.
4. One table; BORROWED.md updated.

## Done

- Graphics package `cleanroom/integrated/integrated/graphics/` (16 files, 1,062 code lines, check-1's
  counter): minigfx + amendments; verbs on the facades (`activate.GRAPHICS`); the live session draws
  into the integrated view (`simulation/realtime.py` `LiveScene`).
- Harness: run_case.py (picture fingerprints), compare_runs.py (plots matched, calls matched,
  cases.tsv), picture_diff.py, sweep.sh with teaching/workbench/jaxnet prefixes, jaxnet_cases/
  (each demo as its test runs it), measure_live_view.py (not run yet).
- Exports in the scratchpad r3sweep/: teaching origin/dev-alex e5dbe80, workbench origin/dev-alex
  f6d494a, jaxnet dev 9ca39b3.
- Today's core sweep (34), integrated core sweep (34), graphics-only core sweep (34): done.
  Graphics-only: every data item today draws is drawn again except the DP sweep animations' opening
  frame (5 cases), one surface colour range, nested diagrams (boundary nodes, a look pick), Meshcat
  clips larger (no page reuse). Fixed on the way: grid plots on today's grid, phase-plane window and
  run look, step-response peak and note.
- Today's soft sweep (18 tutorials, 8 workbench, 6 jaxnet demos) and the integrated one: done.
  Integrated: femnet_tow and supervisor simulate time out at 1800 s (today 13 s and 538 s);
  racecar_mu_mpc 1336 s (today 120 s); trawl 258 s (today 20 s). The judge's rows for a set with
  no bounding box fixed (tune.py).
- Integrated core rerun after the graphics fixes: done (05:02-05:10). The machine then rebooted:
  jaxnet femnet_tow's integrated run was killed (empty log). Edits after the rerun: SampledSystem
  shows its source's drawing and camera hints; tick_run's time in seconds on a clock (05:20). RK4
  substeps as one fori_loop under JAX (04:46): femnet_tow and trawl after it.
- Session 2 (05:23): resumed from the WIP commit 68012b9ea.
- femnet_tow: the sampled flow step (sampled.py flow_step) unrolled 100 RK4 substeps in the JAX
  trace (py-spy: tracing Net.f inside flow_step); looped with fori_loop: 30.7 s against 13.2 s.
- Today's friction_estimation.ipynb rerun: ok, 31.6 s.
- Supervisor simulate (py-spy, 600 s window, runs/... sup_spy): 73 % of the window is animate ->
  instant_of -> input_of -> the MPC's SLSQP solve (two solves a frame: tf and geometry each ask
  the local inputs). C2's finding 1, on the drawing side.
- Live view (measure_live_view.py, two runs a side, one other job running): pygame cart-pole
  0.81-1.01 ms today, 1.51-1.55 ms integrated; Meshcat racecar 2.28-3.03 ms today, 0.68-0.93 ms
  integrated, 98 against 11 commands and 20.03 against 2.13 kB a frame.
- Fixed in the prototype (06:00): a program without params has functions of z alone (today's
  contract, tutorial core/07; Optimizer lifts them to (z, p)); the judge's trajectory records every
  block output, the last sample read at the final state (workbench evaluate: ok, 11.7 s against
  5.3 s). Both edits landed while the final sweep had started: the cases run before 06:00
  (pendulum_classical_control, cartpole_lqg, robot_arm_impedance, the four games) are rerun at the end.
- Supervisor simulate, integrated: timeout at 2,400 s (today 538 s). The simulation part is a few
  minutes; the drawing re-solves the MPC at each frame (py-spy above).
- Final integrated sweep (cases_final.txt, JOBS=1): done 06:50. jaxnet pytest today: 146 passed,
  1,703 s on one worker.
- Fixed after it (pytest integrated running; its worker had imported the modules, no subprocess):
  a sampled loop's plant step from the flowing blocks' time constants (basics/03 took 40,001
  samples for 401); the Optimizer's functions bound from the lifted program (core/07 still failed);
  a SampledSystem view of a leaf block reads the block's attributes (`driver.subsystems["mpc"].pv`
  in workbench dynamic_supervisor.ipynb).
- Rerun list cases_rerun_integrated.txt running (racecar_mu_mpc last, on the final code).
- jaxnet pytest integrated (one worker): 134 of 146 pass, 5 failed, 7 errors (runs/jaxnet_pytest).
  Causes: rollout keyword-only (test_flying, minirig_design x3: pick); SampledSystem(kind=)
  (test_solvers: pick); plot_pzmap(minimal=, radius=) missing in the integrated graphics (fixed);
  a nested box's outputs missing from reconstruct_internal_signals ('rig:y', fixed in
  signal_names); live session records no plot signals ('rig:delta', live plot not built);
  femnet_tow steady tow drifts 0.073 m/s; the door loop does not move.
- tick_run took u as (N, m); today's compute_rollout takes (m, N), the layout of traj.u. Under JAX
  the out-of-range row index was clamped silently. Fixed (steps_of_input).
- femnet_tow's drift, read in compile.py: discretize(diagram) gives every leaf the view's clock;
  a clocked non-ticking leaf is integrated alone over the period with its input held at the
  period's start (tick(): flow_step per leaf). The couplings inside the discretized diagram are
  held, not integrated: a defect of the flattening, not required by the pick. Not fixed (the
  flattening is C1's; the fix: a sampled view of a continuous box flattens to flowing leaves
  integrated jointly with the view's substeps). Recorded as a finding.
- Last pass (cases_last_a.txt, cases_last_b.txt, one job each, 07:2x-07:52): on the final code.
  racecar_mu_mpc on the final code: 698.9 s (today 119.6 s). compare_runs and final_table.py done.
- Door loop (jaxnet getting_started, scratchpad door.py): on the prototype the loop's run holds one
  sample; the controller's force reaches the net (5,000 N). Why the run stops at its start is not
  traced (a second diagnostic run timed out).
- jaxnet pytest integrated rerun on the final code (two workers, 956 s), the first run kept as
  integrated_first.*: 137 of 146 pass. Failing: rollout keyword-only (4: test_flying,
  minirig_design x3), port= gone (minirig_analysis x2), kind= (test_solvers), femnet_tow's drift
  (the flattening defect), the door loop (not traced). trawl_analysis and trawl_game now pass.
- BORROWED.md §8: what stays borrowed, the defects not fixed, the picks the sweep counts against.

## Next

- Report, returned to the orchestrator.

## Decisions taken during the run

- Plot items compared as round 1 did: data lines of three points or more and marker sets, images,
  vector fields, relative 1e-6. Two-point reference marks (axhline/axvline) are a look, not data.
- Figures created inside an animate/render/diagram call are fingerprinted by the call (frames,
  extents, Meshcat clip), not as plots.
- Meshcat goes to a recording window on both sides (no server); today's `pipelined` is identity
  there, as in round 1's runner.
- jaxnet's demos run as their tests run them (tests/headless.run_demo with the test's tf); the
  live session inside trawl_game is held at the sweep's tf = 2 s on both sides.
- Workbench's course scripts (gmc714 on pyro, gro203, gro211) do not import minilink: not run.
- `renderer="plotly"`/`None` on the line plots and `animate(renderer="plotly")` go to today's
  drawing, counted per call (`borrowed_drawing`): round 2's three-layer line description is not built.
