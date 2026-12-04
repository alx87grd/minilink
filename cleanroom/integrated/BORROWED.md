# The integrated prototype: what it takes from today's minilink

The integrated prototype (`cleanroom/integrated/integrated/`) is the round-2 picks joined into
one package. A script runs on it unchanged:

```bash
# from the worktree root
MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy PYTHONPATH=$PWD \
    python cleanroom/round3/integrate-spine/run_case.py examples/pendulum_pid_autotuning.py out/pid --integrated
```

or, in any script, before the first minilink import:

```python
import sys; sys.path.insert(0, "cleanroom/integrated")
import integrated.activate; integrated.activate.install()
```

`install()` puts an import finder first on `sys.meta_path`. An import of a module named in
`activate.ALIASES` returns the integrated module. A few functions inside borrowed modules are
replaced (`activate.PATCHES`). Every other minilink module is today's, **borrowed**. It runs on
the integrated base classes, because the names it imports from the spine resolve to them.

This list is what later stages shrink. Each row names the stage expected to replace the module,
or says it stays as part of a pick. Code lines are counted with check-1's counter
(`cleanroom/check-1/count.py`); the counts are in `cleanroom/round3/integrate-spine/lines.txt`.

## 1. Replaced by the integrated package (stage C1)

| Today's module | Integrated module | Integrated code lines | Today's code lines it stands for |
| --- | --- | ---: | ---: |
| `minilink.core.system`, `core.discrete.step_system` | `core/system.py` | 276 | in 3,998 (core) |
| `minilink.core.diagram`, `core.discrete.step_diagram` | `core/diagram.py` | 90 | in 3,998 |
| `minilink.core.compile.compiler` (entry points) | `core/compiler.py` → `core/compile.py` | 19 + 609 | in 3,998 |
| `minilink.core.discrete.sampled_system`, `sampled_diagram`, `minilink.analysis.discretization` | `core/sampled.py`, `core/discrete.py` | 102 | in 3,998 |
| `minilink.dynamics.abstraction.state_space` | `core/linear.py` | 199 | in 3,998 |
| `minilink.simulation.simulator` | `simulation/simulator.py` | 205 | in 1,563 (simulation) |
| `minilink.simulation.realtime.simulator` | `simulation/realtime.py` | 120 | in 1,563 |
| `minilink.planning.evaluator` (the judge) | `judge.py` | 251 | 840 |
| (the activation) | `activate.py` | 146 | — |

Today's side, measured with the same counter:
- core: 3,998 code lines (`core/system.py`, `core/diagram.py`, `core/compile/`, `core/discrete/`,
  `state_space.py`);
- simulation: 1,563 (the simulator, the solver classes, the static simulator, the grid, the
  input coercion, the warnings, the report, the clock runner, the live simulator);
- the judge: 840 (`planning/evaluator.py`).

The integrated package is 2,017 code lines (1,871 without the activation).

### Replaced by stage C2 (the planners, trajectory optimization, control)

Swapped in by name (`activate.NAMES`): every loaded minilink module's binding of today's class or
function is pointed at the integrated one, so a borrowed module that imports it (the root prelude,
`minilink.planning`, the MPC block) gets the integrated one.

| Today's name | Integrated module | Integrated code lines | Today's code lines it stands for |
| --- | --- | ---: | ---: |
| `DynamicProgrammingPlanner`, `StateSpaceGrid` | `planning/value_iteration.py` | 452 | 1,480 (`dp` 610, `dp_jax` 274, `discretizer` 413, `lookup_policy` 82, `progress` 101) |
| `LQRPlanner` | `planning/lqr_planner.py` | 64 | 217 |
| `RRTPlanner`, `KinodynamicExtender` | `planning/rrt.py` | 176 | 477 (`rrt` 364, `extenders` 113) |
| `MPPIPlanner` | `planning/path_integral.py` | 228 | 396 |
| `mpc.viz` (the MPC overlays; module alias) | `planning/mpc_viz.py` | 90 | 281 |
| `TrajectoryOptimizationPlanner` with its compiled face and the three transcriptions | `planning/trajopt.py` | 349 | 1,835 (`planner`, `compiled`, `direct_collocation`, `multiple_shooting`, `shooting`, `transcription`) |
| `Optimizer`, `MathematicalProgram`, `OptimizationResult` | `optimization/program.py` | 131 | 1,544 (`minilink/optimization/`) |
| `PI`, `PD`, `PID` | `control/laws.py` | 105 | ≈200 of `siso.py`'s 248 (`P` and the helpers stay) |
| `TrajectoryFeedback`, `TimeVaryingFeedback`, `lqr_finite_horizon`, `lqr_trajectory` | `control/feedback.py` | 79 | ≈180 of `state.py` 198 and `design.py` 225 |

Stage C2's package is 1,674 code lines (the eleven files above with `__init__`s; check-1's
counter, `cleanroom/round3/integrate-planners/lines.txt`) for about 6,600 of today's.

Stage C2 also changed the spine: the compile reads a nested box's input, state and outputs by
path (`Compiled.boxes`, `input_of`, `named`), reads a block's input from the outputs upstream of it
only, and a sampled run evaluates each tick once (an MPC solves once a tick, as its docstring
says; it solved three times). `outputs["x"]` of a page built with `expose_state=True` reads the
state's signal. The judge's program carries its constraint rows (feasibility, reachability).

The trap in the harness (`run_case.py`, `todays_compile_used`) wraps today's plan builders and
evaluator classes. It records no use of them in any integrated run: every compile in those runs is
the integrated one.

## 2. Functions replaced inside borrowed modules (`activate.PATCHES`)

| Borrowed module | Function | Why |
| --- | --- | --- |
| `core.closed_loop` | `on_the_loop_clock` | The plant is not wrapped as `SampledSystem(kind="plant")`: the compile integrates it inside each tick (round 2, core 3a). |
| `core.closed_loop` | `check_measurement` | A controller that reads `x` closes on the plant's state with no `x` port: `expose_state` goes (round 2, ports). |
| `core.wiring` | `feedthrough_inputs` | A wire from the implicit state port `x` breaks a feedthrough path. |
| `core.assembly`, `core.closed_loop`, `core.operators` | `algebra_of` | A clocked operand beside a continuous plant makes the sampled loop, with no wrapper. |
| `analysis.derivatives`, `analysis.linearization` | `jacobian` | Every derivative of the analysis verbs comes from the one compile's `jacobian`. |
| `analysis.linearization` | `linearize` (and the `eps` default of the verbs in `EPS_DEFAULTS`) | A given `eps` means central differences; an omitted one gives the exact derivative where JAX traces (round 2, defect 3, pick (b)). |
| `planning.search.extenders` | `KinodynamicExtender.rollout` | Today's extender's edge on the one compile's keyword `rollout` (stage C2). Only RRT\* (borrowed) reaches it: `RRTPlanner` and `KinodynamicExtender` are the integrated ones. |

## 3. Borrowed because the pick keeps today's code

Rounds 1 and 2 keep these as they are, so they are part of the integrated library, not debts:

| Module | Code lines | The pick |
| --- | ---: | --- |
| `core.signals` (the port model) | 180 | round 1 §4: both core reviewers keep today's port model |
| `dynamics.abstraction.mechanical`, `manipulator` | 244 | round 1 §4: the mechanical base, line for line |
| `core.trajectory` | 239 | a mathematical object (round 2, decision 11, B's middle) |
| `core.costs`, `sets`, `fields`, `distributions`, `shaping`, `geometry`, `kinematics`, `backends` | — | the mathematical objects (round 2, decision 11) |
| `core.params` | 510 | Used by the mathematical objects' descriptors (`own_params`, `held_params`, `param_view`). The integrated `System.params` is a plain attribute (round 2, 4a (a)). The shared part is held once by the compile (round 2, 4b), not by these descriptors. |
| `planning.evaluation` (`score_run`, `Evaluation`) | 274 | The judge's one scoring formula and its record. The trajectory-optimization prototype rewrote the record; the integrated judge keeps today's, unchanged. |
| `blocks.*` | — | round 2, decision 11: every standard block kept (`Step`, `WhiteNoise`, `TransferFunction`, …) |
| `dynamics.catalog.*`, `graphical.catalog.*` | 6,458 + 1,800 | stage A2: the plants need no new core |

## 4. Borrowed although a round-1 prototype covers it: the wiring layer

The wiring layer (wiring.py, operators.py, closed_loop.py, assembly.py, roles.py, topology.py) is
1,689 code lines. It covers `add_subsystem`, `connect`, `connect_new_output_port`, `expose`,
`autowire`, `+`, `>>`, `@`, `closed_loop`, `feedback`, and the roles.

Both core prototypes of round 1 wrote their own diagram:
- core A in about 300 lines;
- core B in about 320.

Neither carries the surface round 2 restores:
- `closed_loop`'s `Sum` insertion and its `True` edge inputs;
- `observer=` and `filter=`;
- `expose`, and `autowire` at the middle point;
- a nested box's boundary outputs with derived feedthrough;
- today's connection table, which the borrowed graphics (diagram drawing, `plot_trajectory`) read.

The integrated `DiagramSystem` therefore sits on today's `WiredDiagramMixin` and today's operator
functions. It replaces their evaluation: a diagram's `f`, `h`, an exposed output and a block's
input are all read off the one compile. The interpreted reference path is gone (round 2, core 2).

**Not yet done:**
- the merge-rule amendment (round 2, core 9i: merge on the controller side, the plant keeps
  `plant`);
- a rewrite of the layer to the prototypes' size.

**Who:** a later pass after C3. The layer's size is the largest single debt of this list.

## 5. Borrowed after stage C2 (planners, trajectory optimization, control)

Still today's, with the reason:

| Module | Why it stays |
| --- | --- |
| `planning.planner` (`Planner`, `problem_with`, `open_loop_controller_of`, `planner_at`) | Every integrated planner subclasses it. Round 2 drops its rebuild machinery (`build_kwargs`, `rebuilt_on`, `given_numbers`, `laws_kept`; trajopt 7); no integrated planner calls it, but the base still carries it. |
| `planning.problems`, `step_problems`, `step_model`, `environment` | The problem and the step problem: round 2 merges them into one class with two constructors (rule 5, trajopt 6). Not built: no hard-set script needs the merge, and it moves RL's and MPPI's episode meaning (a C3/D task, or the maintainer's). |
| `planning.evaluation`, `results`, `initial_guess`, `policies`, `plotting`, `comparison` | The judge's record, `PlanningSolution`, the default guess, the policy views, the cost-to-go plots, `problem.compare`. Kept by the picks (records, views) or graphics' (plots). |
| `planning.trajectory_optimization.mpc.predictive` (the MPC block) | Round 2 confirms its architecture (planners 6). It reads the integrated face (`pv.n_z`, `initial`, `solve`, `shift`, `command`, `prediction`, `predicts`, `m`, `n`). |
| `planning.search.rrt_star`, `tree`, `edge`, `metric`, `steering`, `dubins`, `plotting`, `live_plot` | RRT* and the live drawing (kept by round 2, search) are not rebuilt; RRT* still subclasses today's `RRTPlanner` and uses today's extender. Dubins, the k-d tree, `metric.py`, `edge.py` go in round 2 and nothing in the hard set reaches them. |
| `planning.dynamic_programming.approximation`, `plotting` | `approximation.py` goes in round 2 (planners 3); the plots are graphics'. |
| `planning.trajectory_optimization.live_plot` | Round 2: one live plot passed as a callback (trajopt 9); graphics' (C3). The integrated planner refuses `live_plot=True`. |
| `learning.*` (PPO, SAC, tabular) | No round-1 prototype (round 1 ran PPO on today's code). Round 2's cut (PPO with three options; REINFORCE, actor-critic and UCB deleted; tabular and SAC put to the maintainer) is a deletion, not a rewrite. The drone flagship and GRO860 `drone_ppo` run on it unchanged, numbers identical. |
| `control.design` (`lqr`, `place` with Ackermann, `lqr_gain`, `place_gain`, `lqr_gain_schedule`, `lqg`, `kalman`) | The round-1 prototype's verbs are the same equations; round 2 keeps Ackermann (control 12) and the schedule's import (control 14). They run on C1's patched `linearize`/`jacobian` (the one compile). |
| `control.siso.P`, `state.StateFeedback`, `OutputReference`, `impedance`, `robotic`, `modelbased`, `geometric`, `neural`, `stochastic` | `P` and `StateFeedback` are the prototype's laws already; the impedance pair and `IntegralImpedance` stay by round 2 (control 5, 6); path tracking stays (control 10); the neural and stochastic policies are one Gaussian (rule 4, not built). |
| `analysis.*` (frequency, time response, structural, Lyapunov, modal, sensitivity, riccati) | Their derivatives already come from the one compile (C1's patches). Round 1's one-channel prototype is not swapped in: unchanged scripts reach these verbs through keywords and facades it lacks (`minimal=`, `renderer=`, `margins=`, `plot_*` returning `PlotResult`), and round 2 keeps `poles`, `minimal=` and the sensitivity functions. |
| `estimation.*`, `interfaces.*` | Stage A1: drop-ins on today's core. |

**Names kept only for borrowed importers** (from C1, still needed):
- in `core/linear.py`: `LTISystem` (= `StateSpaceSystem`), `DiscreteLTISystem`, `ConstantMatrices`,
  `LINEARIZATIONS`, `LINEAR_MODELS`, `design_point`, `point_component`, `require_arrays`;
- in `core/compiler.py`: `compile`, `compile_auto`, `compile_diagram`, `build_on_auto`;
- in `core/compile.py`: `Compiled.outputs`, `Compiled.compute_internal_signals_dict`;
- in `judge.py`: `controller_of`, `steps_of`, `EPISODE_LENGTH`, `paths_of`, `require_undrawn`.

**A caller edited for a pick:** MPPI's `control_cost=` is refused (defect 8, pick (a): `alpha=`).
`examples/racecar_kinematic_mppi.py` and GRO501 `racecar_toward_mpc` run as copies with
`alpha=1.0` (`cleanroom/round3/integrate-planners/adapted/`).

## 6. Graphics (stage C3)

### 6.1 Replaced: `integrated/graphics/` (16 files, 1,079 code lines)

Round 1's `minigfx` (709 code lines) and its verbs (233), with round 2's amendments, joined to the
spine. `activate.GRAPHICS` puts the verbs on today's facade classes, so `sys.plot_trajectory()`,
`sys.animate()`, `sys.render()`, `sys.plot_diagram()`, `sys.plot_phase_plane()`,
`sys.animate_modal()`, `sys.plot_bode()`, `plot_pzmap`, `plot_root_locus`, `plot_step_response`
and the grid planner's `plot_cost_to_go` / `plot_control_law` (on the grid's nodes) draw with it.

| Module | Code lines | What it is |
| --- | ---: | --- |
| `figures.py` | 84 | the one record (`Figure`: `.figure`, `.axes`, `.animation`, `.show()`, `.save()`), `display`, `save` |
| `shapes.py` | 140 | the seven shapes; helpers `arrow` (today's barbs), `torque_arc` (with its chevron), `rod` (a `Cylinder` along −y, its axis drawn flat), `ground_line`, `spring_between`, `extruded`, `point_pose`; the names `Arrow`, `Rod`, `ExtrudedPolygon` |
| `scene.py` | 81 | instants, frames at ~30 fps, the camera (hints, auto-fit, follow with its offset, a constant `camera=`) |
| `animation.py` | 32 | `animate`, `render` (a one-sample `animate`), `live_view` |
| `renderers/` (mpl, meshcat, pygame, flat) | 230 | one `View` per library; Meshcat one pose per frame, live frames on the pipelined window |
| `signals.py`, `phase_plane.py`, `fields.py`, `linear.py` | 150 | one function per picture, matplotlib directly |
| `diagram.py` | 73 | Graphviz: a port table per block, junction signs, a nested diagram as a cluster, a leaf as one block |
| `verbs.py` | 232 | the verbs above |
| `bridge.py` | 40 | today's primitives → shapes (below, §6.2) |

The live session (`integrated/simulation/realtime.py`, `LiveScene`) draws into the integrated view.

The whole integrated package after stage C3 is 5,016 code lines in 42 files (check-1's counter,
`cleanroom/round3/integrate-sweep/lines.txt`): core 1,410, simulation 334, judge 283, activation 224,
planning 1,342, optimization 136, control 208, graphics 1,079.

### 6.1.1 Changed in the spine and the planners' files by stage C3

Each a defect the sweep found, fixed in the prototype (not a change of pick):
- RK4 substeps under JAX are one traced step looped (`fori_loop`), in the compile's `integrate` and
  in the sampled flow step: jaxnet's `femnet_tow` traced 400 copies of the net's rates and did not
  finish in 900 s; it runs in 30.7 s (today 13.2 s).
- `reconstruct_internal_signals` evaluates the diagram once a sample, not once a signal a sample.
- A `SampledSystem` shows its source's drawing and camera hints; `tick_run`'s time is `k Δ` on a
  clock.
- A program without `params` has functions of `z` alone (today's documented contract, tutorial
  `core/07`); the `Optimizer` lifts them to `(z, p)`.
- The judge's trajectory records every block output, the last sample read at the final state
  (workbench's supervisor reads `v_ref` from it).
- The judge's rows for a set with no bounding box.
- A sampled loop's plant step comes from the integrated blocks' own time constants, not the loop's
  (a stateless block's default 1 ms made tutorial `basics/03` take 40,001 samples for 401).
- `compute_rollout(u=)` takes a sequence as `(m, N)`, the layout of `traj.u`, as today; the
  prototype read it as `(N, m)`, and under JAX the out-of-range row was clamped silently.
- A sampled view of a leaf block reads the block's own attributes.
- `reconstruct_internal_signals` and `record="all"` name a nested box's own outputs (`rig:y`).
- `plot_pzmap` takes `minimal=` and `radius=`.

### 6.2 Still today's

| Module | Code lines | Why |
| --- | ---: | --- |
| `graphical.animation.primitives` and the catalog skins | in 3,796 (animation core) + 1,800 | The plants and skins still return today's primitives; `bridge.py` converts them at draw time. Stage A2 mapped all 775 drawing objects onto the shapes; the rewrite is not done. |
| `graphical.animation.drawables` (`Overlay`, `SceneHistory`) | in 3,796 | `integrated/planning/mpc_viz.py` still builds today's overlay (round 2 graphics 7: overlays return plain lines; not rewritten). |
| `meshcat_renderer.PipelinedWindow`, `pipelined`, `flush_commands` | ≈ 80 | Round 2 keeps the pipelined window (graphics 4); imported by the integrated Meshcat view's `live`. |
| `graphical.meshes` (STL, COLLADA) | 328 | read by today's `TriangleMesh`, which the bridge converts. |
| `graphical.signals.time_signals` naming helpers, `signal_colors` | in 629 | `verbs.channels` resolves today's signal names (`"block:port"`, nested paths, `(block, port)` pairs) with them; the drawing is the integrated one. |
| `graphical.figure`, `figure_renderers` (matplotlib, Plotly) | 825 | Every plot outside §6.1 (`plot_cost`, `plot_control_law` of a controller, the input-output map, Nyquist, region of attraction, a solution's cost-to-go off the grid's nodes, the learning curve, the gain schedule, the trees, a trajectory optimization's plots) still builds today's figure description. Round 1 draws these with matplotlib directly; their 15 modules are not rewritten. |
| `renderer="plotly"` and `renderer=None` on the line plots, `animate(renderer="plotly")` | — | Today's path, counted per call (`verbs.BORROWED_CALLS`, the sweep's `borrowed_drawing` column). Round 2's pick (b), a three-layer line description, is not built. |
| `graphical.diagrams` (`get_diagram`, `_repr_svg_`) | 550 | a notebook's inline diagram of a bare `System` value; `plot_diagram` is the integrated one. |
| `simulation.realtime.live_plot`, `graphical.signals` live handles | 163 + in 629 | The live plot is not ported: `plot=True` is refused by the integrated session. |
| `core.facades.plotting`, `core.facades.animation` | 581 | the facade classes stay as the owners of the verbs; their bodies are the integrated ones for the verbs in §6.1. |
| `core.facades.simulation` | 419 | only `scored_trajectory` is used. |
| `core.inspect` | 189 | the text display. |
| `simulation.realtime.pygame_input`, `io` | — | the pilot protocol, `open(sys)`, `poll(t, x)`, `close()`. |

### 6.3 Not built

- The layered matplotlib frames (round 1 and 2 keep them for the notebook player's speed; the
  integrated player is a plain `FuncAnimation`).
- Meshcat's flipbook page reuse, its follow camera and orbit, thick lines as strips, the Colab
  iframe.
- The Plotly live plot and the matplotlib live plot.
- The DP sweep animations' colour scale from the failure cost (`cost_scale_limit`).

## 7. Round-2 picks not built in the spine

- **Multi-rate loops** (round 2, core 3b). A loop with two clock periods is refused
  (`NotImplementedError`, checked in `test_spine.py`).
- **The per-tick host seam** (round 2, simulation 6, `next_from_signals(advance=)`).
- **`Simulator.last_debug`** (round 2, simulation 4).
- **`GeneralizedMechanicalSystem` as a child class** (round 2, core 10). Today's 115-line class
  is borrowed as is.
- **The merge-rule amendment** (§4).
- **One Gaussian policy** (round 2, rule 4) and **the step problem** (rule 5): stage C2's areas.

**Not built in stage C2** (each a round-2 pick, each with no hard-set script that fails without it):
- the planner base without its rebuild machinery (trajopt 7), and the host planner solving at `p`
  as the same class on a copy of the problem (≈10 lines);
- one `StepPlanningProblem` class with two constructors, the exit rule and failure charge as costs,
  MPPI and RL reading it (rule 5, trajopt 6);
- one Gaussian policy under the RL heads and `GaussianPolicy` (rule 4);
- the RL cut (planners 5): a deletion of REINFORCE, actor-critic, UCB and unused options from today's
  code, no rewrite to test;
- RRT\* and the live-drawing callback on the integrated RRT (search);
- `criterion=` at the middle point (trajopt 5a); the integrated planner has none;
- the trajectory-optimization live plot as a callback (trajopt 9): `live_plot=True` is refused;
- control's analysis verbs from the round-1 prototype (see §5), `poles`, `minimal=` with its crash
  fallback (defect 11), the z-domain carried once (control 2), the sensitivity functions as four
  names on one computation (control 9): today's run, on C1's patched derivatives.


## 8. After stage C3: what is still borrowed, and why

In one list, for the agents after C3 (each row above gives the detail):

| Still today's | Why | Section |
| --- | --- | --- |
| The wiring layer (1,689 code lines) | No round-1 prototype carries the surface round 2 restores; the largest debt of the list | §4 |
| The port model, the mechanical base, the mathematical objects, `params.py`, the blocks, the catalog | Kept by the picks | §3 |
| The planner base, the problems and step problems, the MPC block, RRT\*, RL, the analysis verbs, control's design verbs, estimation, interfaces | Kept by the picks, or a merge not built (the step problem, one Gaussian) | §5 |
| The primitives and the skins (converted at draw time by `bridge.py`), the overlay classes, the pipelined window, the meshes, today's figure description for 15 plot modules, the Plotly paths, the live plot | Graphics: the skins are mapped (stage A2), not rewritten; the three-layer line description and the live plot are not built | §6.2 |

**Defects found by the sweep and not fixed** (each a defect of the prototype, not a pick):
- `discretize(diagram)` gives every block of the diagram the view's clock, and a clocked block that
  does not tick is integrated alone over the period with its input held at the period's start. The
  couplings inside the diagram are held, not integrated. jaxnet's `femnet_tow` (a boat, a cable and
  a trawl, discretized at 0.1 s with 100 RK4 substeps) drifts 0.073 m/s off its steady tow in 1 s
  (its test asks 1e-3) and its cable pull is off by up to 2.1e6 N. The fix: a sampled view of a
  continuous box flattens to flowing leaves integrated jointly, with the view's substeps.
- jaxnet `getting_started`'s door loop (a clocked net and a static law in a `SampledDiagramSystem`)
  runs to one sample on the prototype; the cause is not traced.
- The judge's trajectory holds the plant's input at the last sample instead of reading it at the
  final state (workbench `evaluate`: 5.4 at one sample).

**Picks the sweep counts against** (each with its alternative):
- The held command not in the loop's state (C1): drawing a sampled MPC loop re-solves the MPC at
  every frame. workbench `simulate` does not finish in 2,400 s (today 538 s); `racecar_mu_mpc`
  699 s against 120 s; GRO501 `racecar_lqr_to_mpc` 305 s against 54 s (single runs, two jobs in
  parallel). Alternatives: (a) record the clocked outputs in the trajectory and draw from them;
  (b) keep the hold in the state, as today.
- `Compiled.rollout` keyword-only (round 2 core): tutorials `core/06`, `advanced/05`, jaxnet
  `test_flying` and `minirig_design` (4 tests) call it positionally. Alternative: keep the positional
  form `rollout(x0, u, params, ...)`.
- `SampledSystem(kind=)` goes (round 2 core 3a): tutorial `advanced/01`, jaxnet `test_solvers`.
- `compute_trajectory(port=)` goes (the integrated simulator): jaxnet `minirig_analysis` (2 tests) steps
  one named input. Alternative: keep `port=`.
- `mpc % dt` as a view that hides the clocked diagram's own attributes: workbench
  `dynamic_supervisor.ipynb` reads `driver.subsystems["mpc"].pv`. Alternative: a diagram on a clock
  stays the diagram (today's `%` on a step diagram).
