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

## 6. Borrowed, for stage C3 (graphics)

- `core.facades.plotting` and `core.facades.animation`: 581 code lines. They are kept as mixins on
  `System`, `DynamicSystem` and `StepSystem` until graphics' pick replaces them. The `game` verb is
  the integrated one.
- `core.facades.simulation`: 419 code lines. Only `scored_trajectory` (read by
  `compute_cost` and by plotting) is used.
- `core.inspect` (the text display): 189 code lines.
- `graphical.*`.
- `simulation.realtime.pygame_input`, `io` and `live_plot`: today's pilot protocol, `open(sys)`,
  `poll(t, x)` and `close()`, is the one the integrated live session reads. Its live plot is not
  ported (`plot=True` is refused).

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

